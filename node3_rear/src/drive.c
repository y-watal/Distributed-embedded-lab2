/*
 * N3 application: Lab 2's motor control, split into the template's two tasks.
 *
 *  DRIVE (PRIO_DRIVE) wakes on every valid CTRL, on a rejected CTRL or a test
 *  button press, and at least every ACTUATOR_POLL_MS. It decides the mode: OFF
 *  (dynamic brake, drive not allowed: the fail-safe state) unless the zone is
 *  NORMAL and CTRL is fresh; BRAKE when brake >=
 *  CTRL_BRAKE_ACTIVE (brake wins over throttle, applied immediately - this is
 *  the end of the brake chain); COAST at zero throttle; otherwise DRIVE with a
 *  target speed from the throttle. CTRL_REVERSE selects reverse (direction.h):
 *  the motors change direction only once stopped with the throttle released,
 *  braking until then; reverse targets REVERSE_SPEED_FRACTION of the speed.
 *  Full throttle forward is full duty (speed_pid.h full_throttle_duty): the
 *  duty blends to 100 % over the top of the pedal, past the speed loop.
 *
 *  PID (PRIO_PID) runs every PID_PERIOD_MS: encoders -> Lab 2's feedforward +
 *  PI loop (speed_pid.h) -> motor duty, while the mode is DRIVE. DRIVE only sets
 *  the target then, and writes the motor itself to brake or coast. Each motor
 *  write toggles PWM_SET (motor.c): every PID period while driving, and once per
 *  CTRL while braking or coasting. The encoders are read in every mode, so the
 *  console shows the speed of a wheel turned by hand.
 *
 *  DRIVE_PID_ENABLED 0 is for a bench with no encoders, where the loop would
 *  only wind up: DRIVE writes the feedforward duty itself, once per CTRL.
 *
 * drive_lock guards the mode decision and every motor command, so PID can't
 * write a duty after DRIVE has braked. PID computes outside the lock; the
 * lock is held only to read the mode and to write the result (the blocking
 * term DRIVE sees from PID).
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>

#include "app.h"
#include "catalog.h"
#include "ctrl.h"
#include "direction.h"
#include "current_sensor.h"
#include "encoder.h"
#include "evlog.h"
#include "hb.h"
#include "lab3_config.h"
#include "motor.h"
#include "node_config.h"
#include "overload.h"
#include "speed_pid.h"
#include "watchdog.h"
#include "wcet.h"
#include "zone.h"

/* 1 = Lab 2's closed-loop speed PID (needs the motors and encoders). */
#define DRIVE_PID_ENABLED 1

#define DRIVE_STACK_SIZE 1024
#define PID_STACK_SIZE   1536

/* Lab 2 brake threshold 500 raw -> CTRL counts (raw >> 7, rounded up). */
#define CTRL_BRAKE_ACTIVE      4
#define CTRL_THROTTLE_DEADBAND 2   /* Lab 2's 300 raw */
#define CTRL_PEDAL_MAX         255

enum drive_mode { DRIVE_OFF, DRIVE_COAST, DRIVE_BRAKE, DRIVE_RUN };
static const char *const mode_names[] = {"OFF", "COAST", "BRAKE",
					 DRIVE_PID_ENABLED ? "PID" : "DRIVE"};

K_MUTEX_DEFINE(drive_lock);
static enum drive_mode mode = DRIVE_OFF; /* drive_lock */
static float target_mm_s;                 /* drive_lock */
static uint8_t throttle_cmd;              /* drive_lock: CTRL throttle, for full power */
static uint32_t pid_epoch;                /* drive_lock: bumped when PID must restart */
static struct direction dir;              /* drive_lock: engaged direction */

/* Telemetry for the report thread. */
static atomic_t t_mode = ATOMIC_INIT(DRIVE_OFF);
static atomic_t t_target, t_speed_l, t_speed_r, t_duty_l, t_duty_r, t_encoder_err;
static atomic_t tripped_mask, trips; /* motor overcurrent: bit 0 left, bit 1 right */
static atomic_t t_reverse, t_dir_hold; /* engaged reverse; waiting to change direction */

/*
 * CURRENT thread, once per 20 ms window and motor. Counts only while the motor is
 * driven: braking from speed sends current back through the sensor, and a hard stop
 * shouldn't read as an overload. The magnitude, so a sign mix-up can't hide one.
 */
static void on_current(int i, int32_t ma)
{
	static struct overload o[2] = {
		{.limit_ma = MOTOR_LIMIT_MA, .trip_ms = MOTOR_TRIP_MS, .retry_ms = MOTOR_RETRY_MS},
		{.limit_ma = MOTOR_LIMIT_MA, .trip_ms = MOTOR_TRIP_MS, .retry_ms = MOTOR_RETRY_MS},
	};

	if (i < 0 || i > 1) {
		return;
	}
	int32_t driven = atomic_get(&t_mode) == DRIVE_RUN ? (ma < 0 ? -ma : ma) : 0;
	bool was = o[i].tripped;
	bool now = overload_step(&o[i], driven, k_uptime_get_32());

	if (now == was) {
		return;
	}
	atomic_val_t mask = now ? atomic_or(&tripped_mask, BIT(i)) | BIT(i)
				: atomic_and(&tripped_mask, ~BIT(i)) & ~BIT(i);

	if (now) {
		atomic_inc(&trips);
		evlog("motor %c OVERCURRENT: %d mA for %d ms, braking for %d ms", i ? 'R' : 'L',
		      (int)ma, MOTOR_TRIP_MS, MOTOR_RETRY_MS);
	} else {
		evlog("motor %c overcurrent cleared, may drive again", i ? 'R' : 'L');
	}
	/* The zone fault takes the car out of NORMAL, and DRIVE brakes (OFF). */
	zone_set_overload(mask != 0, (mask & BIT(0)) ? 1 : 2);
}

K_THREAD_STACK_DEFINE(drive_stack, DRIVE_STACK_SIZE);
static struct k_thread drive_data;
#if DRIVE_PID_ENABLED
K_THREAD_STACK_DEFINE(pid_stack, PID_STACK_SIZE);
static struct k_thread pid_data;
#endif

static float throttle_to_target_speed(uint8_t throttle)
{
	if (throttle <= CTRL_THROTTLE_DEADBAND) {
		return 0.0f;
	}
	return (float)(throttle - CTRL_THROTTLE_DEADBAND) * MAX_TARGET_SPEED_MM_S /
	       (CTRL_PEDAL_MAX - CTRL_THROTTLE_DEADBAND);
}

#if !DRIVE_PID_ENABLED
/* Open-loop duty for a target speed: Lab 2's feedforward term. */
static uint16_t target_to_duty(float target)
{
	if (target <= 0.0f) {
		return 0;
	}
	return (uint16_t)clamp_float(speed_feedforward(target), 0.0f, MAX_OUTPUT_DUTY);
}
#endif

static void set_mode_locked(enum drive_mode m)
{
	if (m != mode && (m == DRIVE_RUN || mode == DRIVE_RUN)) {
		pid_epoch++;
	}
	mode = m;
	atomic_set(&t_mode, m);
	if (m != DRIVE_RUN) {
		atomic_set(&t_duty_l, 0);
		atomic_set(&t_duty_r, 0);
	}
}

static void drive_thread(void *p1, void *p2, void *p3)
{
	struct wcet_job job = WCET_JOB(WCET_DRIVE);

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		struct ctrl_cmd cmd;
		uint32_t age;

		/* true: a CTRL arrived (or a reject / test-button kick, which takes
		 * the zone out of NORMAL first and so lands in the !ok branch). */
		wcet_end(&job);
		bool woke = ctrl_wait(K_MSEC(ACTUATOR_POLL_MS));

		wcet_begin(&job);
		bool ok = hb_zone_state() == ZONE_NORMAL && ctrl_get(&cmd, &age) &&
			  age < CTRL_TIMEOUT_MS;

		k_mutex_lock(&drive_lock, K_FOREVER);
		if (!ok) {
			if (mode != DRIVE_OFF) {
				motor_set_drive_allowed(false); /* dynamic brake */
				set_mode_locked(DRIVE_OFF);
			}
			target_mm_s = 0.0f;
		} else {
			/* Act on a new CTRL, or on the current one when leaving OFF. */
			bool apply = woke;

			if (mode == DRIVE_OFF && motor_set_drive_allowed(true) == 0) {
				set_mode_locked(DRIVE_COAST);
				apply = true;
			}
			enum direction_action da = DIRECTION_DRIVE;

			if (mode != DRIVE_OFF && apply) {
				da = direction_step(&dir, (cmd.buttons & CTRL_REVERSE) != 0,
						    throttle_to_target_speed(cmd.throttle) == 0.0f,
						    (int32_t)atomic_get(&t_speed_l),
						    (int32_t)atomic_get(&t_speed_r));
				if (da == DIRECTION_SWITCH) {
					motor_set_reverse(dir.reverse);
					atomic_set(&t_reverse, dir.reverse);
					evlog("drive: %s engaged", dir.reverse ? "REVERSE" : "forward");
				}
				atomic_set(&t_dir_hold, da == DIRECTION_HOLD);
			}
			if (mode != DRIVE_OFF && apply) {
				if (cmd.brake >= CTRL_BRAKE_ACTIVE || da == DIRECTION_HOLD) {
					/* Brake wins over throttle and PID; also holds the car
					 * until it stops for a change of direction. */
					motor_brake();
					set_mode_locked(DRIVE_BRAKE);
					target_mm_s = 0.0f;
				} else {
					target_mm_s = throttle_to_target_speed(cmd.throttle);
					/* Full power at the top of the pedal: forward only
					 * (reverse stays at REVERSE_SPEED_FRACTION). */
					throttle_cmd = dir.reverse ? 0 : cmd.throttle;
					if (dir.reverse) {
						target_mm_s *= REVERSE_SPEED_FRACTION;
					}
					if (target_mm_s == 0.0f) {
						motor_set_duties_permille(0, 0); /* coast */
						set_mode_locked(DRIVE_COAST);
					} else {
#if DRIVE_PID_ENABLED
						set_mode_locked(DRIVE_RUN); /* PID writes the duty */
#else
						uint16_t duty = full_throttle_duty(target_to_duty(target_mm_s),
										   throttle_cmd);

						if (motor_set_duties_permille(duty, duty) == 0) {
							set_mode_locked(DRIVE_RUN);
							atomic_set(&t_duty_l, duty);
							atomic_set(&t_duty_r, duty);
						}
#endif
					}
				}
			}
		}
		atomic_set(&t_target, (atomic_val_t)target_mm_s);
		k_mutex_unlock(&drive_lock);
		watchdog_checkin(WDT_ACTUATOR);
	}
}

#if DRIVE_PID_ENABLED
static void pid_thread(void *p1, void *p2, void *p3)
{
	struct speed_pid left_pid = {0}, right_pid = {0};
	struct encoder_readings rd;
	int64_t next = k_uptime_get();
	int64_t last_sample_ms = next;
	uint32_t epoch_seen = 0;
	struct wcet_job job = WCET_JOB(WCET_PID);

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		wcet_end(&job);
		next += PID_PERIOD_MS;
		k_sleep(K_TIMEOUT_ABS_MS(next));
		wcet_begin(&job);

		k_mutex_lock(&drive_lock, K_FOREVER);
		bool active = mode == DRIVE_RUN;
		float target = target_mm_s;
		uint8_t throttle = throttle_cmd;
		uint32_t epoch = pid_epoch;
		struct direction d = dir;
		k_mutex_unlock(&drive_lock);

		/* Read in every mode: each velocity covers just the last period. */
		int64_t now_ms = k_uptime_get();
		float elapsed_s = (float)(now_ms - last_sample_ms) / 1000.0f;
		int ret = encoder_read(&rd);

		last_sample_ms = now_ms;
		if (ret == 0) {
			atomic_set(&t_speed_l, rd.left_velocity_mm_s);
			atomic_set(&t_speed_r, rd.right_velocity_mm_s);
		} else {
			atomic_inc(&t_encoder_err);
		}

		if (!active || epoch != epoch_seen) {
			reset_pid(&left_pid);
			reset_pid(&right_pid);
			epoch_seen = epoch;
		}
		if (!active || elapsed_s <= 0.0f) {
			continue;
		}
		if (ret < 0) {
			k_mutex_lock(&drive_lock, K_FOREVER);
			motor_brake();
			set_mode_locked(DRIVE_BRAKE);
			k_mutex_unlock(&drive_lock);
			continue;
		}

		/* Speeds in the driven direction, so reverse uses the same loop. */
		uint16_t duty_l = speed_to_duty(&left_pid, target,
						direction_speed(&d, rd.left_velocity_mm_s), elapsed_s);
		uint16_t duty_r = speed_to_duty(&right_pid, target,
						direction_speed(&d, rd.right_velocity_mm_s), elapsed_s);

		/* Top of the pedal: blend to full duty. The loop's target is below the
		 * speed this reaches, so restart its correction rather than let it wind
		 * down and cut power when the pedal comes back. */
		if (full_power_zone(throttle)) {
			reset_pid(&left_pid);
			reset_pid(&right_pid);
		}
		duty_l = full_throttle_duty(duty_l, throttle);
		duty_r = full_throttle_duty(duty_r, throttle);

		/* Write only if DRIVE hasn't changed the mode while we computed. */
		k_mutex_lock(&drive_lock, K_FOREVER);
		if (mode == DRIVE_RUN && pid_epoch == epoch_seen &&
		    motor_set_duties_permille(duty_l, duty_r) == 0) {
			atomic_set(&t_duty_l, duty_l);
			atomic_set(&t_duty_r, duty_r);
		}
		k_mutex_unlock(&drive_lock);
	}
}
#endif /* DRIVE_PID_ENABLED */

void app_on_frame(const struct can_frame *frame, int bus)
{
	/* CTRL, BLINK, HB and FAULT are routed in main.c; nothing else for N3. */
	ARG_UNUSED(frame);
	ARG_UNUSED(bus);
}

int app_init(void)
{
	/* Lab 2 order: motors braked first, then calibrate with no load current. */
	current_sensor_set_callback(on_current);
	int ret = motor_init();

	if (ret < 0) {
		printk("motor init failed (%d)\n", ret);
		return ret;
	}
	ret = current_sensor_init();
	if (ret < 0) {
		printk("current sensor init failed (%d)\n", ret);
	}
	ret = encoder_init();
	if (ret < 0) {
		printk("encoder init failed (%d)\n", ret);
		return ret;
	}

#if DRIVE_PID_ENABLED
	k_thread_create(&pid_data, pid_stack, K_THREAD_STACK_SIZEOF(pid_stack), pid_thread, NULL,
			NULL, NULL, PRIO_PID, 0, K_NO_WAIT);
	k_thread_name_set(&pid_data, "pid");
#endif
	k_thread_create(&drive_data, drive_stack, K_THREAD_STACK_SIZEOF(drive_stack),
			drive_thread, NULL, NULL, NULL, PRIO_DRIVE, 0, K_NO_WAIT);
	k_thread_name_set(&drive_data, "drive");
	return 0;
}

void app_report(void)
{
	int32_t ma;

	printk("  drive: %s %s target %ld mm/s", atomic_get(&t_reverse) ? "REVERSE" : "forward",
	       mode_names[atomic_get(&t_mode)], (long)atomic_get(&t_target));
	if (atomic_get(&t_dir_hold)) {
		printk(" | changing to %s: stop and release the throttle",
		       atomic_get(&t_reverse) ? "forward" : "REVERSE");
	}
	if (atomic_get(&tripped_mask)) {
		printk(" | OVERCURRENT %s%s", (atomic_get(&tripped_mask) & BIT(0)) ? "L" : "",
		       (atomic_get(&tripped_mask) & BIT(1)) ? "R" : "");
	}
	if (atomic_get(&trips)) {
		printk(" | overcurrent trips %d", (int)atomic_get(&trips));
	}
	if (DRIVE_PID_ENABLED) {
		printk(" | speed L %ld R %ld mm/s", (long)atomic_get(&t_speed_l),
		       (long)atomic_get(&t_speed_r));
	} else {
		printk(" (open loop, PID off)");
	}
	printk(" | duty L %ld R %ld /1000", (long)atomic_get(&t_duty_l), (long)atomic_get(&t_duty_r));
	if (atomic_get(&t_encoder_err)) {
		printk(" | encoder errors %ld", (long)atomic_get(&t_encoder_err));
	}
	for (int i = 0; i < current_sensor_count(); i++) {
		if (current_sensor_get_ma(i, &ma)) {
			printk(" | I %s %d mA (peak %d)", current_sensor_name(i), (int)ma,
			       (int)current_sensor_take_peak_ma(i));
		}
	}
	printk("\n");
}
