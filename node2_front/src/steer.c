/*
 * N2 application: STEER (Lab 2's steering task, now driven by CTRL over CAN),
 * FORCE_TX, and the servo current sensor.
 *
 * STEER wakes on every valid CTRL (and at least every ACTUATOR_POLL_MS). The
 * servo follows the wheel only while the zone is NORMAL and CTRL is fresh;
 * otherwise it returns to center, as in Lab 2. The servo duty is set once
 * per CTRL acted on (even if the angle is the same) and whenever the angle
 * changes otherwise (re-centering); poll wake-ups with nothing new don't
 * touch it. Each set toggles SRV, so SRV marks every CTRL that reached the
 * servo.
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>

#include "app.h"
#include "canbus.h"
#include "catalog.h"
#include "ctrl.h"
#include "current_sensor.h"
#include "hb.h"
#include "lab3_config.h"
#include "evlog.h"
#include "node_config.h"
#include "overload.h"
#include "servo.h"
#include "watchdog.h"
#include "zone.h"
#include "jitter.h"
#include "wcet.h"

#define STEER_STACK_SIZE 1024
#define FORCE_STACK_SIZE 768

/* The wheel's whole travel is the servo's: full left -32767, full right 32766. */
#define STEERING_FULL_LEFT  CTRL_STEER_MIN
#define STEERING_FULL_RIGHT CTRL_STEER_MAX

/*
 * Mechanical limit: the servo goes no further than the wheel at +-18500 would put
 * it (39 to 141 degrees, 933 to 2066 us). Turning the wheel past that holds it there.
 */
#define STEERING_CAP 18500

K_THREAD_STACK_DEFINE(steer_stack, STEER_STACK_SIZE);
K_THREAD_STACK_DEFINE(force_stack, FORCE_STACK_SIZE);
static struct k_thread steer_data, force_data;
static atomic_t force_value;

/* FORCE_TX release: a 50 ms k_timer, like HB_TX, so J has a start instant. */
K_SEM_DEFINE(force_due, 0, 1);
static atomic_t force_release;

static void force_timer_fn(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	atomic_set(&force_release, (atomic_val_t)jit_now());
	k_sem_give(&force_due);
}
K_TIMER_DEFINE(force_timer, force_timer_fn, NULL);

static atomic_t angle_now = ATOMIC_INIT(SERVO_CENTER_DEG);
static atomic_t following; /* 1 while the servo follows the wheel */
static atomic_t servo_tripped;
static atomic_t trips;

/* CURRENT thread, once per 20 ms window: the servo overcurrent check. */
static void on_current(int i, int32_t ma)
{
	static struct overload o = {
		.limit_ma = SERVO_LIMIT_MA, .trip_ms = SERVO_TRIP_MS, .retry_ms = SERVO_RETRY_MS};
	bool was = o.tripped;
	bool now = overload_step(&o, ma, k_uptime_get_32());

	ARG_UNUSED(i);
	if (now == was) {
		return;
	}
	atomic_set(&servo_tripped, now);
	if (now) {
		atomic_inc(&trips);
		evlog("servo OVERCURRENT: %d mA for %d ms, servo off for %d ms", (int)ma,
		      SERVO_TRIP_MS, SERVO_RETRY_MS);
	} else {
		evlog("servo overcurrent cleared, trying again");
	}
	zone_set_overload(now, 0);
}

static int wheel_to_servo_angle(int32_t steering)
{
	steering = CLAMP(steering, -STEERING_CAP, STEERING_CAP);
	/* Rounded to the nearest degree, so the center step is as wide as the others. */
	if (steering < 0) {
		return SERVO_CENTER_DEG -
		       (int)((-steering * (SERVO_CENTER_DEG - SERVO_LEFT_DEG) - STEERING_FULL_LEFT / 2) /
			     -STEERING_FULL_LEFT);
	}
	return SERVO_CENTER_DEG +
	       (int)((steering * (SERVO_RIGHT_DEG - SERVO_CENTER_DEG) + STEERING_FULL_RIGHT / 2) /
		     STEERING_FULL_RIGHT);
}

static void steer_thread(void *p1, void *p2, void *p3)
{
	int last_angle = -1;
	struct wcet_job job = WCET_JOB(WCET_STEER);

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		struct ctrl_cmd cmd;
		uint32_t age;
		int angle = SERVO_CENTER_DEG;

		/* true: a CTRL arrived (or a reject / kick, which takes the zone out
		 * of NORMAL first, so ok is false and the servo re-centers). */
		wcet_end(&job);
		bool woke = ctrl_wait(K_MSEC(ACTUATOR_POLL_MS));

		wcet_begin(&job);

		bool ok = hb_zone_state() == ZONE_NORMAL && ctrl_get(&cmd, &age) &&
			  age < CTRL_TIMEOUT_MS;

		if (atomic_get(&servo_tripped)) {
			if (last_angle != -1) {
				servo_off(); /* stays off until the overcurrent clears */
				last_angle = -1;
				atomic_set(&following, 0);
			}
			watchdog_checkin(WDT_ACTUATOR);
			continue;
		}
		if (ok) {
			angle = wheel_to_servo_angle(cmd.steer);
		}
		atomic_set(&following, ok);

		if ((angle != last_angle || (ok && woke)) && servo_set_angle(angle) == 0) {
			last_angle = angle;
			atomic_set(&angle_now, angle);
		}
		watchdog_checkin(WDT_ACTUATOR);
	}
}

/* FORCE_TX: force feedback to the cockpit every 50 ms. The payload is a dummy
 * counter in this lab (byte 1, int8, wraps). */
static void force_thread(void *p1, void *p2, void *p3)
{
	int8_t force = 0;
	struct wcet_job job = WCET_JOB(WCET_FORCE_TX);

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		uint8_t p[FRAME_DLC] = {0};

		wcet_end(&job);
		k_sem_take(&force_due, K_FOREVER);
		wcet_begin(&job);
		force = (int8_t)(force + 1);
		p[1] = (uint8_t)force;
		canbus_send_at(ID_FORCE, p, false, (uint32_t)atomic_get(&force_release));
		atomic_set(&force_value, force);
	}
}

void app_on_frame(const struct can_frame *frame, int bus)
{
	/* CTRL, BLINK, HB and FAULT are routed in main.c; nothing else for N2. */
	ARG_UNUSED(frame);
	ARG_UNUSED(bus);
}

int app_init(void)
{
	/* Lab 2 order: calibrate the current sensor before the servo draws current. */
	int ret = current_sensor_init();

	if (ret < 0) {
		printk("current sensor init failed (%d)\n", ret);
	}

	current_sensor_set_callback(on_current);
	ret = servo_init();
	if (ret < 0) {
		printk("servo init failed (%d)\n", ret);
		return ret;
	}

	k_thread_create(&steer_data, steer_stack, K_THREAD_STACK_SIZEOF(steer_stack),
			steer_thread, NULL, NULL, NULL, PRIO_STEER, 0, K_NO_WAIT);
	k_thread_name_set(&steer_data, "steer");
	k_thread_create(&force_data, force_stack, K_THREAD_STACK_SIZEOF(force_stack),
			force_thread, NULL, NULL, NULL, PRIO_FORCE, 0, K_NO_WAIT);
	k_thread_name_set(&force_data, "force");
	k_timer_start(&force_timer, K_MSEC(FORCE_PERIOD_MS), K_MSEC(FORCE_PERIOD_MS));
	return 0;
}

void app_report(void)
{
	int32_t ma;

	printk("  steer: %s angle %d deg",
	       atomic_get(&servo_tripped) ? "OFF (overcurrent)" :
	       atomic_get(&following) ? "following" : "centered",
	       (int)atomic_get(&angle_now));
	if (atomic_get(&trips)) {
		printk(" | overcurrent trips %d", (int)atomic_get(&trips));
	}
	for (int i = 0; i < current_sensor_count(); i++) {
		if (current_sensor_get_ma(i, &ma)) {
			printk(" | %s %d mA (peak %d)", current_sensor_name(i), (int)ma,
			       (int)current_sensor_take_peak_ma(i));
		}
	}
	printk(" | FORCE %d\n", (int)atomic_get(&force_value));
}
