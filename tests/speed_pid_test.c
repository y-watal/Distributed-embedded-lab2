/* Host test for N3's wheel speed controller, against a simple motor model. */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "speed_pid.h"

#define DT_S 0.010f /* PID_PERIOD_MS */
/* Encoder resolution at 10 ms: one count, 235.619 mm / 1316, per period. */
#define MM_S_PER_COUNT (235.619f / 1316.0f / DT_S)

/* First-order motor: 650 mm/s at 700 permille, dead below 500; load in permille. */
struct motor {
	float speed;
};

static void motor_step(struct motor *m, uint16_t duty, float load)
{
	float drive = (float)duty - load - 500.0f;
	float settled = drive > 0.0f ? drive * 650.0f / 200.0f : 0.0f;

	m->speed += (settled - m->speed) * DT_S / 0.15f;
}

/* Runs for `seconds`; sign is the encoder's. Returns the last duty. */
static uint16_t run(struct motor *m, struct speed_pid *pid, float target, float load, float sign,
		    float seconds)
{
	uint16_t duty = 0;

	for (int i = 0; i < (int)(seconds / DT_S); i++) {
		float measured = sign * roundf(m->speed / MM_S_PER_COUNT) * MM_S_PER_COUNT;

		duty = speed_to_duty(pid, target, measured, DT_S);
		assert(duty <= 1000);
		motor_step(m, duty, load);
	}
	return duty;
}

int main(void)
{
	static const float targets[] = {150.0f, 325.0f, 650.0f};

	/* Holds the target with no load, and again after a load is added. */
	for (int i = 0; i < 3; i++) {
		struct motor m = {0};
		struct speed_pid pid = {0};

		run(&m, &pid, targets[i], 0.0f, 1.0f, 10.0f);
		printf("target %.0f: %.0f mm/s", targets[i], m.speed);
		assert(fabsf(m.speed - targets[i]) < 30.0f);
		run(&m, &pid, targets[i], 100.0f, 1.0f, 10.0f);
		printf(", loaded %.0f mm/s\n", m.speed);
		assert(fabsf(m.speed - targets[i]) < 30.0f);
	}

	/* At the target with no history, the duty is the feedforward. */
	struct speed_pid pid = {0};

	assert(speed_to_duty(&pid, 650.0f, 650.0f, DT_S) == 700);

	/* Stalled: full duty, but the integral doesn't wind up while saturated. */
	for (int i = 0; i < 1000; i++) {
		assert(speed_to_duty(&pid, 650.0f, 0.0f, DT_S) == 1000);
	}
	assert(pid.integral < 50.0f);

	/* Reversed encoder: settles at the feedforward duty, not full power. */
	struct motor m = {0};

	reset_pid(&pid);
	uint16_t duty = run(&m, &pid, 325.0f, 0.0f, -1.0f, 10.0f);

	printf("reversed encoder: duty %u, %.0f mm/s\n", duty, m.speed);
	assert(duty == (uint16_t)speed_feedforward(325.0f));
	printf("speed_pid: all passed\n");
	/* Full throttle is full duty: unchanged up to FULL_POWER_FROM, 100 % from
	 * FULL_POWER_AT, a straight blend between, never lower than the loop's. */
	assert(full_throttle_duty(700, 0) == 700);
	assert(full_throttle_duty(700, FULL_POWER_FROM) == 700);
	assert(full_throttle_duty(700, FULL_POWER_AT) == 1000);
	assert(full_throttle_duty(0, 255) == 1000);
	assert(full_throttle_duty(600, (FULL_POWER_FROM + FULL_POWER_AT) / 2) == 800);
	assert(!full_power_zone(FULL_POWER_FROM) && full_power_zone(FULL_POWER_FROM + 1));
	for (int t = 0; t <= 255; t++) {
		for (int d = 0; d <= 1000; d += 50) {
			uint16_t out = full_throttle_duty((uint16_t)d, (uint8_t)t);

			assert(out >= d && out <= 1000);
			if (t > 0) {
				assert(out >= full_throttle_duty((uint16_t)d, (uint8_t)(t - 1)));
			}
		}
	}
	/* The pedal's full count reaches full power. */
	assert((32767 >> 7) >= FULL_POWER_AT);
	return 0;
}
