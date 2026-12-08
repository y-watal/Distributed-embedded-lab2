/*
 * Lab 2's wheel speed controller: feedforward + PI(D) -> motor duty in permille.
 * Plain C, so tests/speed_pid_test.c can run it on the host.
 */
#ifndef SPEED_PID_H
#define SPEED_PID_H

#include <stdint.h>

/* Lab 2 tuning */
#define MAX_TARGET_SPEED_MM_S  650.0f /* measured speed at about 70 % PWM */
#define PID_KP                 1.0f
#define PID_KI                 2.0f
#define PID_KD                 0.0f
#define FEEDFORWARD_START_DUTY 550.0f /* full throttle starts near 70 % */
#define FEEDFORWARD_FULL_DUTY  700.0f
#define MAX_OUTPUT_DUTY        1000.0f
#define PID_INTEGRAL_LIMIT     400.0f

/*
 * The motors are only ever driven forward, so a wheel reading backward faster
 * than this has its encoder (or motor) reversed. Correcting on that reading
 * would run the motor up to full power.
 */
#define REVERSED_SPEED_MM_S 100.0f

struct speed_pid {
	float integral;
	float previous_speed;
};

static inline float clamp_float(float value, float minimum, float maximum)
{
	return value < minimum ? minimum : (value > maximum ? maximum : value);
}

static inline void reset_pid(struct speed_pid *pid)
{
	pid->integral = 0.0f;
	pid->previous_speed = 0.0f;
}

/* The duty for a target speed with no correction. */
static inline float speed_feedforward(float target)
{
	return FEEDFORWARD_START_DUTY +
	       (FEEDFORWARD_FULL_DUTY - FEEDFORWARD_START_DUTY) * target / MAX_TARGET_SPEED_MM_S;
}

/* Lab 2's speed_to_duty(), plus the reversed-encoder fallback to feedforward. */
static inline uint16_t speed_to_duty(struct speed_pid *pid, float target, float measured,
				     float elapsed_s)
{
	float feedforward = speed_feedforward(target);

	if (measured < -REVERSED_SPEED_MM_S) {
		reset_pid(pid);
		return (uint16_t)clamp_float(feedforward, 0.0f, MAX_OUTPUT_DUTY);
	}

	float error = target - measured;
	float speed_derivative = (measured - pid->previous_speed) / elapsed_s;
	float next_integral = clamp_float(pid->integral + PID_KI * error * elapsed_s,
					  -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT);
	float output = feedforward + PID_KP * error + next_integral - PID_KD * speed_derivative;

	/* Hold the integral when output is saturated in the error direction. */
	if (!((output > MAX_OUTPUT_DUTY && error > 0.0f) || (output < 0.0f && error < 0.0f))) {
		pid->integral = next_integral;
	}
	output = feedforward + PID_KP * error + pid->integral - PID_KD * speed_derivative;
	pid->previous_speed = measured;
	return (uint16_t)clamp_float(output, 0.0f, MAX_OUTPUT_DUTY);
}

#endif /* SPEED_PID_H */
