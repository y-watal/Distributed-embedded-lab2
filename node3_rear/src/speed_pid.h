/*
 * Lab 2's wheel speed controller: feedforward + PI(D) -> motor duty in permille.
 * Plain C, so tests/speed_pid_test.c can run it on the host.
 */
#ifndef SPEED_PID_H
#define SPEED_PID_H

#include <stdbool.h>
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

/*
 * Full throttle is full power. The speed loop tops out at MAX_TARGET_SPEED_MM_S
 * (about 70 % duty), so at the top of the pedal the duty blends linearly from
 * the loop's output (at FULL_POWER_FROM) to MAX_OUTPUT_DUTY (at FULL_POWER_AT
 * and above), whatever the wheel speed. Throttle in CTRL counts, 0..255.
 */
#define FULL_POWER_FROM 230 /* about 90 % pedal */
#define FULL_POWER_AT   250 /* about 98 %: a fully pressed pedal always gets here */

/* True when the throttle is in the blend: the speed loop's correction should
 * restart (its target is below what the motors are driven to). */
static inline bool full_power_zone(uint8_t throttle)
{
	return throttle > FULL_POWER_FROM;
}

static inline uint16_t full_throttle_duty(uint16_t duty, uint8_t throttle)
{
	if (throttle <= FULL_POWER_FROM) {
		return duty;
	}
	if (throttle >= FULL_POWER_AT) {
		return (uint16_t)MAX_OUTPUT_DUTY;
	}
	float k = (float)(throttle - FULL_POWER_FROM) / (float)(FULL_POWER_AT - FULL_POWER_FROM);
	float out = (float)duty + (MAX_OUTPUT_DUTY - (float)duty) * k;

	return (uint16_t)clamp_float(out, 0.0f, MAX_OUTPUT_DUTY);
}

#endif /* SPEED_PID_H */
