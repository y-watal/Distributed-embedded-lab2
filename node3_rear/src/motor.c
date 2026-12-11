/*
 * Ported from Lab 2 src/drivers/motor.c. Changes: pins and PWM channels come
 * from the devicetree (zephyr,user hbridge-gpios, pwms "motor_left" /
 * "motor_right"), and the PA7 debug toggle is now the PWM_SET test point.
 *
 * PWM_SET toggles on every successful motor_brake(), motor_set_duties_permille()
 * and motor_set_drive_allowed(false) call, even when the output was already
 * in that state (the hardware write is skipped then, the edge isn't). Not on
 * motor_init() or motor_set_drive_allowed(true) (an enable, not a command).
 */
#include "motor.h"

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>

#include "tp.h"

#define ZU DT_PATH(zephyr_user)

/* Overlay: the motors are wired the other way round from Lab 2 (the PCB). */
#define REVERSED DT_NODE_HAS_PROP(ZU, motors_reversed)

enum motor_pin { IN1, IN2, IN3, IN4 };

enum motor_mode {
	MOTOR_MODE_UNKNOWN,
	MOTOR_MODE_COAST,
	MOTOR_MODE_BRAKE,
	MOTOR_MODE_DRIVE,
};

static const struct gpio_dt_spec input_pins[] = {
	GPIO_DT_SPEC_GET_BY_IDX(ZU, hbridge_gpios, 0),
	GPIO_DT_SPEC_GET_BY_IDX(ZU, hbridge_gpios, 1),
	GPIO_DT_SPEC_GET_BY_IDX(ZU, hbridge_gpios, 2),
	GPIO_DT_SPEC_GET_BY_IDX(ZU, hbridge_gpios, 3),
};

static const struct pwm_dt_spec left_enable = PWM_DT_SPEC_GET_BY_NAME(ZU, motor_left);
static const struct pwm_dt_spec right_enable = PWM_DT_SPEC_GET_BY_NAME(ZU, motor_right);

K_MUTEX_DEFINE(motor_mutex);

static bool initialized;
static bool drive_allowed;
static enum motor_mode current_mode = MOTOR_MODE_UNKNOWN;
static uint16_t current_left_duty;
static uint16_t current_right_duty;
static bool reverse;         /* motor_mutex: direction requested */
static bool current_reverse; /* motor_mutex: direction the inputs are set for */

static int set_input(enum motor_pin pin, int value)
{
	return gpio_pin_set_dt(&input_pins[pin], value);
}

static int set_enable_pulses(uint32_t left_pulse, uint32_t right_pulse)
{
	int ret = pwm_set_pulse_dt(&left_enable, left_pulse);

	if (ret < 0) {
		return ret;
	}
	ret = pwm_set_pulse_dt(&right_enable, right_pulse);
	if (ret < 0) {
		pwm_set_pulse_dt(&left_enable, 0);
	}
	return ret;
}

static void disable_outputs(void)
{
	pwm_set_pulse_dt(&left_enable, 0);
	pwm_set_pulse_dt(&right_enable, 0);
}

static int set_inputs(int in1, int in2, int in3, int in4)
{
	int ret = set_input(IN1, in1);

	ret = ret ? ret : set_input(IN2, in2);
	ret = ret ? ret : set_input(IN3, in3);
	ret = ret ? ret : set_input(IN4, in4);
	return ret;
}

static int brake_locked(void)
{
	if (current_mode == MOTOR_MODE_BRAKE) {
		return 0;
	}

	int ret = set_enable_pulses(0, 0);

	/* Equal inputs with enable high select L298 braking. */
	ret = ret ? ret : set_inputs(0, 0, 0, 0);
	ret = ret ? ret : set_enable_pulses(left_enable.period, right_enable.period);
	if (ret < 0) {
		disable_outputs();
		return ret;
	}

	current_mode = MOTOR_MODE_BRAKE;
	current_left_duty = 0;
	current_right_duty = 0;
	return 0;
}

static int coast_locked(void)
{
	if (current_mode == MOTOR_MODE_COAST) {
		return 0;
	}

	int ret = set_enable_pulses(0, 0);

	if (ret < 0) {
		return ret;
	}
	current_mode = MOTOR_MODE_COAST;
	current_left_duty = 0;
	current_right_duty = 0;
	return 0;
}

static int drive_locked(uint16_t left_duty, uint16_t right_duty)
{
	int ret;

	if (current_mode == MOTOR_MODE_DRIVE && current_reverse == reverse &&
	    current_left_duty == left_duty && current_right_duty == right_duty) {
		return 0;
	}

	if (current_mode != MOTOR_MODE_DRIVE || current_reverse != reverse) {
		/* Both motors forward (or both backward) in the vehicle frame. */
		bool backward = REVERSED != reverse;

		ret = set_enable_pulses(0, 0);
		ret = ret ? ret : (backward ? set_inputs(1, 0, 0, 1) : set_inputs(0, 1, 1, 0));
		if (ret < 0) {
			return ret;
		}
		current_reverse = reverse;
	}

	uint32_t left_pulse = (uint32_t)((uint64_t)left_enable.period * left_duty / 1000U);
	uint32_t right_pulse = (uint32_t)((uint64_t)right_enable.period * right_duty / 1000U);

	ret = set_enable_pulses(left_pulse, right_pulse);
	if (ret < 0) {
		disable_outputs();
		return ret;
	}

	current_mode = MOTOR_MODE_DRIVE;
	current_left_duty = left_duty;
	current_right_duty = right_duty;
	return 0;
}

int motor_init(void)
{
	int ret;

	if (!pwm_is_ready_dt(&left_enable) || !pwm_is_ready_dt(&right_enable)) {
		return -ENODEV;
	}
	ret = set_enable_pulses(0, 0);
	if (ret < 0) {
		return ret;
	}

	for (size_t i = 0; i < ARRAY_SIZE(input_pins); i++) {
		if (!gpio_is_ready_dt(&input_pins[i])) {
			return -ENODEV;
		}
		ret = gpio_pin_configure_dt(&input_pins[i], GPIO_OUTPUT_INACTIVE);
		if (ret < 0) {
			return ret;
		}
	}

	drive_allowed = false;
	current_mode = MOTOR_MODE_UNKNOWN;
	ret = brake_locked();
	if (ret < 0) {
		disable_outputs();
		return ret;
	}
	initialized = true;
	return 0;
}

void motor_set_reverse(bool r)
{
	k_mutex_lock(&motor_mutex, K_FOREVER);
	reverse = r;
	k_mutex_unlock(&motor_mutex);
}

int motor_set_drive_allowed(bool allowed)
{
	int ret;

	k_mutex_lock(&motor_mutex, K_FOREVER);
	if (!initialized) {
		k_mutex_unlock(&motor_mutex);
		return -ENODEV;
	}

	if (allowed) {
		ret = coast_locked();
		if (ret == 0) {
			drive_allowed = true;
		}
	} else {
		drive_allowed = false;
		ret = brake_locked();
		if (ret < 0) {
			disable_outputs();
			current_mode = MOTOR_MODE_UNKNOWN;
		} else {
			tp_toggle(TP_PWM_SET); /* brake set (fail-safe) */
		}
	}
	k_mutex_unlock(&motor_mutex);
	return ret;
}

int motor_brake(void)
{
	k_mutex_lock(&motor_mutex, K_FOREVER);
	if (!initialized) {
		k_mutex_unlock(&motor_mutex);
		return -ENODEV;
	}

	int ret = brake_locked();

	if (ret < 0) {
		disable_outputs();
		current_mode = MOTOR_MODE_UNKNOWN;
	} else {
		tp_toggle(TP_PWM_SET); /* brake set */
	}
	k_mutex_unlock(&motor_mutex);
	return ret;
}

int motor_set_duties_permille(uint16_t left_duty, uint16_t right_duty)
{
	if (left_duty > 1000 || right_duty > 1000) {
		return -EINVAL;
	}

	k_mutex_lock(&motor_mutex, K_FOREVER);
	if (!initialized) {
		k_mutex_unlock(&motor_mutex);
		return -ENODEV;
	}
	if (!drive_allowed) {
		k_mutex_unlock(&motor_mutex);
		return -EPERM;
	}

	int ret = (left_duty == 0 && right_duty == 0) ? coast_locked()
						      : drive_locked(left_duty, right_duty);

	if (ret < 0) {
		disable_outputs();
		current_mode = MOTOR_MODE_UNKNOWN;
	} else {
		tp_toggle(TP_PWM_SET); /* duty set (0 = coast) */
	}
	k_mutex_unlock(&motor_mutex);
	return ret;
}
