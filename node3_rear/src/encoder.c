/*
 * Ported from Lab 2 src/drivers/encoder.c. Timers and counting direction come
 * from the overlay.
 */
#include "encoder.h"

#include <errno.h>
#include <stdbool.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>

#include <stm32_ll_tim.h>

#define COUNTS_PER_WHEEL_REV   1316
#define WHEEL_CIRCUMFERENCE_UM 235619

/* Counts up going forward, unless the overlay says it counts down. */
#define ZU         DT_PATH(zephyr_user)
#define LEFT_SIGN  (DT_NODE_HAS_PROP(ZU, left_encoder_counts_down) ? -1 : 1)
#define RIGHT_SIGN (DT_NODE_HAS_PROP(ZU, right_encoder_counts_down) ? -1 : 1)

#define ENCODER_TIMER(label) ((TIM_TypeDef *)DT_REG_ADDR(DT_PARENT(DT_NODELABEL(label))))

static const struct device *const left_device = DEVICE_DT_GET(DT_NODELABEL(left_encoder));
static const struct device *const right_device = DEVICE_DT_GET(DT_NODELABEL(right_encoder));

struct encoder_state {
	TIM_TypeDef *timer;
	uint32_t previous;
	int64_t total;
};

static struct encoder_state left = {.timer = ENCODER_TIMER(left_encoder)};
static struct encoder_state right = {.timer = ENCODER_TIMER(right_encoder)};

static int64_t previous_time_ms;
static bool initialized;

static int64_t update_count(struct encoder_state *encoder)
{
	uint32_t current = LL_TIM_GetCounter(encoder->timer);
	int64_t modulus = (int64_t)LL_TIM_GetAutoReload(encoder->timer) + 1;
	int64_t delta = (int64_t)current - encoder->previous;

	/* Account for timer rollover between reads. */
	if (delta > modulus / 2) {
		delta -= modulus;
	} else if (delta < -(modulus / 2)) {
		delta += modulus;
	}
	encoder->previous = current;
	encoder->total += delta;
	return delta;
}

static int32_t velocity_mm_s(int64_t count_delta, int64_t elapsed_ms)
{
	if (elapsed_ms <= 0) {
		return 0;
	}
	/* The unit conversions cancel to produce mm/s. */
	return (int32_t)(count_delta * WHEEL_CIRCUMFERENCE_UM / (COUNTS_PER_WHEEL_REV * elapsed_ms));
}

int encoder_init(void)
{
	if (!device_is_ready(left_device) || !device_is_ready(right_device)) {
		return -ENODEV;
	}
	left.previous = LL_TIM_GetCounter(left.timer);
	right.previous = LL_TIM_GetCounter(right.timer);
	left.total = 0;
	right.total = 0;
	previous_time_ms = k_uptime_get();
	initialized = true;
	return 0;
}

int encoder_read(struct encoder_readings *readings)
{
	if (readings == NULL || !initialized) {
		return -EINVAL;
	}

	int64_t now_ms = k_uptime_get();
	int64_t elapsed_ms = now_ms - previous_time_ms;
	int64_t left_delta = update_count(&left) * LEFT_SIGN;
	int64_t right_delta = update_count(&right) * RIGHT_SIGN;

	readings->left_count = left.total * LEFT_SIGN;
	readings->right_count = right.total * RIGHT_SIGN;
	readings->left_velocity_mm_s = velocity_mm_s(left_delta, elapsed_ms);
	readings->right_velocity_mm_s = velocity_mm_s(right_delta, elapsed_ms);
	previous_time_ms = now_ms;
	return 0;
}
