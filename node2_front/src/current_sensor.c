/*
 * Ported from Lab 2 src/drivers/current_sensor.c and src/tasks/current_sensing.c.
 *
 * Changed from Lab 2: the ADC samples continuously, every CURRENT_SAMPLE_US, and
 * each reading covers a whole CURRENT_PERIOD_MS window. Lab 2 took one short
 * burst every 20 ms, which is also the servo's PWM period, so it always saw the
 * same part of the servo's cycle.
 */
#include "current_sensor.h"
#include "current_math.h"
#include "wcet.h"

#include <errno.h>
#include <stdlib.h>

#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include "lab3_config.h"
#include "node_config.h"

#define ZU DT_PATH(zephyr_user)

#define UV_PER_AMP   DT_PROP(ZU, current_uv_per_amp) /* at the ADC pin */
#define ZERO_WINDOWS 32                              /* 640 ms */
#define SCANS        (CURRENT_PERIOD_MS * 1000 / CURRENT_SAMPLE_US)

#define CURRENT_STACK_SIZE 1024

static const struct current_channel channels[] = CURRENT_CHANNELS;
#define NUM_CHANNELS ARRAY_SIZE(channels)

/* ADC1 channel of each sensor, in CURRENT_CHANNELS order. */
#define ADC_INPUT(node, prop, idx) DT_IO_CHANNELS_INPUT_BY_IDX(node, idx)
static const uint8_t adc_channel[] = {DT_FOREACH_PROP_ELEM_SEP(ZU, io_channels, ADC_INPUT, (,))};

BUILD_ASSERT(ARRAY_SIZE(adc_channel) == NUM_CHANNELS, "io-channels must match CURRENT_CHANNELS");
BUILD_ASSERT(CURRENT_SAMPLE_US % (USEC_PER_SEC / CONFIG_SYS_CLOCK_TICKS_PER_SEC) == 0,
	     "CURRENT_SAMPLE_US must be whole kernel ticks");

static const struct device *const adc_dev = DEVICE_DT_GET(DT_IO_CHANNELS_CTLR(ZU));

static int16_t samples[SCANS * NUM_CHANNELS];
static uint32_t channel_mask;
static int32_t zero_scaled[NUM_CHANNELS];
static atomic_t latest_ma[NUM_CHANNELS];
static atomic_t peak_ma[NUM_CHANNELS];
static atomic_t have_reading;
static current_sensor_cb window_cb;

K_THREAD_STACK_DEFINE(current_stack, CURRENT_STACK_SIZE);
static struct k_thread current_data;

/* Fills samples[] with one window; sleeps until it's done. */
static int read_window(void)
{
	const struct adc_sequence_options options = {
		.interval_us = CURRENT_SAMPLE_US,
		.extra_samplings = SCANS - 1,
	};
	const struct adc_sequence sequence = {
		.options = &options,
		.channels = channel_mask,
		.buffer = samples,
		.buffer_size = sizeof(samples),
		.resolution = 12,
	};
	int ret = adc_read(adc_dev, &sequence);

	/* -EBUSY: a scan started late, but all of them were taken. */
	return ret == -EBUSY ? 0 : ret;
}

static struct current_window summarize(int i)
{
	return current_summarize(samples, SCANS, NUM_CHANNELS,
				 current_slot(channel_mask, adc_channel[i]));
}

static void current_thread(void *p1, void *p2, void *p3)
{
	struct wcet_job job = WCET_JOB(WCET_CURRENT);

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		int ret = read_window();

		if (ret != 0) {
			atomic_set(&have_reading, 0); /* don't keep reporting an old value */
			k_msleep(CURRENT_PERIOD_MS);
			continue;
		}

		wcet_begin(&job);
		for (size_t i = 0; i < NUM_CHANNELS; i++) {
			struct current_window w = summarize(i);
			int32_t lo = current_to_ma(w.min * RAW_SCALE, zero_scaled[i], UV_PER_AMP);
			int32_t hi = current_to_ma(w.max * RAW_SCALE, zero_scaled[i], UV_PER_AMP);
			int32_t peak = MAX(abs(lo), abs(hi));

			int32_t mean = channels[i].polarity *
				       current_to_ma(w.mean_scaled, zero_scaled[i], UV_PER_AMP);

			atomic_set(&latest_ma[i], mean);
			if (window_cb) {
				window_cb((int)i, mean);
			}
			if (peak > atomic_get(&peak_ma[i])) {
				atomic_set(&peak_ma[i], peak);
			}
		}
		atomic_set(&have_reading, 1);
		wcet_end(&job);
	}
}

int current_sensor_init(void)
{
	int64_t sums[NUM_CHANNELS] = {0};
	int ret;

	if (!device_is_ready(adc_dev)) {
		return -ENODEV;
	}

	for (size_t i = 0; i < NUM_CHANNELS; i++) {
		struct adc_channel_cfg config = {
			.gain = ADC_GAIN_1,
			.reference = ADC_REF_INTERNAL,
			.acquisition_time = ADC_ACQ_TIME(ADC_ACQ_TIME_TICKS, 480),
			.channel_id = adc_channel[i],
		};

		ret = adc_channel_setup(adc_dev, &config);
		if (ret != 0) {
			return ret;
		}
		channel_mask |= BIT(adc_channel[i]);
	}

	printk("Calibrating current sensors (no load current)\n");
	k_msleep(100);
	for (int n = 0; n < ZERO_WINDOWS; n++) {
		ret = read_window();
		if (ret != 0) {
			return ret;
		}
		for (size_t i = 0; i < NUM_CHANNELS; i++) {
			sums[i] += summarize(i).mean_scaled;
		}
	}
	printk("Zero counts:");
	for (size_t i = 0; i < NUM_CHANNELS; i++) {
		zero_scaled[i] = (int32_t)(sums[i] / ZERO_WINDOWS);
		printk(" %s=%d", channels[i].name, (int)(zero_scaled[i] / RAW_SCALE));
	}
	printk("\n");

	k_thread_create(&current_data, current_stack, K_THREAD_STACK_SIZEOF(current_stack),
			current_thread, NULL, NULL, NULL, PRIO_CURRENT, 0, K_NO_WAIT);
	k_thread_name_set(&current_data, "current");
	return 0;
}

void current_sensor_set_callback(current_sensor_cb cb)
{
	window_cb = cb;
}

int current_sensor_count(void)
{
	return NUM_CHANNELS;
}

const char *current_sensor_name(int i)
{
	return channels[i].name;
}

bool current_sensor_get_ma(int i, int32_t *ma)
{
	*ma = (int32_t)atomic_get(&latest_ma[i]);
	return atomic_get(&have_reading) != 0;
}

int32_t current_sensor_take_peak_ma(int i)
{
	return (int32_t)atomic_clear(&peak_ma[i]);
}
