/*
 * Current sensors on ADC1, from Lab 2 (zero-current offset calibrated at boot).
 * The sensors a node reads are listed in node_config.h (CURRENT_CHANNELS); their
 * ADC channels and scale are in the overlay (zephyr,user io-channels and
 * current-uv-per-amp, the sensitivity at the ADC pin). The ADC samples every
 * CURRENT_SAMPLE_US; the low-priority CURRENT thread turns each CURRENT_PERIOD_MS
 * of samples into one reading.
 */
#ifndef CURRENT_SENSOR_H
#define CURRENT_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

struct current_channel {
	int8_t polarity; /* +1 / -1: positive current for our wiring direction */
	const char *name;
};

/*
 * Calibrates the zero offsets (blocks ~0.75 s; loads must carry no current),
 * then starts the CURRENT thread.
 */
int current_sensor_init(void);

int current_sensor_count(void);
const char *current_sensor_name(int i);

/* Mean current of channel i over the last window, in mA; false if there is none. */
bool current_sensor_get_ma(int i, int32_t *ma);

/* Called by the CURRENT thread with each new mean (mA), once per window and sensor. */
typedef void (*current_sensor_cb)(int i, int32_t ma);
void current_sensor_set_callback(current_sensor_cb cb);

/* Largest single sample (either direction) since the last call, in mA. */
int32_t current_sensor_take_peak_ma(int i);

#endif /* CURRENT_SENSOR_H */
