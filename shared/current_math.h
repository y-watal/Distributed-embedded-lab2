/* Current sensor arithmetic for N2 and N3. Plain C: host test in tests/current_math_test.c. */
#ifndef CURRENT_MATH_H
#define CURRENT_MATH_H

#include <stdint.h>

#define ADC_REFERENCE_UV 3300000
#define ADC_COUNTS       4096
#define RAW_SCALE        256 /* means and zero offsets are kept in 1/256 count */

/* Where a channel sits in each scan: the ADC returns them by channel number. */
static inline int current_slot(uint32_t channel_mask, uint8_t channel)
{
	return __builtin_popcount(channel_mask & ((1u << channel) - 1u));
}

/* (raw - zero) in 1/256 count -> mA, for a sensor giving uv_per_amp at the ADC pin. */
static inline int32_t current_to_ma(int32_t raw_scaled, int32_t zero_scaled, int32_t uv_per_amp)
{
	int64_t delta = (int64_t)raw_scaled - zero_scaled;

	return (int32_t)(delta * ADC_REFERENCE_UV * 1000 /
			 ((int64_t)RAW_SCALE * ADC_COUNTS * uv_per_amp));
}

struct current_window {
	int32_t mean_scaled;
	int16_t min, max;
};

/* One channel of a buffer holding `scans` scans of `channels` samples each. */
static inline struct current_window current_summarize(const int16_t *buf, int scans, int channels,
						      int slot)
{
	struct current_window w = {0, buf[slot], buf[slot]};
	int64_t sum = 0;

	for (int n = 0; n < scans; n++) {
		int16_t s = buf[n * channels + slot];

		sum += s;
		w.min = s < w.min ? s : w.min;
		w.max = s > w.max ? s : w.max;
	}
	w.mean_scaled = (int32_t)(sum * RAW_SCALE / scans);
	return w;
}

#endif /* CURRENT_MATH_H */
