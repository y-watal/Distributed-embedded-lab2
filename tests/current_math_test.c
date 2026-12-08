/* Host test for the current sensor scaling and channel order (shared/current_math.h). */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

#include "current_math.h"

#define SERVO_UV 800000 /* INA180A1 (x20) across 40 mOhm */
#define MOTOR_UV 92500  /* ACS712-05B, 185 mV/A, behind a 2:1 divider */

int main(void)
{
	for (int counts = 0; counts <= 4000; counts += 50) {
		int zero = 37;

		/* The schematic's servo formula: I_mA = (counts - offset_counts) * 1.007 */
		int ma = current_to_ma((counts + zero) * RAW_SCALE, zero * RAW_SCALE, SERVO_UV);
		assert(abs(ma - (int)(counts * 1.007)) <= 1);

		/* Lab 2's motor formula */
		ma = current_to_ma(counts * RAW_SCALE, 1551 * RAW_SCALE, MOTOR_UV);
		assert(ma == (int)((long long)(counts - 1551) * 3300 * 2 * 1000 / (4096 * 185)));
	}

	/* 1 A through a motor sensor moves the pin 92.5 mV: about 115 counts. */
	assert(abs(current_to_ma((1551 + 115) * RAW_SCALE, 1551 * RAW_SCALE, MOTOR_UV) - 1000) < 5);

	/* N3 lists left (channel 10) first, but the ADC returns right (9) first. */
	uint32_t mask = (1u << 10) | (1u << 9);
	const int16_t buf[] = {100, 2000, 102, 2004, 104, 2002}; /* R, L, R, L, ... */
	struct current_window left = current_summarize(buf, 3, 2, current_slot(mask, 10));
	struct current_window right = current_summarize(buf, 3, 2, current_slot(mask, 9));

	assert(left.mean_scaled == 2002 * RAW_SCALE && left.min == 2000 && left.max == 2004);
	assert(right.mean_scaled == 102 * RAW_SCALE && right.min == 100 && right.max == 104);
	assert(current_slot(1u << 0, 0) == 0); /* N2: the servo alone */

	printf("current_math: all passed\n");
	return 0;
}
