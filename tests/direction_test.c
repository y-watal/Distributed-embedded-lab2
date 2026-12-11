/* Host test for node3_rear/src/direction.h: reverse engages only when stopped
 * with the throttle released; until then DRIVE holds (brakes). */
#include <assert.h>
#include <stdio.h>

#include "direction.h"

int main(void)
{
	struct direction d = {0};

	/* Forward selected, forward engaged: just drive. */
	assert(direction_step(&d, false, false, 300, 300) == DIRECTION_DRIVE);
	assert(!d.reverse);

	/* Reverse pressed while driving forward: hold, never switch under load. */
	assert(direction_step(&d, true, false, 300, 300) == DIRECTION_HOLD);
	assert(!d.reverse);
	/* Throttle released but still rolling: still hold (brake to a stop). */
	assert(direction_step(&d, true, true, 200, 180) == DIRECTION_HOLD);
	/* Stopped but throttle still pressed: hold. */
	assert(direction_step(&d, true, false, 0, 0) == DIRECTION_HOLD);
	/* One wheel still turning: hold. */
	assert(direction_step(&d, true, true, 10, 51) == DIRECTION_HOLD);
	/* Stopped (within 50 mm/s either way) and released: switch once. */
	assert(direction_step(&d, true, true, -50, 50) == DIRECTION_SWITCH);
	assert(d.reverse);
	assert(direction_step(&d, true, false, -200, -200) == DIRECTION_DRIVE);

	/* In reverse, wheel speed is measured the way the car is driven. */
	assert(direction_speed(&d, -200) == 200.0f);
	assert(direction_speed(&d, 30) == -30.0f);

	/* Back to forward: same rules. */
	assert(direction_step(&d, false, true, -300, -300) == DIRECTION_HOLD);
	assert(direction_step(&d, false, true, 0, 0) == DIRECTION_SWITCH);
	assert(!d.reverse);
	assert(direction_speed(&d, 200) == 200.0f);

	/* Pressing twice before stopping cancels the change: no switch, no hold. */
	assert(direction_step(&d, true, false, 300, 300) == DIRECTION_HOLD);
	assert(direction_step(&d, false, false, 300, 300) == DIRECTION_DRIVE);

	printf("direction: all checks passed\n");
	return 0;
}
