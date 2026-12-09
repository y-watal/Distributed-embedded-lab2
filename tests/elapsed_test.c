/* Host test for shared/elapsed.h: a timestamp newer than "now" must count as fresh. */
#include <assert.h>
#include <stdio.h>

#include "elapsed.h"

#define DEG_TIMEOUT_MS 44

int main(void)
{
	/* The bug: heartbeat stored at 1001 ms, the monitor read now = 1000 ms just before. */
	uint32_t now = 1000, heard = 1001;

	assert((uint32_t)(now - heard) > DEG_TIMEOUT_MS);  /* old check: "not heard" */
	assert(elapsed_ms(now, heard) <= DEG_TIMEOUT_MS);  /* fixed: heard */

	assert(elapsed_ms(1000, 990) == 10);
	assert(elapsed_ms(1000, 1000) == 0);
	assert(elapsed_ms(1000, 900) == 100);
	assert(elapsed_ms(5, 0xFFFFFFF0u) == 21);           /* across the 49-day wrap */
	assert(elapsed_ms(0xFFFFFFF0u, 5) == 0);            /* newer, across the wrap */

	assert(elapsed_ns(1000000, 1000001) == 0);
	assert(elapsed_ns(1000000, 400000) == 600000);
	printf("elapsed: all passed\n");
	return 0;
}
