/* Host test for shared/overload.h, fed 20 ms current windows like the firmware. */
#include <assert.h>
#include <stdio.h>

#include "overload.h"

static struct overload fresh(void)
{
	return (struct overload){.limit_ma = 1000, .trip_ms = 100, .retry_ms = 2000};
}

/* Feeds `ms` worth of windows at `ma`; returns the time of the first trip, or -1. */
static long feed(struct overload *o, int ma, unsigned *t, unsigned ms)
{
	long tripped_at = -1;

	for (unsigned end = *t + ms; *t < end; *t += 20) {
		if (overload_step(o, ma, *t) && tripped_at < 0) {
			tripped_at = *t;
		}
	}
	return tripped_at;
}

int main(void)
{
	struct overload o = fresh();
	unsigned t = 0;

	/* Normal steering: 420 mA holding, 900 mA moving. Never trips. */
	assert(feed(&o, 420, &t, 5000) < 0);
	assert(feed(&o, 900, &t, 5000) < 0);

	/* A start-of-move spike above 1 A for 80 ms: let through. */
	assert(feed(&o, 1500, &t, 80) < 0);
	assert(feed(&o, 400, &t, 500) < 0);

	/* Exactly 1 A held: trips 100 ms after it started. */
	unsigned start = t;
	long at = feed(&o, 1000, &t, 100 + 20);
	assert(at == (long)start + 100);

	/* Off for 2 s (the servo draws nothing while off), then it tries again. */
	assert(overload_step(&o, 0, (unsigned)at + 1980));
	assert(!overload_step(&o, 0, (unsigned)at + 2000));
	t = (unsigned)at + 2000;

	/* Still jammed when it retries: trips again after another 100 ms. */
	start = t;
	at = feed(&o, 1300, &t, 400);
	assert(at == (long)start + 100);

	/* Dipping below the limit restarts the 100 ms. */
	o = fresh();
	t = 0;
	assert(feed(&o, 1200, &t, 80) < 0);
	assert(feed(&o, 600, &t, 20) < 0);
	assert(feed(&o, 1200, &t, 80) < 0);
	assert(!o.tripped);

	printf("overload: all passed\n");
	return 0;
}
