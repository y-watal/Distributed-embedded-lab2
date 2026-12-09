/*
 * Actuator overcurrent (N2 servo, N3 motors): trips when the 20 ms mean current
 * stays at or above the limit for trip_ms, stays tripped (actuator off) for
 * retry_ms, then lets it try again.
 * Plain C: host test in tests/overload_test.c.
 */
#ifndef OVERLOAD_H
#define OVERLOAD_H

#include <stdbool.h>
#include <stdint.h>

struct overload {
	int32_t limit_ma;
	uint32_t trip_ms, retry_ms;
	bool above, tripped;
	uint32_t since_ms; /* start of the run above the limit, or of the trip */
};

/* One current reading; returns true while tripped. */
static inline bool overload_step(struct overload *o, int32_t ma, uint32_t now_ms)
{
	if (o->tripped) {
		if ((uint32_t)(now_ms - o->since_ms) >= o->retry_ms) {
			o->tripped = false;
			o->above = false;
		}
		return o->tripped;
	}
	if (ma < o->limit_ma) {
		o->above = false;
		return false;
	}
	if (!o->above) {
		o->above = true;
		o->since_ms = now_ms;
	}
	if ((uint32_t)(now_ms - o->since_ms) >= o->trip_ms) {
		o->tripped = true;
		o->since_ms = now_ms;
	}
	return o->tripped;
}

#endif /* OVERLOAD_H */
