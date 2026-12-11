/*
 * Forward / reverse for DRIVE (drive.c). The driver selects a direction (the
 * CTRL_REVERSE bit); the motors change direction only when the car has stopped
 * and the throttle is released, so a press while moving never reverses the
 * motors under load. Until then DRIVE brakes. Plain C: host test in
 * tests/direction_test.c.
 */
#ifndef DIRECTION_H
#define DIRECTION_H

#include <stdbool.h>
#include <stdint.h>

/* Both wheels at or below this (either sign) counts as stopped. */
#define DIRECTION_STOPPED_MM_S 50
/* Reverse target speed: this fraction of the forward one for the same throttle. */
#define REVERSE_SPEED_FRACTION 0.5f

struct direction {
	bool reverse; /* engaged: the way the motors are driven */
};

enum direction_action {
	DIRECTION_DRIVE,  /* drive (or coast) in d->reverse's direction */
	DIRECTION_SWITCH, /* just engaged the selected direction: set the motors, then drive */
	DIRECTION_HOLD,   /* selected differs from engaged: brake until stopped and released */
};

static inline int32_t direction_abs(int32_t v)
{
	return v < 0 ? -v : v;
}

static inline enum direction_action direction_step(struct direction *d, bool selected,
						   bool throttle_released, int32_t speed_l_mm_s,
						   int32_t speed_r_mm_s)
{
	if (selected == d->reverse) {
		return DIRECTION_DRIVE;
	}
	if (throttle_released && direction_abs(speed_l_mm_s) <= DIRECTION_STOPPED_MM_S &&
	    direction_abs(speed_r_mm_s) <= DIRECTION_STOPPED_MM_S) {
		d->reverse = selected;
		return DIRECTION_SWITCH;
	}
	return DIRECTION_HOLD;
}

/* Wheel speed in the engaged direction: positive when moving the way driven. */
static inline float direction_speed(const struct direction *d, int32_t speed_mm_s)
{
	return (float)(d->reverse ? -speed_mm_s : speed_mm_s);
}

#endif /* DIRECTION_H */
