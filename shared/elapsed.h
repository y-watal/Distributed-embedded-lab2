/*
 * Time since a timestamp that another thread may have written after "now" was
 * read: a thread takes the time, is preempted, and a higher-priority receive path
 * stores a newer timestamp. Plain unsigned subtraction then wraps to a huge age
 * ("not heard for 49 days") instead of 0. Shared by the STM32s and the Pi.
 */
#ifndef ELAPSED_H
#define ELAPSED_H

#include <stdint.h>

static inline uint32_t elapsed_ms(uint32_t now, uint32_t then)
{
	return (int32_t)(now - then) > 0 ? now - then : 0;
}

static inline uint64_t elapsed_ns(uint64_t now, uint64_t then)
{
	return now > then ? now - then : 0;
}

#endif /* ELAPSED_H */
