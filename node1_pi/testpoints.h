/*
 * Test points, LEDs and the self-test button on the Pi (N1) for the C cockpit
 * code, BCM GPIO numbering. Same pins as testpoints.py; full map in
 * docs/lab3_pin_map.md.
 *
 * Default: the car PCB (header J301). `make BOARD=breadboard` selects the old
 * Lab 3/5 breadboard wiring. Never run a breadboard build on the PCB: it drives
 * GPIO17, which the PCB's self-test button shorts to GND.
 *
 * Raw register access through /dev/gpiomem (the Lab 2 approach), so a toggle
 * is one store with no syscall - cheap enough to bracket latency measurements.
 *
 *   if (tp_init() < 0) perror("tp_init");
 *   tp_toggle(TP_UDP_RX);
 *   tp_set(TP_ERR, 1);
 */
#ifndef TESTPOINTS_H
#define TESTPOINTS_H

#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

/* -1: not on this board; tp_set() and tp_toggle() ignore it. */
#ifdef PI_BREADBOARD
#define TP_BOARD "breadboard"
enum {
	TP_UDP_RX   = 5,   /* row 3, header pin 29 */
	TP_CMD_TX   = 6,   /* row 4, header pin 31 */
	TP_CAN_TX_A = 13,  /* row 5, header pin 33 */
	TP_CAN_TX_B = 19,  /* row 6, header pin 35 */
	TP_DEG_A    = 26,  /* row 7, header pin 37, LED */
	TP_DEG_B    = 16,  /* row 8, header pin 36, LED */
	TP_ERR      = 20,  /* row 9, header pin 38 (added row) */
	/* Lab 5 (gtime.c, raft_node.c) */
	TP_PPS      = 12,  /* header pin 32: rising edge each global second */
	TP_SYNC     = 21,  /* header pin 40, LED: leader or synced follower */
	TP_LEADER   = 17,  /* header pin 11, LED: N1 is the Raft leader */
	TP_REF_RX   = 27,  /* header pin 13: toggles per REF used (follower) */
	TP_CAN_RX_A = -1,
	TP_CAN_RX_B = -1,
	TP_BUTTON   = -1,
};
#else
#define TP_BOARD "PCB"
enum {
	TP_UDP_RX   = 5,   /* TP301, header pin 29 */
	TP_CMD_TX   = 6,   /* TP302, header pin 31 */
	TP_CAN_TX_A = 12,  /* TP311, header pin 32 */
	TP_CAN_TX_B = 13,  /* TP303, header pin 33 */
	TP_CAN_RX_A = 19,  /* TP304, header pin 35 */
	TP_CAN_RX_B = 16,  /* TP312, header pin 36 */
	TP_DEG_A    = 27,  /* TP308, header pin 13, LED */
	TP_DEG_B    = 22,  /* TP309, header pin 15, LED */
	TP_ERR      = 23,  /* TP310, header pin 16, LED */
	TP_BUTTON   = 17,  /* TP307, header pin 11: INPUT, S301 to GND, no resistor */
	/* Lab 5: not routed on the PCB, only on the J301 header pins */
	TP_PPS      = 26,  /* header pin 37: rising edge each global second */
	TP_SYNC     = 21,  /* header pin 40: leader or synced follower */
	TP_LEADER   = 20,  /* header pin 38: N1 is the Raft leader */
	TP_REF_RX   = 18,  /* header pin 12: toggles per REF used (follower) */
};
#endif

/* Outputs only: TP_BUTTON must never be in this list. */
static const int tp_all[] = {TP_UDP_RX, TP_CMD_TX, TP_CAN_TX_A, TP_CAN_TX_B,
			     TP_CAN_RX_A, TP_CAN_RX_B, TP_DEG_A, TP_DEG_B, TP_ERR,
			     TP_PPS, TP_SYNC, TP_LEADER, TP_REF_RX};

#define TP_GPSET0 7  /* register word offsets, BCM2835/2711 */
#define TP_GPCLR0 10
#define TP_GPLEV0 13
#define TP_PUP_PDN0 57 /* BCM2711 (Pi 4) only: 2 bits per GPIO, 1 = pull-up */
#define TP_NOT_2711 0x6770696fu /* what older chips read back past their last register */

static volatile uint32_t *tp_gpio;
static uint32_t tp_state; /* current output level, one bit per GPIO */
static bool tp_button_ready;

static inline void tp_set(int gpio, int level)
{
	if (!tp_gpio || gpio < 0) {
		return;
	}
	if (level) {
		__atomic_or_fetch(&tp_state, 1u << gpio, __ATOMIC_RELAXED);
		tp_gpio[TP_GPSET0] = 1u << gpio;
	} else {
		__atomic_and_fetch(&tp_state, ~(1u << gpio), __ATOMIC_RELAXED);
		tp_gpio[TP_GPCLR0] = 1u << gpio;
	}
}

/*
 * Safe to call from several threads: the level bookkeeping is atomic, so
 * threads toggling different pins never disturb each other. (Two threads
 * toggling the same pin at the same instant can still swap the order of the
 * two edges; give each latency-critical pin one owner.)
 */
static inline void tp_toggle(int gpio)
{
	if (!tp_gpio || gpio < 0) {
		return;
	}
	uint32_t s = __atomic_xor_fetch(&tp_state, 1u << gpio, __ATOMIC_RELAXED);

	tp_gpio[(s >> gpio) & 1u ? TP_GPSET0 : TP_GPCLR0] = 1u << gpio;
}

/* Drives every test point low (call on exit). */
static inline void tp_all_low(void)
{
	for (unsigned i = 0; i < sizeof(tp_all) / sizeof(tp_all[0]); i++) {
		tp_set(tp_all[i], 0);
	}
}

/* True while the self-test button is held (active low). */
static inline bool tp_button_down(void)
{
	return tp_button_ready && !((tp_gpio[TP_GPLEV0] >> (TP_BUTTON & 31)) & 1u);
}

/*
 * The button as an input with the internal pull-up (the PCB has none). Without
 * a pull-up the pin would read as held down, so on anything but a Pi 4 the
 * button stays off.
 */
static inline void tp_button_init(void)
{
	if (TP_BUTTON < 0) {
		return;
	}
	int g = TP_BUTTON & 31;
	int pull = TP_PUP_PDN0 + g / 16, shift = (g % 16) * 2;

	tp_gpio[g / 10] &= ~(0x7u << ((g % 10) * 3)); /* input */
	if (tp_gpio[TP_PUP_PDN0 + 4] == TP_NOT_2711) {
		return;
	}
	tp_gpio[pull] = (tp_gpio[pull] & ~(0x3u << shift)) | (0x1u << shift);
	/* let the pull-up charge the wire before the first read */
	nanosleep(&(struct timespec){.tv_nsec = 100000}, NULL);
	tp_button_ready = true;
}

/*
 * Maps the GPIO block, makes the button an input and every test point an
 * output, driven low.
 */
static inline int tp_init(void)
{
	/* Test hook (test_cockpit.py): a plain file standing in for the registers. */
	const char *path = getenv("COCKPIT_TEST_GPIO");
	int fd = open(path ? path : "/dev/gpiomem", O_RDWR | O_SYNC);

	if (fd < 0) {
		return -1;
	}
	void *map = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	close(fd);
	if (map == MAP_FAILED) {
		return -1;
	}
	tp_gpio = (volatile uint32_t *)map;
	tp_button_init();

	for (unsigned i = 0; i < sizeof(tp_all) / sizeof(tp_all[0]); i++) {
		int g = tp_all[i];

		if (g < 0) {
			continue;
		}
		int reg = g / 10, shift = (g % 10) * 3;

		tp_gpio[reg] = (tp_gpio[reg] & ~(0x7u << shift)) | (0x1u << shift); /* output */
		tp_set(g, 0);
	}
	return 0;
}

/*
 * The mapping above is static per file, so only cockpit.c (which calls
 * tp_init) can drive pins. Other files go through these, defined there.
 */
void pi_tp_set(int gpio, int level);
void pi_tp_toggle(int gpio);

#endif /* TESTPOINTS_H */
