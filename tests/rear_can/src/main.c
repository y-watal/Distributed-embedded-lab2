/*
 * Rear node (N3) CAN test. Checks each MCP2515 on its own, then talks to the Pi.
 * The plan and how to read the results: README.md.
 *
 *   SPI      registers written and read back, and each chip select reaches its own chip
 *   CRYSTAL  a frame timed in the chip's internal loopback, which ignores the bus
 *   INT      the chip's interrupt line reaches the STM32
 *   LINE     the receive line goes idle (listen-only: nothing is sent)
 *   then     5A1 (bus A) / 5B1 (bus B) ten times a second; 123 is answered with 5A2 / 5B2
 */
#include <stdio.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "hal.h"

#define CMD_RESET   0xC0
#define CMD_READ    0x03
#define CMD_WRITE   0x02
#define CMD_BITMOD  0x05
#define CMD_RTS     0x80

#define R_CANSTAT   0x0E
#define R_CANCTRL   0x0F
#define R_TEC       0x1C
#define R_CNF3      0x28 /* CNF3, CNF2, CNF1, CANINTE, CANINTF, EFLG */
#define R_CANINTE   0x2B
#define R_CANINTF   0x2C
#define R_EFLG      0x2D
#define R_TXB(n)    (0x30 + 0x10 * (n)) /* CTRL, SIDH, SIDL, EID8, EID0, DLC, D0-7 */
#define R_RXB(n)    (0x60 + 0x10 * (n))

#define MODE_NORMAL   0
#define MODE_LOOPBACK 2
#define MODE_LISTEN   3
#define MODE_CONFIG   4

#define IF_RX0  BIT(0)
#define IF_RX1  BIT(1)
#define IF_TX0  BIT(2)
#define IF_MERR BIT(7)

#define TX_REQ  BIT(3)
#define TX_ERR  BIT(4)
#define TX_MLOA BIT(5)

/* 16 MHz, 16 tq per bit, sampled at 87.5 %, as the real firmware and the Pi. */
#define CNF3_VAL     0x01
#define CNF2_VAL     0xB5
#define CNF1_500K    0x40
#define CNF1_62K5    0x47
#define SLOW_BIT_US  16
#define CRYSTAL_KHZ  16000

#define ID_PING 0x123

enum { T_SPI, T_CRYSTAL, T_INT, T_LINE, NUM_TESTS };
static const char *const test_name[NUM_TESTS] = {"SPI", "CRYSTAL", "INT", "LINE"};
enum result { SKIP, PASS, FAIL };
static const char *const result_name[] = {"skip", "PASS", "FAIL"};

static enum result result[2][NUM_TESTS];
static char detail[2][NUM_TESTS][72];
static bool clock_runs[2];

struct link {
	bool running;
	uint8_t count;
	uint32_t ok, unacked, rx, replies;
	uint8_t last_tx_flags;
};
static struct link link[2];
static const uint16_t beacon_id[2] = {0x5A1, 0x5B1};

/* ---- MCP2515 access ---- */

static void rd(int c, uint8_t reg, uint8_t *out, size_t n)
{
	uint8_t b[16] = {CMD_READ, reg};

	if (hal_xfer(c, b, n + 2) != 0) {
		memset(b, 0xFF, sizeof(b));
	}
	memcpy(out, b + 2, n);
}

static uint8_t rd1(int c, uint8_t reg)
{
	uint8_t v;

	rd(c, reg, &v, 1);
	return v;
}

static void wr(int c, uint8_t reg, const uint8_t *in, size_t n)
{
	uint8_t b[16] = {CMD_WRITE, reg};

	memcpy(b + 2, in, n);
	(void)hal_xfer(c, b, n + 2);
}

static void wr1(int c, uint8_t reg, uint8_t v)
{
	wr(c, reg, &v, 1);
}

static void bitmod(int c, uint8_t reg, uint8_t mask, uint8_t v)
{
	uint8_t b[4] = {CMD_BITMOD, reg, mask, v};

	(void)hal_xfer(c, b, sizeof(b));
}

static void reset(int c)
{
	uint8_t b = CMD_RESET;

	(void)hal_xfer(c, &b, 1);
	k_msleep(10);
}

static bool set_mode(int c, uint8_t mode, int timeout_ms)
{
	bitmod(c, R_CANCTRL, 0xE0, mode << 5);
	for (int i = 0; i <= timeout_ms; i++) {
		if (rd1(c, R_CANSTAT) >> 5 == mode) {
			return true;
		}
		k_msleep(1);
	}
	return false;
}

static void configure(int c, uint8_t cnf1, uint8_t inte)
{
	const uint8_t cfg[] = {CNF3_VAL, CNF2_VAL, cnf1, inte, 0, 0};

	reset(c);
	wr(c, R_CNF3, cfg, sizeof(cfg));
	wr1(c, R_RXB(0), 0x64); /* accept everything, spill into buffer 1 */
	wr1(c, R_RXB(1), 0x60);
}

static void load(int c, int txb, uint16_t id, const uint8_t *data, uint8_t dlc)
{
	uint8_t f[13] = {id >> 3, (id & 7) << 5, 0, 0, dlc};

	memcpy(f + 5, data, dlc);
	wr(c, R_TXB(txb) + 1, f, 5 + dlc);
}

static void request(int c, int txb)
{
	uint8_t rts = CMD_RTS | BIT(txb);

	(void)hal_xfer(c, &rts, 1);
}

static void send(int c, int txb, uint16_t id, const uint8_t *data, uint8_t dlc)
{
	load(c, txb, id, data, dlc);
	request(c, txb);
}

/* ---- Tests ---- */

static void set_result(int c, int t, enum result r)
{
	result[c][t] = r;
	printk("  %c %-8s %s  %s\n", 'A' + c, test_name[t], result_name[r], detail[c][t]);
}

static int pattern_errors(int c, int rounds)
{
	int errors = 0;
	uint32_t x = 0x12345678u + (uint32_t)c;

	for (int n = 0; n < rounds; n++) {
		uint8_t w[8], r[8];

		for (int i = 0; i < 8; i++) {
			x = x * 1664525u + 1013904223u;
			w[i] = n == 0 ? 0x00 : n == 1 ? 0xFF : n == 2 ? 0x55 : n == 3 ? 0xAA : x >> 24;
		}
		wr(c, R_TXB(0) + 6, w, 8);
		rd(c, R_TXB(0) + 6, r, 8);
		errors += memcmp(w, r, 8) != 0;
	}
	return errors;
}

static void test_spi(int c)
{
	char *d = detail[c][T_SPI];
	uint8_t stat, ctrl, v[2];

	reset(c);
	stat = rd1(c, R_CANSTAT);
	ctrl = rd1(c, R_CANCTRL);
	if (stat != 0x80 || ctrl != 0x87) {
		snprintf(d, sizeof(detail[0][0]), "after reset read %02x %02x, expected 80 87", stat,
			 ctrl);
		set_result(c, T_SPI, FAIL);
		return;
	}

	/* Different values in the two chips: a shared or swapped chip select shows. */
	wr1(c, R_TXB(0) + 6, 0xC3);
	wr1(1 - c, R_TXB(0) + 6, 0x3C);
	v[0] = rd1(c, R_TXB(0) + 6);
	if (v[0] == 0x3C) {
		snprintf(d, sizeof(detail[0][0]), "writes to the other chip land in this one");
		set_result(c, T_SPI, FAIL);
		return;
	}

	int fast = pattern_errors(c, 2000);

	if (fast == 0) {
		snprintf(d, sizeof(detail[0][0]), "2000 blocks, 0 errors at 5.25 MHz");
		set_result(c, T_SPI, PASS);
		return;
	}
	hal_slow_spi(true);
	int slow = pattern_errors(c, 500);

	hal_slow_spi(false);
	snprintf(d, sizeof(detail[0][0]), "errors: %d of 2000 at 5.25 MHz, %d of 500 at 0.66 MHz", fast,
		 slow);
	set_result(c, T_SPI, FAIL);
}

/* Bits on the wire for a standard data frame, stuff bits included, SOF to EOF. */
static int frame_bits(uint16_t id, const uint8_t *data, int dlc)
{
	uint8_t bit[128];
	int n = 0, stuff = 0, run = 0, last = -1;
	uint16_t crc = 0;

	bit[n++] = 0; /* SOF */
	for (int i = 10; i >= 0; i--) {
		bit[n++] = (id >> i) & 1;
	}
	bit[n++] = 0; /* RTR, IDE, r0 */
	bit[n++] = 0;
	bit[n++] = 0;
	for (int i = 3; i >= 0; i--) {
		bit[n++] = (dlc >> i) & 1;
	}
	for (int i = 0; i < dlc * 8; i++) {
		bit[n++] = (data[i / 8] >> (7 - i % 8)) & 1;
	}
	for (int i = 0; i < n; i++) {
		bool inv = bit[i] ^ ((crc >> 14) & 1);

		crc = (crc << 1) & 0x7FFF;
		crc ^= inv ? 0x4599 : 0;
	}
	for (int i = 14; i >= 0; i--) {
		bit[n++] = (crc >> i) & 1;
	}
	for (int i = 0; i < n; i++) {
		run = bit[i] == last ? run + 1 : 1;
		last = bit[i];
		if (run == 5) { /* the stuff bit starts the next run */
			stuff++;
			last = !last;
			run = 1;
		}
	}
	return n + stuff + 10; /* CRC delimiter, ACK, ACK delimiter, EOF */
}

/* Cycles from request to sent in loopback, or 0 if it never finished. */
static uint32_t time_frame(int c, const uint8_t *data, int dlc)
{
	bitmod(c, R_CANINTF, 0xFF, 0);
	load(c, 0, 0x555, data, dlc); /* not timed: it takes longer for a longer frame */

	uint32_t t0 = k_cycle_get_32();

	request(c, 0);
	while (!(rd1(c, R_CANINTF) & IF_TX0)) {
		if (k_cycle_get_32() - t0 > sys_clock_hw_cycles_per_sec() / 10) {
			return 0;
		}
	}
	return k_cycle_get_32() - t0;
}

static void test_crystal(int c)
{
	static const uint8_t data[8] = {0x55, 0xAA, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC};
	char *d = detail[c][T_CRYSTAL];
	uint64_t sum_long = 0, sum_short = 0;
	uint8_t back[8] = {0};

	configure(c, CNF1_62K5, 0);
	if (!set_mode(c, MODE_LOOPBACK, 50)) {
		snprintf(d, sizeof(detail[0][0]), "chip won't leave config mode: no clock?");
		set_result(c, T_CRYSTAL, FAIL);
		return;
	}
	for (int n = 0; n < 16; n++) {
		uint32_t s = time_frame(c, data, 0);

		k_msleep(1);
		uint32_t l = time_frame(c, data, 8);

		k_msleep(1);
		if (s == 0 || l <= s) {
			snprintf(d, sizeof(detail[0][0]), "loopback frame never finished: no clock?");
			set_result(c, T_CRYSTAL, FAIL);
			return;
		}
		sum_short += s;
		sum_long += l;
	}
	rd(c, R_RXB(0) + 6, back, 8);

	/* The difference cancels the request and polling time common to both frames. */
	uint32_t us = (uint32_t)k_cyc_to_us_near64((sum_long - sum_short) / 16);
	uint32_t want = SLOW_BIT_US * (frame_bits(0x555, data, 8) - frame_bits(0x555, data, 0));
	uint32_t khz = us ? CRYSTAL_KHZ * want / us : 0;
	bool same = memcmp(back, data, 8) == 0;

	clock_runs[c] = true;

	snprintf(d, sizeof(detail[0][0]), "about %u.%02u MHz, loopback data %s", khz / 1000,
		 khz % 1000 / 10, same ? "correct" : "WRONG");
	set_result(c, T_CRYSTAL, khz > 15000 && khz < 17000 && same ? PASS : FAIL);
}

static void test_int(int c)
{
	static const uint8_t data[1] = {0};
	char *d = detail[c][T_INT];
	uint32_t before, other;
	int low = 0, high = 0;

	configure(c, CNF1_500K, IF_TX0);
	if (!set_mode(c, MODE_LOOPBACK, 50)) {
		return;
	}
	before = hal_int_edges(c);
	other = hal_int_edges(1 - c);
	for (int n = 0; n < 10; n++) {
		bitmod(c, R_CANINTF, 0xFF, 0);
		k_msleep(1);
		high += !hal_int_low(c);
		send(c, 0, 0x555, data, 1);
		k_msleep(2);
		low += hal_int_low(c);
	}
	uint32_t seen = hal_int_edges(c) - before, wrong = hal_int_edges(1 - c) - other;

	bitmod(c, R_CANINTF, 0xFF, 0);
	snprintf(d, sizeof(detail[0][0]), "released %d/10, asserted %d/10, interrupts %u/10%s", high,
		 low, seen, wrong ? ", on the OTHER chip's pin" : "");
	set_result(c, T_INT, high == 10 && low == 10 && seen == 10 && !wrong ? PASS : FAIL);
}

static void test_line(int c)
{
	char *d = detail[c][T_LINE];
	int good = 0, garbled = 0;

	configure(c, CNF1_500K, 0);
	if (!set_mode(c, MODE_LISTEN, 50)) {
		snprintf(d, sizeof(detail[0][0]), "never idle: receive line stuck low or constant noise");
		set_result(c, T_LINE, FAIL);
		return;
	}
	for (int n = 0; n < 500; n++) {
		uint8_t f = rd1(c, R_CANINTF);

		good += (f & IF_RX0) != 0;
		good += (f & IF_RX1) != 0;
		garbled += (f & IF_MERR) != 0;
		bitmod(c, R_CANINTF, f, 0);
		k_msleep(1);
	}
	snprintf(d, sizeof(detail[0][0]), "goes idle; heard %d good frames, %d errors%s", good, garbled,
		 good || garbled ? "" : " (silent)");
	set_result(c, T_LINE, garbled > good ? FAIL : PASS);
}

/* ---- Talking to the Pi ---- */

static void link_start(int c)
{
	configure(c, CNF1_500K, IF_RX0 | IF_RX1 | IF_TX0);
	link[c].running = set_mode(c, MODE_NORMAL, 50);
}

static void link_receive(int c, int rxb)
{
	uint8_t f[13];

	rd(c, R_RXB(rxb) + 1, f, sizeof(f));
	bitmod(c, R_CANINTF, BIT(rxb), 0);

	uint16_t id = (f[0] << 3) | (f[1] >> 5);
	uint8_t dlc = MIN(f[4] & 0x0F, 8);

	if (++link[c].rx <= 20 || id == ID_PING) {
		printk("  %c received %03x [%u]", 'A' + c, id, dlc);
		for (int i = 0; i < dlc; i++) {
			printk(" %02x", f[5 + i]);
		}
		printk("\n");
	}
	if (id == ID_PING && !(f[1] & BIT(3)) && !(rd1(c, R_TXB(1)) & TX_REQ)) {
		send(c, 1, beacon_id[c] + 1, f + 5, dlc);
		link[c].replies++;
	}
}

static void link_poll(int c)
{
	uint8_t f = rd1(c, R_CANINTF);

	if (f & IF_RX0) {
		link_receive(c, 0);
	}
	if (f & IF_RX1) {
		link_receive(c, 1);
	}
	if (f & IF_TX0) {
		bitmod(c, R_CANINTF, IF_TX0, 0);
		link[c].ok++;
	}
	if (f & ~(IF_RX0 | IF_RX1 | IF_TX0)) {
		bitmod(c, R_CANINTF, f & ~(IF_RX0 | IF_RX1 | IF_TX0), 0);
	}
}

static void link_beacon(int c)
{
	uint8_t data[8] = {'R', 'E', 'A', 'R', 'A' + c, 0, 0, link[c].count++};
	uint8_t ctrl = rd1(c, R_TXB(0));

	if (ctrl & TX_REQ) { /* the last one was never acknowledged: drop it */
		link[c].unacked++;
		link[c].last_tx_flags = ctrl;
		bitmod(c, R_TXB(0), TX_REQ, 0);
		k_msleep(1);
		link_poll(c); /* it may just have gone out */
	}
	if (!(rd1(c, R_TXB(0)) & TX_REQ)) {
		send(c, 0, beacon_id[c], data, sizeof(data));
	}
}

static void link_report(int c)
{
	uint8_t e[2], eflg = rd1(c, R_EFLG);
	struct link *l = &link[c];

	rd(c, R_TEC, e, 2);
	if (!l->running) {
		printk("  %c NOT RUNNING: %s\n", 'A' + c,
		       result[c][T_SPI] != PASS ? "SPI failed" :
		       !clock_runs[c] ? "no clock" : "line never idle");
	} else {
		printk("  %c sent %u ok, %u unacknowledged%s%s | received %u, replied %u | tec %u rec %u%s\n",
		       'A' + c, l->ok, l->unacked,
		       l->unacked && (l->last_tx_flags & TX_ERR) ? " (tx error)" : "",
		       l->unacked && (l->last_tx_flags & TX_MLOA) ? " (line held low)" : "", l->rx,
		       l->replies, e[0], e[1], eflg & BIT(5) ? " BUS-OFF" : "");
	}
	hal_led(c, !(l->running && l->ok));
	l->ok = l->unacked = l->rx = l->replies = 0;
	if (eflg & 0xC0) {
		bitmod(c, R_EFLG, 0xC0, 0);
	}
}

static void print_results(void)
{
	printk("\nRESULTS (wiring checks, done at boot)\n");
	for (int c = 0; c < 2; c++) {
		for (int t = 0; t < NUM_TESTS; t++) {
			printk("  %c %-8s %s  %s\n", 'A' + c, test_name[t], result_name[result[c][t]],
			       detail[c][t]);
		}
	}
	printk("\n");
}

int main(void)
{
	printk("\n*** REAR CAN TEST (not the car firmware) ***\n");
	if (hal_init() != 0) {
		printk("pin or SPI setup failed\n");
		return 0;
	}
	reset(0);
	reset(1);
	for (int c = 0; c < 2; c++) {
		test_spi(c);
		if (result[c][T_SPI] == PASS) {
			test_crystal(c);
		}
		if (clock_runs[c]) {
			test_int(c);
			test_line(c);
		}
	}
	print_results();
	printk("Sending 5A1 on bus A and 5B1 on bus B. Send 123 from the Pi to get a reply.\n");
	for (int c = 0; c < 2; c++) {
		link_start(c);
	}

	for (uint32_t ms = 1;; ms++) {
		k_msleep(1);
		for (int c = 0; c < 2; c++) {
			if (link[c].running) {
				link_poll(c);
				if (ms % 100 == 0) {
					link_beacon(c);
				}
			}
		}
		if (ms % 1000 == 0) {
			printk("[%us]\n", k_uptime_seconds());
			for (int c = 0; c < 2; c++) {
				link_report(c);
				if (!link[c].running) {
					link_start(c);
				}
			}
		}
		if (ms % 15000 == 0) {
			print_results();
		}
	}
	return 0;
}
