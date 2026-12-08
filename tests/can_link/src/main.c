/*
 * CAN link test for the front (N2) and rear (N3) STM32s: flash both, then watch them
 * talk to each other, and to the Pi if it's there. Plan and results: README.md.
 *
 * At boot, each MCP2515 on its own:
 *   SPI      registers written and read back, and each chip select reaches its own chip
 *   CRYSTAL  a frame timed in the chip's internal loopback, which ignores the bus
 *   INT      the chip's interrupt line reaches the STM32
 *   LINE     the receive line goes idle (listen-only: nothing is sent)
 * Then a beacon on each bus ten times a second, which says whether this node hears the
 * other one. Ping 123 is answered. The self-test button switches sending off and on.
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

#ifdef NODE_FRONT
#define ME       "FRONT"
#define PEER     "rear"
#define MY_TAG   "FRNT"
#define MY_ID    5 /* 5A5 / 5B5, replies 5A6 / 5B6 */
#define PEER_ID  1
#else
#define ME       "REAR"
#define PEER     "front"
#define MY_TAG   "REAR"
#define MY_ID    1 /* 5A1 / 5B1, replies 5A2 / 5B2 */
#define PEER_ID  5
#endif
#define BASE_ID(c)     ((c) ? 0x5B0 : 0x5A0)
#define PEER_TIMEOUT_MS 500

struct link {
	bool running;
	uint8_t seq;
	/* since the last report */
	uint32_t ok, unacked, busoff, from_peer, lost, others, replies, rx_errors;
	uint8_t last_tx_flags;
	bool was_busoff;
	/* the other STM32 */
	bool peer_seen, peer_hears_me;
	uint8_t peer_seq;
	uint32_t peer_ms;
};
static struct link link[2];
static bool quiet; /* listen-only on both buses */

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

/* ---- Talking to the other nodes ---- */

static bool peer_alive(int c)
{
	return link[c].peer_seen && k_uptime_get_32() - link[c].peer_ms < PEER_TIMEOUT_MS;
}

static void link_start(int c)
{
	configure(c, CNF1_500K, IF_RX0 | IF_RX1 | IF_TX0);
	/* A dead SPI reads all zeros, which looks like normal mode. */
	link[c].running = result[c][T_SPI] == PASS &&
			  set_mode(c, quiet ? MODE_LISTEN : MODE_NORMAL, 50);
}

static void on_peer(int c, const uint8_t *data)
{
	struct link *l = &link[c];

	if (peer_alive(c)) {
		l->lost += (uint8_t)(data[7] - l->peer_seq - 1);
	}
	l->peer_seen = true;
	l->peer_seq = data[7];
	l->peer_hears_me = data[5] != 0;
	l->peer_ms = k_uptime_get_32();
	l->from_peer++;
}

static void link_receive(int c, int rxb)
{
	uint8_t f[13];

	rd(c, R_RXB(rxb) + 1, f, sizeof(f));
	bitmod(c, R_CANINTF, BIT(rxb), 0);

	uint16_t id = (f[0] << 3) | (f[1] >> 5);
	uint8_t dlc = MIN(f[4] & 0x0F, 8);
	bool extended = f[1] & BIT(3);

	if (!extended && id == BASE_ID(c) + PEER_ID && dlc == 8) {
		on_peer(c, f + 5);
		return;
	}
	link[c].others++;
	if (extended || id != ID_PING) {
		return;
	}
	printk("  %c ping 123 received, %u bytes\n", 'A' + c, dlc);
	if (!quiet && !(rd1(c, R_TXB(1)) & TX_REQ)) {
		send(c, 1, BASE_ID(c) + MY_ID + 1, f + 5, dlc);
		link[c].replies++;
	}
}

static void link_poll(int c)
{
	uint8_t f, off;

	if (!link[c].running) {
		return;
	}
	f = rd1(c, R_CANINTF);
	if (f & IF_RX0) {
		link_receive(c, 0);
	}
	if (f & IF_RX1) {
		link_receive(c, 1);
	}
	if (f & IF_TX0) {
		link[c].ok++;
	}
	link[c].rx_errors += (f & IF_MERR) != 0;
	f &= ~(IF_RX0 | IF_RX1);
	if (f) {
		bitmod(c, R_CANINTF, f, 0);
	}
	off = rd1(c, R_EFLG) & BIT(5);
	link[c].busoff += off && !link[c].was_busoff;
	link[c].was_busoff = off;
}

static void link_beacon(int c)
{
	struct link *l = &link[c];
	uint8_t data[8] = {MY_TAG[0], MY_TAG[1], MY_TAG[2], MY_TAG[3], 'A' + c, peer_alive(c)};
	uint8_t ctrl;

	if (!l->running || quiet) {
		return;
	}
	ctrl = rd1(c, R_TXB(0));
	if (ctrl & TX_REQ) { /* the last one never went out: drop it */
		bitmod(c, R_TXB(0), TX_REQ, 0);
		k_msleep(1);
		l->unacked++;
		l->last_tx_flags = ctrl;
	}
	if (!(rd1(c, R_TXB(0)) & TX_REQ)) {
		data[7] = l->seq++;
		send(c, 0, BASE_ID(c) + MY_ID, data, sizeof(data));
	}
}

static const char *verdict(int c)
{
	const struct link *l = &link[c];

	if (!l->running) {
		return result[c][T_SPI] != PASS ? "NOT RUNNING: SPI failed" :
		       !clock_runs[c]		? "NOT RUNNING: no clock" :
						  "NOT RUNNING: line never idle";
	}
	if (quiet) {
		return peer_alive(c) ? "QUIET, hears the " PEER " node" : "QUIET, hears nothing";
	}
	if (l->busoff) {
		return "BAD: can't send (bus-off)";
	}
	if (!peer_alive(c)) {
		return l->ok ? "NO " PEER " node, but someone acknowledges" : "ALONE: nobody answers";
	}
	if (!l->peer_hears_me) {
		return "ONE WAY: the " PEER " node doesn't hear me";
	}
	return l->lost ? "WEAK: both ways, but losing messages" : "GOOD: both ways";
}

static void link_report(int c)
{
	uint8_t e[2];
	struct link l = link[c];
	const char *v = verdict(c);

	link[c].ok = link[c].unacked = link[c].busoff = link[c].from_peer = link[c].lost = 0;
	link[c].others = link[c].replies = link[c].rx_errors = 0;
	hal_led(c, !(l.running && !quiet && !l.busoff && peer_alive(c) && l.peer_hears_me));

	printk("  %c %s\n", 'A' + c, v);
	if (!l.running) {
		return;
	}
	link_poll(0); /* printing is slow: don't let the receive buffers fill */
	link_poll(1);
	rd(c, R_TEC, e, 2);
	printk("      sent %u ok, %u not%s%s, bus-off %u | " PEER " %u, lost %u | other %u, errors %u | "
	       "tec %u rec %u\n",
	       l.ok, l.unacked, l.unacked && (l.last_tx_flags & TX_ERR) ? " (tx error)" : "",
	       l.unacked && (l.last_tx_flags & TX_MLOA) ? " (line held low)" : "", l.busoff,
	       l.from_peer, l.lost, l.others, l.rx_errors, e[0], e[1]);
	link_poll(0);
	link_poll(1);
	if (rd1(c, R_EFLG) & 0xC0) {
		bitmod(c, R_EFLG, 0xC0, 0);
	}
}

/* Self-test button: stop sending on both buses, or start again. */
static void check_button(void)
{
	static int held;

	held = hal_button() ? held + 1 : 0;
	if (held != 30) { /* once per press, after 30 ms */
		return;
	}
	quiet = !quiet;
	hal_quiet_led(quiet);
	printk("\n*** " ME " is now %s ***\n\n", quiet ? "QUIET (listen-only)" : "SENDING");
	link_start(0);
	link_start(1);
}

static void print_results(void)
{
	printk("\nRESULTS, " ME " node (wiring checks, done at boot)\n");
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
	printk("\n*** CAN LINK TEST, " ME " node (not the car firmware) ***\n");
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
	printk("Sending %03x on bus A and %03x on bus B\n", BASE_ID(0) + MY_ID, BASE_ID(1) + MY_ID);
	for (int c = 0; c < 2; c++) {
		link_start(c);
	}

	int64_t next_beacon = k_uptime_get(), next_report = next_beacon + 1000;
	int64_t next_results = next_beacon + 15000;

	for (;;) {
		k_msleep(1);
		check_button();
		link_poll(0);
		link_poll(1);

		int64_t now = k_uptime_get();

		if (now >= next_beacon) {
			next_beacon += 100;
			link_beacon(0);
			link_beacon(1);
		}
		if (now >= next_report) {
			next_report += 1000;
			printk("[" ME " %us]\n", k_uptime_seconds());
			for (int c = 0; c < 2; c++) {
				link_report(c);
				if (!link[c].running) {
					link_start(c);
				}
			}
		}
		if (now >= next_results) {
			next_results += 15000;
			print_results();
		}
	}
	return 0;
}
