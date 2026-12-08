/*
 * Lab 3 zone controller: shared dual-CAN layer, heartbeats, HB_MON with
 * degraded LEDs and zone failure, the N2 relay, test points, and the Lab 2
 * actuators and sensors for this zone (app.h: steer.c on N2, drive.c on N3).
 *
 * Threads (priority, lower = higher; all values in lab3_config.h):
 *   MCP2515 driver x2 (2)  SPI frame reads, toggles CAN_RX_A/B via canbus rx_cb
 *   relay      (3, N2)     bridges selected first copies to the other bus, RELAY_TX
 *   dispatch   (4)         dedup by (ID, seq), heartbeat ages, CTRL check,
 *                          HB/FAULT -> zone state, BLINK -> blink
 *   steer      (5, N2)     CTRL -> servo angle
 *   drive      (5, N3)     CTRL -> brake / coast / PID target
 *   blink      (5)         this zone's two blinker lamps
 *   test_btn   (5)         USER button B1 -> local fault / recover
 *   pid        (6, N3)     encoders -> motor duty every 10 ms
 *   pps        (6)         Lab 5: PPS edge on each global second, SYNC snapshot
 *   hb_tx      (7)         HB every 20 ms on both buses
 *   hb_mon     (8)         every 5 ms: DEG_A/B, zone lost, zone state, ERR, watchdog
 *   force      (9, N2)     FORCE every 50 ms
 *   current    (10)        current sensors every 20 ms
 *   report     (12)        console summary once a second
 *
 * Console: USART2 / ST-LINK virtual COM port, 115200 baud.
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "app.h"
#include "blink.h"
#include "button.h"
#include "canbus.h"
#include "gtime.h"
#include "ctrl.h"
#include "hb.h"
#include "lab3_config.h"
#include "node_config.h"
#include "raft_node.h"
#include "raft_config.h"
#include "relay.h"
#include "report.h"
#include "tp.h"
#include "watchdog.h"
#include "wcet.h"
#include "zone.h"

/* Dispatch thread: route the first copy of each frame. */
static void on_frame(const struct can_frame *frame, int bus)
{
	if (catalog_is_raft(frame->id)) {
		if ((frame->id & ~3u) == ID_REF(0)) {
			gtime_on_ref(frame, canbus_rx_cycles()); /* before any queueing */
		}
		raft_node_receive(frame);
		return;
	}
	if (frame->id == ID_CTRL) {
		ctrl_on_frame(frame);
	} else if (frame->id == ID_BLINK) {
		blink_on_frame(frame);
	} else if (catalog_is_hb(frame->id) || (frame->id >= ID_FAULT(0) && frame->id < ID_FAULT(NUM_NODES))) {
		zone_on_frame(frame);
	}
	app_on_frame(frame, bus);
}

int main(void)
{
	printk("Lab 3 zone %s (%s wiring): heartbeat 0x%03x every %d ms, relay %s\n", NODE_NAME,
	       DT_PROP(DT_PATH(zephyr_user), wiring), ID_HB(NODE_SELF), HB_PERIOD_MS,
	       RELAY_ENABLED ? "on" : "off");

	tp_init();
	wcet_init();
	if (TP_WALK_MS > 0) {
		tp_selftest(TP_WALK_MS);
	}
	/* Power up in the error state with both buses degraded until heartbeats arrive. */
	tp_set(TP_ERR, 1);
	tp_set(TP_DEG_A, 1);
	tp_set(TP_DEG_B, 1);

	gtime_init(); /* before CAN: the first REF may arrive at once */
	canbus_set_handler(on_frame);
	if (canbus_init() < 0) {
		printk("no CAN controller came up\n");
	}
	raft_node_init();
	relay_init();
	hb_init();
	report_init();

	/* Actuators safe, sensors calibrated (~0.75 s), then the zone's tasks. */
	int ret = app_init();

	if (ret < 0) {
		printk("app_init failed (%d): actuators stay in their safe state\n", ret);
	}
	blink_init();
	if (button_init() < 0) {
		printk("test button init failed\n");
	}
	/* Last, and only if the actuator task is running: it has to check in. */
	if (ret == 0) {
		watchdog_init();
	} else {
		printk("watchdog not started (no actuator task to supervise)\n");
	}
	return 0;
}
