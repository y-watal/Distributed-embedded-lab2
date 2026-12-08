#!/usr/bin/env python3
"""Test points, LEDs and the self-test button on the Pi (N1), BCM GPIO numbering.

Default: the car PCB. Set PI_BOARD=breadboard for the old Lab 3/5 breadboard
wiring, but never on the PCB: that map drives GPIO17, which the PCB's self-test
button shorts to GND. Same pins as testpoints.h; full map: docs/lab3_pin_map.md.

Uses lgpio, which ships with Raspberry Pi OS (sudo apt install python3-lgpio if
it's missing). Without it, every call is a no-op so the CAN code still runs.

Run this file directly to walk every point high in turn:  ./testpoints.py
"""
import os
import time

# name: (BCM GPIO, header pin, PCB test point or None)
PCB_POINTS = {
    "UDP_RX":   (5,  29, "TP301"),  # reception of a UDP update
    "CMD_TX":   (6,  31, "TP302"),  # transmission of the command (the CAN write)
    "CAN_TX_A": (12, 32, "TP311"),  # call that queues a frame on bus A
    "CAN_TX_B": (13, 33, "TP303"),  # call that queues a frame on bus B
    "CAN_RX_A": (19, 35, "TP304"),  # frame from another node read from bus A
    "CAN_RX_B": (16, 36, "TP312"),  # frame from another node read from bus B
    "DEG_A":    (27, 13, "TP308"),  # LED: bus A degraded at this node
    "DEG_B":    (22, 15, "TP309"),  # LED: bus B degraded at this node
    "ERR":      (23, 16, "TP310"),  # LED: the cockpit zone is in the error state
    # Lab 5: not routed on the PCB, only on the J301 header pins
    "PPS":      (26, 37, None),  # rising edge at each whole second of global time
    "SYNC":     (21, 40, None),  # leader, or follower synced to the leader's REF
    "LEADER":   (20, 38, None),  # N1 is the Raft leader
    "REF_RX":   (18, 12, None),  # toggles on each REF used for time sync
}
PCB_BUTTON = 17  # header pin 11, TP307: an input. S301 shorts it to GND.

# name: (BCM GPIO, header pin, breadboard row or None); rows 1-2 are GND
BREADBOARD_POINTS = {
    "UDP_RX":   (5,  29, "row 3"),   # reception of a UDP update
    "CMD_TX":   (6,  31, "row 4"),   # transmission of the command (the CAN write)
    "CAN_TX_A": (13, 33, "row 5"),   # call that queues a frame on can0
    "CAN_TX_B": (19, 35, "row 6"),   # call that queues a frame on can1
    "DEG_A":    (26, 37, "row 7"),   # LED: bus A degraded at this node
    "DEG_B":    (16, 36, "row 8"),   # LED: bus B degraded at this node
    "ERR":      (20, 38, "row 9"),   # high while the cockpit zone is in the error state (added row)
    # Lab 5: no breadboard row, wired straight from the header pin
    "PPS":      (12, 32, None),  # rising edge at each whole second of global time
    "SYNC":     (21, 40, None),  # LED: leader, or follower synced to the leader's REF
    "LEADER":   (17, 11, None),  # LED: N1 is the Raft leader
    "REF_RX":   (27, 13, None),  # toggles on each REF used for time sync
}

BOARD = os.environ.get("PI_BOARD", "pcb")
if BOARD not in ("pcb", "breadboard"):
    raise SystemExit(f"PI_BOARD={BOARD}: use pcb or breadboard")
TEST_POINTS = PCB_POINTS if BOARD == "pcb" else BREADBOARD_POINTS
BUTTON = PCB_BUTTON if BOARD == "pcb" else None


class TestPoints:
    def __init__(self, chip=0):
        self._lg = None
        self._h = None
        self._level = {name: 0 for name in TEST_POINTS}
        try:
            import lgpio
        except ImportError:
            print("testpoints: lgpio not installed, test points disabled")
            return
        try:
            self._h = lgpio.gpiochip_open(chip)
            if BUTTON is not None:  # the PCB has no pull-up of its own
                lgpio.gpio_claim_input(self._h, BUTTON, lgpio.SET_PULL_UP)
            for gpio, _, _ in TEST_POINTS.values():
                lgpio.gpio_claim_output(self._h, gpio, 0)
            self._lg = lgpio
        except Exception as e:  # lgpio raises its own error type
            print(f"testpoints: GPIO unavailable ({e}), test points disabled")
            if self._h is not None:
                lgpio.gpiochip_close(self._h)
            self._h = None

    def set(self, name, level):
        if name not in TEST_POINTS:  # not on this board
            return
        level = 1 if level else 0
        self._level[name] = level
        if self._lg:
            self._lg.gpio_write(self._h, TEST_POINTS[name][0], level)

    def toggle(self, name):
        self.set(name, not self._level.get(name))

    def button_down(self):
        """True while the self-test button is held (always False without one)."""
        return bool(self._lg and BUTTON is not None
                    and self._lg.gpio_read(self._h, BUTTON) == 0)

    def close(self):
        if self._lg:
            for name in TEST_POINTS:
                self.set(name, 0)
            self._lg.gpiochip_close(self._h)
            self._lg = None


def walk(ms_per_point=300):
    tp = TestPoints()
    print(f"Pi pins: {BOARD}")
    try:
        for name, (gpio, pin, where) in TEST_POINTS.items():
            print(f"{where or '':5s}  {name:9s} GPIO{gpio:<2d} (header pin {pin})")
            tp.set(name, 1)
            time.sleep(ms_per_point / 1000)
            tp.set(name, 0)
        if BUTTON is not None and tp._lg:
            print(f"self-test button: {'held' if tp.button_down() else 'released'}")
    finally:
        tp.close()


if __name__ == "__main__":
    walk()
