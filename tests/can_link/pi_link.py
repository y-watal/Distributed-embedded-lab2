#!/usr/bin/env python3
"""The Pi's side of the CAN link test (README.md).

Sends the same kind of heartbeat as the STM32 test firmware, 10 a second on each bus:
5A9 on bus A and 5B9 on bus B. Once a second it also pings both STM32s (123) and checks
their replies. Then it prints one verdict per STM32 and bus:

    [PI 12s]
      A can0  sent 10 ok
          rear   GOOD: both ways
          front  GOOD: both ways

Stop cockpit and run ../../node1_pi/can_up.sh first. No extra packages needed.

    ./pi_link.py            both buses
    ./pi_link.py --bus B    bus B only
"""
import argparse
import errno
import glob
import os
import select
import socket
import struct
import subprocess
import time

FRAME = struct.Struct("=IB3x8s")     # struct can_frame
TAG = b"PIN1"
MY_ID = 9                            # 5A9 / 5B9
PING_ID = 0x123
NODES = {"rear": 1, "front": 5}      # heartbeat 5A1 / 5A5; a ping reply is one higher
HEARS = {"rear": 1, "front": 2}      # sixth byte: which STM32s the Pi hears, added up
BEACON_S, PING_S = 0.1, 1.0
HEARD_TIMEOUT_S, REPLY_TIMEOUT_S, ACK_TIMEOUT_S = 0.5, 2.5, 0.3

ERR_FLAG, EFF_FLAG, RTR_FLAG, ID_MASK = 0x20000000, 0x80000000, 0x40000000, 0x7FF
ERR_CRTL, ERR_BUSOFF = 0x004, 0x040
MSG_CONFIRM = 0x800                  # set on a frame this socket sent itself


def find_interfaces():
    """Bus A is the CAN chip on SPI0 CE0, bus B the one on CE1; canX names can swap."""
    found = {}
    for path in glob.glob("/sys/class/net/can*/device"):
        dev = os.path.basename(os.path.realpath(path))
        bus = {"spi0.0": "A", "spi0.1": "B"}.get(dev)
        if bus:
            found[bus] = path.split("/")[4]
    return found


def open_can(ifname):
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    # Our own frames come back once another node has acknowledged them.
    s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 1)
    s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, ERR_CRTL | ERR_BUSOFF)
    s.bind((ifname,))
    s.setblocking(False)
    return s


def receive(sock):
    """(id, data, sent by us)"""
    raw, _, flags, _ = sock.recvmsg(FRAME.size)
    can_id, dlc, data = FRAME.unpack(raw)
    return can_id, data[:dlc], bool(flags & MSG_CONFIRM)


class Node:
    def __init__(self):
        self.heard_at = self.reply_at = None
        self.seq = None
        self.lost = 0

    def alive(self, now):
        return self.heard_at is not None and now - self.heard_at < HEARD_TIMEOUT_S

    def verdict(self, now):
        replies = self.reply_at is not None and now - self.reply_at < REPLY_TIMEOUT_S
        if self.alive(now) and replies:
            return f"WEAK: both ways, but lost {self.lost}" if self.lost else "GOOD: both ways"
        if self.alive(now):
            return "ONE WAY: the Pi hears it, but it doesn't answer pings"
        if replies:
            return "answers pings, but sends no heartbeat"
        return "NOT HEARD"


class Bus:
    def __init__(self, name, ifname):
        self.name, self.ifname = name, ifname
        self.base = 0x5A0 if name == "A" else 0x5B0
        self.sock = open_can(ifname)
        self.nodes = {n: Node() for n in NODES}
        self.seq = self.ping_count = 0
        self.ping_data = None
        self.waiting = None          # (id, time) of our frame nobody has acknowledged yet
        self.ok = self.busoff = 0
        self.state = ""

    def send(self, can_id, data, now):
        """One frame at a time: an unacknowledged one is retried by the CAN chip for ever,
        and queueing more behind it only ends in 'No buffer space available'."""
        if self.waiting:
            return False
        try:
            self.sock.send(FRAME.pack(can_id, len(data), data))
        except OSError as e:
            if e.errno in (errno.ENOBUFS, errno.EAGAIN):
                return False
            raise
        self.waiting = (can_id, now)
        return True

    def beacon(self, now):
        hears = sum(HEARS[n] for n, node in self.nodes.items() if node.alive(now))
        data = TAG + self.name.encode() + bytes([hears, 0, self.seq])
        if self.send(self.base + MY_ID, data, now):
            self.seq = (self.seq + 1) & 0xFF

    def ping(self, now):
        data = b"PING" + struct.pack(">I", self.ping_count)
        if self.send(PING_ID, data, now):
            self.ping_data = data
            self.ping_count += 1

    def on_frame(self, now):
        can_id, data, own = receive(self.sock)
        if can_id & ERR_FLAG:
            if can_id & ERR_BUSOFF:
                self.busoff += 1
                self.waiting = None  # the driver drops the frame
                self.state = "bus-off"
            elif len(data) > 1:
                passive = data[1] & 0x30
                self.state = "error-passive" if passive else ""
            return
        if own:
            if self.waiting and can_id == self.waiting[0]:
                self.waiting = None
                self.state = ""
                self.ok += can_id != PING_ID
            return
        if can_id & (EFF_FLAG | RTR_FLAG):
            return
        for name, node in self.nodes.items():
            if can_id == self.base + NODES[name] and len(data) == 8:
                if node.alive(now):
                    node.lost += (data[7] - node.seq - 1) & 0xFF
                node.heard_at, node.seq = now, data[7]
            elif can_id == self.base + NODES[name] + 1 and data == self.ping_data:
                node.reply_at = now

    def report(self, now):
        line = f"  {self.name} {self.ifname}  sent {self.ok} ok"
        if self.busoff:
            line += f" | BAD: the Pi can't send here ({self.busoff} bus-offs)"
        elif self.waiting and now - self.waiting[1] > ACK_TIMEOUT_S:
            line += " | NOBODY ACKNOWLEDGES, still retrying"
            line += f" ({self.state})" if self.state else ""
        print(line)
        for name, node in self.nodes.items():
            print(f"      {name:5}  {node.verdict(now)}")
            node.lost = 0
        self.ok = self.busoff = 0


def run(buses, seconds=None):
    start = time.monotonic()
    next_beacon, next_ping, next_report = start, start + BEACON_S / 2, start + 1
    by_sock = {b.sock: b for b in buses}
    while seconds is None or time.monotonic() - start < seconds:
        wake = min(next_beacon, next_ping, next_report)
        ready, _, _ = select.select(list(by_sock), [], [], max(0, wake - time.monotonic()))
        now = time.monotonic()
        for s in ready:
            by_sock[s].on_frame(now)
        if now >= next_beacon:
            next_beacon += BEACON_S
            for b in buses:
                b.beacon(now)
        if now >= next_ping:
            next_ping += PING_S
            for b in buses:
                b.ping(now)
        if now >= next_report:
            next_report += 1
            print(f"[PI {now - start:.0f}s]")
            for b in buses:
                b.report(now)
            print(flush=True)


def main():
    ap = argparse.ArgumentParser(description="CAN link test, Pi side")
    ap.add_argument("--bus", choices=["A", "B"], help="only this bus (default: both)")
    args = ap.parse_args()

    if subprocess.run(["pgrep", "-x", "cockpit"], stdout=subprocess.DEVNULL).returncode == 0:
        raise SystemExit("cockpit is running: stop it first")
    found = find_interfaces()
    wanted = [args.bus] if args.bus else ["A", "B"]
    missing = [b for b in wanted if b not in found]
    if missing:
        raise SystemExit(f"no CAN interface for bus {' and '.join(missing)}: run can_up.sh first")
    try:
        buses = [Bus(b, found[b]) for b in wanted]
        print("Sending " + ", ".join(f"{b.base + MY_ID:03X} on bus {b.name} ({b.ifname})"
                                     for b in buses) + ". Ctrl-C to stop.\n")
        run(buses)
    except KeyboardInterrupt:
        pass
    except OSError as e:
        raise SystemExit(f"CAN interface went down ({e.strerror}): run can_up.sh, then start again")


if __name__ == "__main__":
    main()
