# Changelog

Lab 5 (Raft consensus and time synchronization) changes on the `lab5` branch,
newest first. Each entry names its commit, what changed, why, and what the
bus showed afterwards. Wire formats and rules are in
[docs/lab5_protocol.md](docs/lab5_protocol.md); the plan is in
[roadmap.md](roadmap.md).

## 2026-12-07 (not yet run on hardware)

### Full throttle is full duty (N3)
- **Before:** full throttle asked the speed loop for 650 mm/s (Lab 2's speed at about
  70 % duty), so the motors never got full power.
- **Now:** forward, above throttle 230 (about 90 % pedal) the duty blends linearly from
  the speed loop's output to 100 %, reached at 250 (about 98 %, so a fully pressed pedal
  always gets there). `full_throttle_duty()` in `speed_pid.h`, used by both the speed
  loop and the open-loop build. The loop's correction restarts while in the blend, so
  it doesn't wind down and cut power when the pedal comes back. Reverse is unchanged
  (half speed).
- **Watch:** full power draws more current, so the 1 A, 100 ms overcurrent trip may
  catch hard starts on the ground.
- **Tests:** `tests/speed_pid_test.c` (blend values, never below the loop's duty,
  rising with the pedal). Not yet run on the car.

### Reverse on wheel button 1
- **Changed:** the proxy's wheel button 1 no longer injects out-of-range steering and
  throttle; each press toggles reverse (`--reverse-button N`, `-1` none;
  `--fault-button`, `--fault-steer`, `--fault-throttle` removed). Out-of-range
  injection stays on the cockpit's `r` key and SIGUSR2.
- **Path:** the proxy holds `rgbButtons[127]` while reverse is selected
  (`LAB2_REVERSE_BUTTON_SLOT`); the Pi sets `CTRL_REVERSE`, bit 3 of CTRL byte 5, now
  part of `CTRL_BTN_MASK`; N3 drives both motors backward (`motor_set_reverse()`).
- **Safety:** N3 changes direction only when both wheels are at or below 50 mm/s and
  the throttle is released, braking until then (`node3_rear/src/direction.h`). Reverse
  targets half the forward speed for the same throttle. The speed PID works on the
  speed in the driven direction, so it's the same loop both ways. The rear console's
  `drive:` line shows `REVERSE` / `forward` and when a change is waiting.
- **All three nodes must be updated together:** an old STM32 rejects a CTRL with the
  reverse bit as out of range.
- **Tests:** `tests/direction_test.c`; the proxy's packet checked against
  `catalog.py`'s CTRL. Front, rear and rear-Nucleo builds succeed; the cockpit only
  checked on the Mac. Not yet tested on the car.

### Every node relays
- **Before:** only N2 relayed, so a double fault that cut N1 from N2 (N3 would have
  to relay) or N2 from N3 (N1 would) became a system error.
- **Now:** N1, N2 and N3 each forward a first copy to the other bus when the routing
  graph needs a hop through them. `raft_route_relay()` / `raft_route_live_hop()` take
  the relaying node (`self`); with three nodes the relay is always the third node. While
  the graph is incomplete only N2 relays, as before, so startup doesn't triple the
  traffic. N3: `RELAY_ENABLED 1`, the front's relay code (`relay.c` identical on both).
  N1: `relay_frame()` in the cockpit's CAN receive thread (one non-blocking write),
  restamping a relayed REF like the STM32s; `--no-relay` turns it off; counts on the
  report's `relay` line; `HB_B2_RELAY` set in its heartbeat.
- **Tests:** `tests/raft_route_test.c`: N1 bridging N2-A / N3-B, N3 bridging N1-A /
  N2-B, nobody relaying with all links up or its own frames, only N2 relaying on an
  incomplete graph, live-heartbeat hops for N1. All host tests pass; front, rear and
  both Nucleo builds succeed; the cockpit was only checked on the Mac with stand-in
  Linux headers, not built. Not yet tested on the car.

### Steadier Wi-Fi for the Mac proxy
- **Added:** `mac/steady_wifi.sh` runs `mac_proxy.py` (same arguments) with macOS's
  AWDL link (`awdl0`, `llw0`: AirDrop, Handoff, Sidecar) held down and the Mac kept
  awake. AWDL takes the radio off-channel for 50-200 ms; the cockpit faults after 90 ms
  without a wheel packet. A root helper re-checks every second (macOS brings AWDL back
  on demand) and restores it when the script ends, even after Ctrl-C or `kill -9`.
  `--check` / `--check-steady` measure 30 s of round trips.
- **Changed:** `mac_proxy.py` sends at Wi-Fi's voice priority (macOS
  `SO_NET_SERVICE_TYPE` = voice; DSCP EF elsewhere), ahead of bulk traffic on the
  Mac's uplink. Shown in its start line.
- **Tests:** hold, macOS re-enabling AWDL mid-run, and restore after Ctrl-C or a hard
  kill, with stand-ins for `sudo` and `ifconfig`; the latency check run for real. Not
  yet run with the real `sudo` or with the car.

### Rear motor direction flipped back (N3)
- **Changed:** removed `motors-reversed` from `node3_rear/app.overlay`: forward drive
  is the Lab 2 H-bridge inputs again (IN1-IN4 = 0,1,1,0) on the PCB, and the motor
  current signs with it (left reads negative, flipped in software, so forward is
  positive). The option stays in the code: add `motors-reversed;` to flip it again.
- Not yet checked on the car.

### Raft history file on the Pi (N1)
- **Added:** `raft.log` (in the cockpit's folder; `COCKPIT_RAFT_LOG` overrides), a
  readable history kept across runs: a header per run, every Raft line the cockpit
  prints, and each term / leader / role change (new, also on the console), each with the
  date and time. Written by the log thread (`log_raft()` in `log.c`), never by the Raft
  or CAN threads. `test_cockpit.py` points it at its temp folder.
- **Tests:** `log.c` on the Mac with three threads logging at once: every line in the
  file, in order per thread, console-only lines kept out. The cockpit (Linux-only) is
  not yet built or run on the Pi.

### Encoder pull-ups on the PCB (N3)
- **Seen:** both encoders read 0 while the wheels turned, so the speed PID drove full
  duty for almost any throttle, and the right motor tripped the 1 A overcurrent.
- **Changed:** `bias-pull-up` on PA0, PA1, PA8, PA9 (both encoders' A and B) in
  `node3_rear/app.overlay`; the PCB has no pull-ups. Checked on the chip after flashing:
  all four pins pulled up and reading high at rest. Not yet checked with the wheels turning.

### 1 A overcurrent protection per motor (N3)
- **Added:** if either motor's 20 ms mean current stays at or above 1 A for 100 ms while
  it is driven, the rear raises FAULT_MOTOR_OVERLOAD (detail 1 = left, 2 = right); the
  zone fault makes DRIVE brake both. After 2 s it may drive again. `MOTOR_LIMIT_MA`,
  `MOTOR_TRIP_MS`, `MOTOR_RETRY_MS` in `node_config.h`; the trip logic, shared with the
  servo, moved to `shared/overload.h`.
- **Why only while driven:** braking from speed sends current back through the sensors,
  and a hard stop shouldn't read as an overload. The magnitude is used, so a wrong sensor
  sign can't hide one.
- **Tests:** `tests/overload_test.c` (trip logic). Not yet run on the board.

### Rear motors reversed on the PCB (N3)
- **Seen:** on the PCB both motors ran backward on throttle.
- **Changed:** `motors-reversed` in `node3_rear/app.overlay` swaps the H-bridge inputs for
  forward drive (IN1-IN4 = 1,0,0,1 instead of 0,1,1,0), and the motor current signs
  with them, so forward still reads positive. Brake is unchanged. The Nucleo build is as
  it was.

### Servo current calibrated, 1 A overcurrent protection (N2)
- **Calibrated:** the front's servo current read about 15x low. Against the bench supply
  (12 V): holding full right drew 0.25 A more and read 23 mA, full left 0.31 A and 27 mA.
  With the 8 V regulator ~90 % efficient that is ~340 / ~420 mA at the servo, so
  `current-uv-per-amp` is now 52800 (was 800000, the INA180A1 x 40 mOhm design value).
- **Added:** if the 20 ms mean servo current stays at or above 1 A for 100 ms, the servo
  is switched off (no pulses) and the front raises FAULT_MOTOR_OVERLOAD (0x08), so the
  car goes to SYS_ERROR and brakes. After 2 s it tries again. `SERVO_LIMIT_MA`,
  `SERVO_TRIP_MS`, `SERVO_RETRY_MS` in `node_config.h`; logic in `overload.h`.
- **Tests:** `tests/overload_test.c`. Not yet run on the board.

### Servo uses the wheel's full range (N2)
- **Changed:** full left lock at steer -32767, full right at 32766 (was +-10000, so the
  servo hit full lock with less than a third of the wheel's travel). `steer.c`,
  `design_values_table.html` (STEER_SAT, Steering Map), `docs/test_vectors.md`.
- **Capped:** the servo stops where steer +-18500 would put it (39-141 degrees, 933-2066 us);
  turning further holds it there. `STEERING_CAP` in `steer.c`.

### Cockpit prints without blocking its heartbeat (N1)
- **Changed:** event lines from the timer, CAN receive and Raft threads go through a queue
  (`node1_pi/log.c`) written out by a thread of their own. The once-a-second summary holds
  stdout while it prints, so lines don't interleave. A full queue drops lines and says so.
- **Why:** `printf` blocks while the terminal can't keep up (SSH, a paused scroll), and the
  timer thread sends HB_N1 and the Raft thread holds the Raft lock. Each late wheel packet
  makes both threads print. 60 ms of silence from the leader starts an election, which
  fits N1 losing leadership to N2 while cockpit kept running.
- **Tested:** with cockpit's stdout pipe never read and ~300 KB of FAULT lines to print, the
  old build sent 0 heartbeats in 3 s and the new one 150, gaps at most 27 ms.
  `test_cockpit.py` passes.

### Heartbeat ages can't wrap (N1, N2, N3)
- **Changed:** `shared/elapsed.h`; HB_MON's DEG and zone-lost checks, the BLINK staleness
  check, and the cockpit's DEG, zone-lost, UDP-timeout and FAULT-hold checks use it.
- **Why:** each check reads the time, then reads a timestamp that a higher-priority receive
  path may have written after that. `now - then` then wraps to a huge age, which reads as
  "not heard" (a false DEG, lost zone or UDP timeout). On the Pi the window includes the
  heartbeat send and the lock wait; on the STM32s it is microseconds.
- **Measured:** a rear build counting both versions saw it 0 times in 23,000 checks
  (2 minutes), so it doesn't explain the occasional DEG on the STM32s by itself.
- **Tests:** `tests/elapsed_test.c`; `node1_pi/test_cockpit.py` still passes.

### CAN chips recover from bus-off (N2, N3)
- **Seen:** the rear's bus B transceiver can't send. Its MCP2515 went bus-off, the
  firmware's stop/start left it stuck in configuration mode, and it stayed deaf until the
  STM32 restarted. Before getting stuck it flickered: dozens of CANLINK UP/DOWN entries
  for N3 bus B in the Raft log.
- **Changed:** `canbus_flush()` resets and sets up a chip that is bus-off or stopped. After
  a bus-off the bus stays degraded until a frame has gone out on it, so DEG now also means
  "can't send here". A bus that is jammed at boot is retried instead of given up.
- **Bus afterwards (rear):** on the broken bus B, frames received in every 1 s report, DEG B
  steady, no new log entries in 37 s, bus A unaffected. With bus A's bit rate deliberately
  scrambled, it was back after about 1.4 s without a restart.

### CAN chips set up again after power-on (N2, N3)
- **Seen:** after a power cycle with the car firmware, DEG stays on everywhere and bus A
  is full of receive errors, while `tests/can_link` works on the same wiring.
- **Changed:** `canbus_init()` waits 50 ms and sets the bit rate again before starting
  each MCP2515.
- **Why:** Zephyr's driver writes the bit timing and interrupt enables 128 us after its
  reset command and never checks them. On the PCB the chips can still be in power-on
  reset then, so the writes are lost. With this change, bus A came up on all three
  nodes after a power cycle; the lost writes themselves were not observed.

### N2 and N3 moved to the car PCB, speed PID back on
- **Changed:** `app.overlay` in both nodes is now the PCB. The old wiring is
  `nucleo.overlay` (`-- -DDTC_OVERLAY_FILE=nucleo.overlay`). ADC channels, current
  scale, encoder timers and encoder direction moved from C into the overlays.
- **PCB differences:** 16 MHz crystal, internal pull-up on the test button, encoder
  A/B swapped, and an INA180 for the servo current. Signals the PCB doesn't route
  (SRV, PPS, SYNC, LEADER, REF_RX) are left out.
- **PID:** `DRIVE_PID_ENABLED` is 1 again, with Lab 2's gains. A wheel reading
  backward faster than 100 mm/s gets the feedforward duty only, so a reversed
  encoder can't run the motor up to full power. The encoders are read in every
  mode, so a wheel turned by hand shows on the console.
- **Tests:** `tests/speed_pid_test.c`.

### Current sensing samples continuously
- **Changed:** the servo is sampled at 10 kHz (as the PCB schematic asks) and the
  motors at 1 kHz. Each reading is the mean of a 20 ms window, and the console also
  shows the peak. A failed read now drops the value instead of repeating the old one.
- **Why:** the old code took one short burst every 20 ms. That is also the servo's
  PWM period, so it always saw the same part of the cycle.
- **Not measured:** what N2's extra 10,000 samples/s cost its CPU and relay timing.
- **Tests:** `tests/current_math_test.c`.

### Pi pins moved to the car PCB
- **Changed:** `testpoints.h` and `testpoints.py` default to the PCB's Pi header
  (J301). CAN_TX_A/B, DEG_A/B, ERR, PPS, LEADER and REF_RX moved.
  `make BOARD=breadboard` / `PI_BOARD=breadboard` keep the old wiring.
- **Added:** CAN_RX_A/B on the Pi, and the PCB's self-test button on GPIO17. It
  acts like wheel button 10: single press fails the zone, double press recovers.
- **Why:** the old map drove GPIO17 (LEADER), which the PCB's button shorts to
  GND. See docs/lab3_pin_map.md, "Pi on the car PCB".
- **Tests:** `test_cockpit.py` checks the pin directions, the pull-up, the
  button and the CAN_RX toggles against a file standing in for the registers.

## 2026-11-14 (uncommitted, not yet flashed)

### Relayed Raft fragments retry for a TX buffer
- **Changed:** N2's relay sends a bulk Raft fragment with
  `canbus_forward_try()` in 250 µs slices for up to 2 ms
  (`RELAY_RAFT_TX_WAIT_US`), and forwards waiting CTRL and FAULT frames
  between tries. A fragment it still cannot send is counted as `raftlost` on
  the relay report line. The relay queue grows from 16 to 32 entries.
- **Why:** in the 17:48 hop capture, N2 failed to relay 13–42 frames/s on bus
  B (3–13 on A) because relayed frames used `K_NO_WAIT`. N3 never received the
  6-fragment APPEND for entry 20, so its log stayed at commit 19 for 28 s.

### Client waits for its own commit before re-reporting a link
- **Changed:** `CLIENT_REPLY COMMITTED idx=N` records N for that subject. A
  node's own link that its graph disagrees with is not reported again until N
  is applied locally, or until `RAFT_CLIENT_REPAIR_HOLD_MS` (1 s) passes.
- **Why:** N3 re-sent `CANLINK_DOWN N3 A` about 10 times a second while it
  waited for entry 20, which added load to the relay.
- **Tests:** `test_committed_reply_holds_graph_repair` in `raft_agent_test.c`.

### Clock synchronization (Part 6)
- **Added:** `shared/timesync.c` (offset slewing, the drift ratio, holdover),
  STM32 `gtime.c`, and Pi `gtime.c`. REF is stamped per bus with global time,
  N2 restamps relayed REF, and a PPS thread prints one `SYNC:` line per global
  second. Details are in docs/lab5_protocol.md, "Time synchronization from
  REF".
- **Tests:** `tests/timesync_test.c` uses a +60 ppm follower with ±30 µs
  receive jitter. The model stays within 27 µs and measures −63 ppm. A
  300 µs handover is slewed 50 µs per REF.
- **Hop capture 20:42-20:47 (N1 off B, then N3 off A, both restored):** N2
  and N3 committed entries 13-16, one per link change, within the same 1 s
  report, with matching log hashes. `raftlost` stayed at 0, and both nodes
  stayed synced the whole time, N3 through the relay as well. REF error had a
  median of 12-14 us and a 95th percentile of about 95 us. Drift was +51 ppm
  on N2 and +60 ppm on N3. N2 still lost 5-16 relayed non-Raft frames a
  second on bus B, so N3 got only 44-48 CTRL a second.

### Lab 5 test-point pins
- PPS, SYNC, LEADER and REF_RX on PC10, PC11, PC12 and PD2 (morpho CN7 pins
  1-4) on both STM32s, since no Arduino pin is free. On the Pi they are
  GPIO12, 21, 17 and 27 (header pins 32, 40, 11 and 13). See
  docs/lab3_pin_map.md, "Lab 5 pins".
- **Pending:** blinkers driven from global time, and calibrating
  `TIMESYNC_REF_DELAY_US` against the scope.

### Pi DEG_A flicker on the hop: a catch-up storm, now paced
- **Seen:** relay setup with N3 leading. The Pi's DEG_B was on as expected,
  but DEG_A flickered. Bus A had no error frames and its error counters
  stayed flat. The Pi's own CTRL was steady (max gap 42.5 ms), but N2's
  heartbeat arrived 33/s and the relayed HB_N3/REF about 28/s. There were
  54 silences over 44 ms in 15 s.
- **Cause:** bus A carried ~2,000 frames/s: N3 sent ~213 one-entry APPENDs/s
  to the Pi and the Pi rejected each (~1,740 frames/s), all relayed by N2,
  starving its transmit buffers. The Pi's entries #31-33 were committed
  but from an older term: a log kept across a reflash of the other nodes,
  since the log is in RAM. The leader walked back #34 -> #31, the Pi
  refused at its committed #31 and asked for #34 again. Every empty APPEND
  started another such walk, and they never stopped.
- **Fixes (shared/raft_agent.c):**
  - A follower whose committed entry conflicts with the leader's drops its
    RAM log and resyncs from #1 or a snapshot (`RAFT follower: committed #n
    conflicts ... resync`).
  - The leader keeps one catch-up APPEND outstanding per follower and ignores
    stale replies, with a 50 ms timeout (`RAFT_CATCHUP_TIMEOUT_MS`).
- **Test:** `test_committed_conflict_resyncs_without_storm`. The Pi resyncs
  to N3's 40 entries in under 1 s with 174 messages in total.

### Random mode: any majority elects at boot
- **Was:** the random-mode boot election waited until all three nodes were
  heard, so two STM32s booted without the Pi never chose a leader.
- **Now:** the boot election timer starts once a majority is present (self +
  one peer). A late node joins as a follower. For the seed runs, start the
  cockpit first, then reset both STM32s, so all three meet at once.
- **Seeds:** `RAFT_SEED_N2_WINS` 14 and `RAFT_SEED_N3_WINS` 112 join
  `RAFT_SEED_PI_WINS` 408. `raft_random_test` checks, for each seed: two
  nodes elect without the Pi, the Pi then joins as a follower, and the seed
  picks the winner when all three start together.

### A returning node is no longer silenced by its own NODE_DOWN
- **Seen:** after the Pi was powered off and came back with the proxy
  running, hazards stayed at 2 Hz. On the bus the Pi sent only heartbeats:
  no CTRL, no BLINK, no APPEND_ACK, no CLIENT_UPDATE. N3 was leading; N2 and
  N3 reported CTRL timeouts and fell back to stale-BLINK hazards.
- **Why:** while the Pi was down the log committed `NODE_DOWN N1`, which
  also marks N1's links down. The returning Pi replayed it, and
  `raft_route_send_on_bus()` refused both buses because the graph said its
  own links were down. Only heartbeats bypass routing. The reports that
  would fix the graph (`NODE_UP N1`, `CANLINK_UP N1`) were blocked by the
  same rule, so it never recovered. A rebooted STM32 would have done the same.
- **Changed:** a node's own link state comes from its local DEG detection,
  checked before routing. The graph only decides whether a bus has anyone
  to hear the frame. New `raft_route_test` case covers this.

### Isolated node flashes 2 Hz, not failure-mode 4 Hz
- **Seen:** with both of N2's jumpers pulled, N2 flashed 4 Hz while N3 flashed
  the cockpit's 2 Hz hazards. N2 had lost N1's heartbeat only because N2
  itself was cut off, and `blink.c` treated any N1 loss as the cockpit down.
- **Changed:** failure mode (4 Hz) now requires N1 silent while this node
  still hears a bus. A zone that is ISOLATED, or has both buses degraded,
  flashes 2 Hz hazards. Its phase stays on global time (holdover), so it
  should stay in step with the other zone.

### Rest of the lab: rejoin, replay, snapshots, random leader, events, debug
- **Pi back (checkoff 7):** the default leader listens 250 ms before taking
  term 1, and joins a running cluster as a follower instead. Each node prints
  every committed entry once, marked `(replayed)` if it arrived already
  committed. The Pi's `raft_seen.log` stops entries shown before a restart
  from appearing again.
- **Log size:** a 256-entry RAM window with snapshot compaction and
  InstallSnapshot (an APPEND with entry count 0xFF, no new CAN ID) replaces
  the 64-entry log that rejected everything once full. `log_size` = 30,000
  lifetime entries. `log=` is now a running hash, so it still covers
  compacted entries.
- **COCKPIT_ERROR on cockpit loss:** STM32 clients report it with `NODE_DOWN
  N1`. The leader accepts it only if it has lost N1 too, and the STM32 drops
  its report when N1 returns.
- **EVENT entries:** the test button logs `APPLICATION` (1 = test fault on,
  2 = off) from the node that was pressed (checkoff 5).
- **Debug:** `RAFT_DEBUG` prints election and append messages as `RAFT ...`
  event lines.
- **Random leader (checkoff 8):** `LEADER=random` and `SEED=` build options
  for the Pi Makefile and the STM32 CMake. The boot election waits until
  every node is heard; `SEED=408` makes the cockpit win.
- **Tests:** `make -C tests` runs everything. New: boot listen (fresh and
  rejoin), 296 entries through the 256-entry window with snapshot catch-up
  and replay flags, cockpit-error acceptance, `raft_client_forget()`, an
  isolated leader changing the term exactly once, the snapshot codec, and
  `raft_random_test.c` (seed 408: N1 wins term 1).
- **Unverified:** none of this has run on hardware, and the STM32 code is only
  stub-compiled.

### Response-time statistics commented out
- **STM32s:** `WCET_MEASURE` and `JITTER_MEASURE` are 0 in `lab3_config.h`
  (the old `1` lines are left commented), so every probe compiles away. The
  WCET and J tables in `report.c` are commented out.
- **Pi:** the UDP->CAN latency line (mean/max) and the J table (max/mean),
  with their recording, are commented out in `cockpit.c`. The `J_*` tags
  stay, because `send_on_j()` calls still pass them.
- To restore them, uncomment those lines and set the two STM32 switches
  back to 1.

### Blinkers and hazards from global time; Zephyr system time
- **Blinkers:** N2 and N3 time FL/FR/RL/RR from `global_gettime()` through
  `shared/blink_phase.h`: on for the first half of each period, aligned to
  whole global seconds. Each lamp edge is a timed wake-up, no longer a 10 ms
  poll or a reaction to a BLINK frame. Front and rear therefore differ only by
  the sync error and wake-up latency, not by BLINK delivery.
- **Rates:** turn signals 1 Hz, hazards 2 Hz, failure-mode hazards (N1 lost)
  4 Hz. These were 1 Hz everywhere before.
- **Cockpit:** sends BLINK on each global-time lamp edge and on mode changes,
  and at least every 500 ms. A mode change no longer restarts the phase, so
  the first toggle after a change can come sooner than 500 ms. A new Pi test
  checks that hazard toggles are 250 ms apart.
- **System time:** follower STM32s call Zephyr's
  `sys_clock_settime(SYS_CLOCK_REALTIME)` after each REF they use. The SYNC
  line adds `sys=` and `ratio=`.
- **Tests:** `tests/blink_phase_test.c`. On the Pi, BLINK and UDP-timeout
  checks fail now and then on this code and on the committed code (1 run in
  6), when the test's simulated wheel stalls for more than 90 ms.
- **Unverified:** the STM32 build, and FL/RL alignment on the scope.
- **Zephyr 4.4.99:** `<zephyr/posix/time.h>` is gone, and the libc's
  `<time.h>` does not declare POSIX `clock_settime()`/`clock_gettime()`
  (implicit-declaration errors on the Mac build). The native
  `sys_clock_settime()`/`sys_clock_gettime()` from `<zephyr/sys/clock.h>`
  replace them, so `CONFIG_POSIX_TIMERS` is no longer set.

## 2026-11-12

### `4d2fa9f` Heartbeat may wait 0.5 ms for a TX buffer
- **Changed:** a node's own heartbeat waits up to `HB_TX_WAIT_US` (500 µs)
  for an MCP2515 TX buffer instead of `K_NO_WAIT`, only on a bus that is not
  degraded. CTRL, FAULT, BLINK, and relayed frames are unchanged.
  `queue_on()` in `canbus.c` takes the wait as a parameter.
- **Why:** the Zephyr MCP2515 driver frees a buffer slightly after its TX
  callback, so a `K_NO_WAIT` heartbeat could find none free while at most two
  frames were counted in flight. N2's heartbeat on bus B arrived 157/250
  times with a 180 ms gap.
- **Result:** every heartbeat on both buses (10 s capture: N2 500/500 on A and
  B, N3 500/500 and 499/499). N3 shows `full=0`; N2 shows `full` only on bus
  B, from relayed copies.

### `7a5b855` Raft sends are fail-safe; transmit debug counters
- **Changed:** a bulk Raft fragment waits up to 1 ms
  (`RAFT_TX_RESERVE_WAIT_US`) for a spare TX buffer, then is sent anyway with
  the old 2 ms wait, counted as `late`. It is never skipped. N2's relay does
  the same (`raftlate`). Each report bus line adds `tx q=` (frames
  `can_send()` accepted) and `infl N max M late L`.
- **Why:** the first version skipped a fragment after a 3 ms wait. Only
  fragment 0 of every message reached the bus (0 of 109 multi-frame messages
  complete), so N2 sat as a candidate at term 885 while N3 led at term 351.
- **Result:** 100/100 APPEND and APPEND_ACK messages complete; N2 and N3 agree
  on term and leader. `q` matches `ok` and `infl` is 0 when idle, so the
  in-flight count is accurate.

### `ead5b3e` MCP2515 SPI at 8 MHz request (5.25 MHz actual)
- **Changed:** `spi-max-frequency` from 4 MHz to 8 MHz in both STM32 overlays.
  SPI1 on the F401 runs from the 84 MHz APB2 clock with power-of-two dividers,
  so the real clock goes from 2.625 MHz to 5.25 MHz.
- **Why:** N2 relays about 190 frames/s through one SPI bus shared by both
  MCP2515s; its TX completions fell behind and its heartbeats were dropped.
- **Result:** N2's heartbeats on bus A went from 388/500 to 497/500 with no
  CAN errors at the new clock. Bus B still lost about 8% until `4d2fa9f`.

### `39b3912` Keep a TX buffer free for Lab 3 frames
- **STM32:** count frames in flight per bus from `can_send()` to the TX
  callback; bulk Raft fragments may use at most 2 of the 3 MCP2515 buffers
  (`RAFT_TX_MAX_INFLIGHT`). N2's relay applies the rule to relayed fragments
  and keeps forwarding CTRL and FAULT while one waits. N3's `relay.c` now
  matches N2's (it is compiled out on N3).
- **Pi:** Raft frames go out on a separate TX-only socket per bus with
  `SO_PRIORITY` 2 (pfifo_fast band 2); the Lab 3 socket uses 6 (band 0), so
  CTRL and HB are dequeued first. `can_rx` ignores N1's own Raft frames.
  `can_up.sh` raises `txqueuelen` from 10 to 32.
- **Why:** an empty APPEND is 4 fragments back to back; they filled all three
  MCP2515 buffers and the heartbeat, sent with `K_NO_WAIT`, was dropped
  (N3: 1-3 per second).
- **Note:** its skip-on-timeout rule broke Raft; fixed in `7a5b855`.

### `88ab415` Stop the CLIENT_REPLY storm; heartbeats outrank bulk Raft
- **CAN IDs:** REF stays at `0x040`-`0x042`. Votes, appends, and client
  messages move from `0x044`-`0x05A` to `0x140`-`0x156`, above the heartbeats
  (`0x100`-`0x102`). STM32 receive filters stay at six: BLINK and FORCE share
  one. `raft_id_slot()` keeps the transport's reassembly table compact.
- **Client pacing** (`shared/raft_agent.c`): link, node, and cockpit reports go
  through `raft_client_observe()` and are logged only after holding 50 ms
  (loss) or 100 ms (recovery). A newer state replaces a queued one for the
  same link or node. After `REJECTED` the client waits 1 s instead of 100 ms.
  The leader stays silent while another entry is in flight and answers its own
  client locally instead of over CAN.
- **Why:** the 64-entry log filled, the leader rejected every update, and
  clients resent every 100 ms (about 90 rejected replies/s per bus). That
  traffic outranked heartbeats, gaps reached 60-80 ms, DEG flickered, and each
  flicker added two more log reports. The term had reached 1389.
- **Tests:** host tests cover the ID order and filter masks, debounce,
  coalescing, the 1 s backoff, and the leader rejecting its own request
  without sending a frame.

### `2c9625f` Initial Raft
- Shared portable Raft core in `shared/` used by the Pi and both STM32s:
  `protocol.h` (CAN IDs), `raft_wire.h` (message codecs), `raft_transport.c`
  (5-byte fragments and reassembly), and `raft_agent.c` (roles, terms,
  elections, one-entry APPEND, commit on majority, network graph).
- Default startup: N1 leader in term 1, REF every 20 ms, empty APPEND every
  100 ms; followers elect after 3 missed REFs plus 0-39 ms of random delay.
  `RAFT_DEFAULT_LEADER -1` starts with an election instead.
- Lab 3 heartbeat monitors report CANLINK and NODE changes; the Pi reports
  COCKPIT_OK and COCKPIT_ERROR. Each node prints its term, log, and graph once
  a second.
- Host tests: `tests/raft_wire_test.c`, `raft_transport_test.c`,
  `raft_agent_test.c`.

## Known issues
- **Log capacity:** the working log holds 64 entries in RAM and is lost on
  reset. When full, the leader rejects every update. Needs a ring buffer with
  snapshots.
- **N2 relays everything:** about 70 relayed Raft frames/s are duplicates when
  all links are up, and relayed copies on bus B still fail with `full`.
  Relaying Raft frames only when the sender is not heard on the other bus
  would remove that load.
- **Elections:** no Pre-Vote or CheckQuorum, and a restarted cockpit claims
  term-1 leadership with an empty log, so the term can climb (checkoff step 10).
- **Not started:** clock synchronization (`global_gettime()`, drift), PPS,
  blinkers on global time, LEADER and SYNC indicators, failure-mode hazards,
  graph-based routing.
