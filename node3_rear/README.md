# N3 - rear Nucleo (drivetrain): zone controller

The Lab 3 firmware for this zone: the shared dual-CAN layer, heartbeats, heartbeat
monitoring with degraded LEDs and zone failure, the test points, and the Lab 2
drivetrain: H-bridge, encoders, PID speed loop and motor current sensors.
The throttle sets a target speed (0-650 mm/s), and the PID loop holds each wheel
at it. For a bench with no encoders, set `DRIVE_PID_ENABLED` to 0 in `src/drive.c`:
the duty then comes straight from the target speed (550-700 /1000).
Design decisions (catalog, thresholds, priorities, relay): `docs/lab3_design.md`.

Files listed under "shared" in `CMakeLists.txt` are identical in
`node2_front/` and `node3_rear/`; `src/node_config.h` (identity, relay,
current-sensor channels) and the zone's own actuator files differ.

| File | What it does |
|---|---|
| `src/catalog.h` | Message IDs, payload layouts, CTRL range check (Lab 2 values) |
| `src/lab3_config.h` | All thresholds and thread priorities |
| `src/canbus.c` | Both controllers, catalog filters, send-on-both-buses helper with per-ID sequence numbers, dedup by (ID, seq), heartbeat ages per bus |
| `src/hb.c` | HB_TX every 20 ms; HB_MON every 5 ms: DEG_A/B, zone failure, ERR |
| `src/ctrl.c` | Latest valid CTRL (CRC and range checked), wakes the actuator task |
| `src/current_sensor.c` | Lab 2 current sensors; list in `node_config.h`, channels and scale in the overlay (N3: both motors) |
| `src/motor.c` | Lab 2 L298 H-bridge driver |
| `src/encoder.c` | Lab 2 wheel encoders (TIM1, TIM2) |
| `src/speed_pid.h` | The speed controller itself; host test in `tests/speed_pid_test.c` |
| `src/drive.c` | DRIVE (CTRL -> brake / coast / target speed) and PID (10 ms speed loop) |
| `src/relay.c` | Every node: forwards the first copy of a frame to the other bus when the routing graph needs a hop through this node |
| `src/report.c` | Console summary once a second |
| `src/tp.c` | Test points |
| `app.overlay`, `nucleo.overlay` | All pins: the car PCB (default), and the old Nucleo wiring. Map: `docs/lab3_pin_map.md` |

**Lab 2 hardware and test points:** wiring tables in `docs/lab3_pin_map.md`
(the Lab 2 actuators and sensors keep their Lab 2 pins; the blinker LEDs moved).

## Nucleo wiring (Arduino header -> XIAO CAN module)

Only for the old Nucleo setup; the car PCB has its own CAN controllers.

| Module pin | Function | CAN A module | CAN B module |
|---|---|---|---|
| 3V3 / GND | Power (3.3 V only) | 3V3 / GND | 3V3 / GND |
| D8 | SCK | D13 (PA5) | D13 (PA5) |
| D10 | MOSI | D11 (PA7) | D11 (PA7) |
| D9 | MISO | D12 (PA6) | D12 (PA6) |
| D7 | CS | D10 (PB6) | D9 (PC7) |
| D6 | INT | D2 (PA10) | D4 (PB5) |

The Lab 3 handout's table has MOSI/MISO swapped on the module side; the
XIAO footprint is D9 = MISO, D10 = MOSI. If you change a pin, change
`nucleo.overlay` to match. Check `osc-freq` against the crystal on the module.

## Build and flash

```
west build -p always -b nucleo_f401re node3_rear -d node3_rear/build      # the car PCB
west flash -d node3_rear/build
```

For the old Nucleo wiring, add `-- -DDTC_OVERLAY_FILE=nucleo.overlay` to the build.
**Never flash that build to the PCB**: its pins drive the motor enables. The first
console line says `PCB wiring` or `Nucleo wiring`.

The PCB needs an external ST-LINK on J502, and a 3.3 V USB serial adapter on J501
(pin 1 RX, pin 2 TX, pin 3 GND) for the console.

With both Nucleos plugged into the same laptop, pick the board by its
ST-LINK serial: `west flash -d node3_rear/build --dev-id <serial>`
(list serials with `st-info --probe` or `STM32_Programmer_CLI -l`).

## Console (115200 baud; on a Nucleo, the ST-LINK virtual COM port)

At boot every test point goes high for 300 ms in turn (set `TP_WALK_MS` to 0
in `src/lab3_config.h` to skip). Then, once a second, with all three nodes up:

```
[N3 12.000s] NORMAL | peers: N1 NORMAL N2 NORMAL | dup 150 echo 50
  A: error-active tec=0 rec=0 DEG 0 | tx ok=50 err=0 full=0 skip=0 | rx: 0x100 x50 0x101 x50
  B: error-active tec=0 rec=0 DEG 0 | tx ok=50 err=0 full=0 skip=0 | rx: 0x100 x100 0x101 x50 0x102 x50
  accepted: 0x100 x50 0x101 x50
  ctrl: ok 50 malformed 0 range 0 | last: steer 0 throttle 128 brake 0 buttons 0x0, 3 ms ago
  blink: off, lamps off
  drive: PID target 327 mm/s | speed L 322 R 340 mm/s | duty L 625 R 618 /1000 | I L 410 mA (peak 620) | I R 395 mA (peak 590)
```

(Example assumes N2 usually gets the bus A copy first, so its forwards land on bus B; the split between buses can differ, the `accepted` line can't.)

- `drive`: OFF (dynamic brake: zone not NORMAL or CTRL older than 90 ms), BRAKE
  (brake >= 4), COAST (throttle <= 2) or PID. Motors only run once both other
  zones are heard and the Pi is sending CTRL.
- `I L` / `I R`: mean motor current over the last 20 ms, positive when driving
  forward, and the largest single sample since the last line. At 1 A for 100 ms while
  driving, both motors brake for 2 s (`OVERCURRENT L` / `R`, fault 0x08). Sampled at 1 kHz. At
  boot, `Zero counts: L= R=` should both be near 1550; far off means a sensor or
  its 5 V supply is missing.
- The `ctrl` line counts CTRL frames accepted / rejected (bad CRC or reserved byte
  = malformed, steering or button bits out of range = range) and shows the last one.
- State: BOOT until both other zones are heard and CTRL arrives; NORMAL;
  SYS_ERROR (ERR high) with a local fault, a lost zone or a faulted / not-ready
  zone; ISOLATED (fail-safe, local hazards) when no other zone is heard.
  `(local fault 0x01)` = test button, `0x04` / `0x05` = bad CTRL (range /
  CRC), `0x06` = no CTRL for 90 ms. Peers show their state, `fault 0x..` or `LOST`.
- **Test button**: S303 on the PCB, the blue USER button B1 on a Nucleo. One press puts the zone in
  SYS_ERROR and sends a FAULT (motors brake, servo centers); press twice
  quickly to recover.
- `blink`: the lamps follow the cockpit's BLINK; `(local)` means hazards
  generated here because the cockpit can't be heard.
- Watchdog: 250 ms; if the board ever resets from it, the next boot prints
  `*** last reset was the watchdog ***`.
- `0x102` is this node's heartbeat; `peers` turn `LOST` 66 ms after a zone's
  heartbeat stops on both buses, and the state goes `SYS_ERROR` (ERR high).
- `rx` counts every copy on that bus; `accepted` counts each (ID, seq) once.
  `dup` is copies dropped, `echo` is this node's own frames relayed back by N2.
- N3 sees N1's frames twice per bus (N1's copy and N2's forward), and its own
  heartbeat comes back from N2 as `echo` (how many depends on which copy N2
  sees first).
- `DEG 1` (LED on): no other node heard on that bus for 44 ms. Also after a
  bus-off, until this node gets a message out again. Pull one of
  this node's CANH/CANL jumpers and that bus's DEG comes on, `tx full` climbs on
  it, and everything keeps running on the other bus.
- `not ready` at boot: SPI wiring, CS pin, or no 3V3 to the module.
- IDs at x25 or x100 instead of x50 in `accepted`: an `osc-freq`/`oscillator=` mismatch.

## First run with motors

The PID needs both encoders to read the right way. Check this before driving, and
after any change to the motor or encoder wiring:

1. Motor supply on, wheels off the ground, no throttle. Turn each wheel forward by
   hand: `speed L` / `speed R` must go **positive** for the wheel you turn.
2. If one goes negative, add or remove `left-encoder-counts-down` /
   `right-encoder-counts-down` in `app.overlay`.
3. If one stays at 0, fix that encoder first. The PID can't tell a dead encoder
   from a stalled wheel, and goes to full power for both.
4. Give a little throttle. Both wheels must turn forward and settle near the target.

A wheel reading backward faster than 100 mm/s gets the plain feedforward duty
instead of the PID's, so a reversed encoder can't run the motor up to full power.

## Test points driven now

All of this zone's rows: CAN_TX_A/B, CAN_RX_A/B, DEG_A/B, ERR, PWM_SET (every duty or brake set: every 10 ms while driving), PWM_OUT (left motor PWM), DIR_A (H-bridge IN1), and RL / RR (the rear blinkers).
