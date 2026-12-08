# Rear node CAN test

Finds out why the rear node (N3) isn't on the CAN buses, using only the rear STM32
and the Pi. The test firmware uses the real firmware's pins and clock
(`node3_rear/app.overlay`) but talks to the two MCP2515 CAN chips directly. The motors
are held off. It has been run against simulated chips, not yet on the board.

| Message | Direction | Meaning |
|---|---|---|
| `5A1` on bus A, `5B1` on bus B | Rear to Pi, 10 a second | "REARA" / "REARB" and a counter |
| `123` | Pi to rear | Ping, sent by hand |
| `5A2` on bus A, `5B2` on bus B | Rear to Pi | Reply to a ping, with the same data |

## Setup

- Wheels off the ground. Stop `cockpit` on the Pi.
- ST-LINK on J502, and its UART on J501 (115200 baud).
- Front node: both 2-position switches OFF. Leave the termination switches as they are
  (ON at the rear and front, OFF at the Pi).

Build and flash from the repo root:

```
west build -p always -b nucleo_f401re tests/rear_can -d tests/rear_can/build
west flash -d tests/rear_can/build
```

The console must say `REAR CAN TEST`. The wiring checks run once at power-up, so
**turn the 12 V off and on after each switch change**. The results repeat every 15 s.

## Step 1: rear node alone

Rear 2-position switches A and B: **OFF**. Power-cycle and read `RESULTS`.

| Check | If it fails |
|---|---|
| `SPI` | SPI wiring or chip select. `ff ff` or `00 00`: that chip isn't answering. Errors only at 5.25 MHz: signal quality, so a slower SPI clock would help |
| `CRYSTAL` | `no clock`: that chip's crystal isn't running. Wrong MHz: wrong crystal |
| `INT` | The chip works, but its interrupt doesn't reach the STM32. The real firmware would then never receive a frame |
| `LINE` | The receive line is stuck with the bus disconnected, so the fault is in this node's own transceiver or CAN chip |

All eight must pass before going on. The sends are `unacknowledged` here: nobody is
listening.

## Step 2: rear node on the bus, Pi off it

Rear switches **ON**, Pi 2-position switches **OFF**. Power-cycle.

`LINE` must still pass on both buses. If it passed in step 1 and fails now, something
on the bus itself is holding it.

## Step 3: rear to Pi

Pi switches **ON**. Power-cycle, then on the Pi, in `node1_pi`:

```
./can_up.sh                          # prints which canX is bus A and which is bus B
candump -ta -e any,0:0,#FFFFFFFF     # all frames, and errors
```

Expect `5A1` on bus A and `5B1` on bus B, 10 a second, with the last byte counting up.
The rear console shows `sent 10 ok`, and its DEG LEDs go off.

| Rear console | Pi | Meaning |
|---|---|---|
| `sent 10 ok` | Shows `5A1` / `5B1` | Working |
| `sent 0 ok`, `tx error`, tec 128 | Nothing | The frames don't reach the Pi, or the Pi's interface is down |
| `sent 0 ok`, `tx error` | Error frames | The Pi hears the rear but can't decode it: bit rate, or the Pi's own crystal |
| `line held low` | Anything | The line doesn't return to idle after the rear sends |

## Step 4: Pi to rear

In a second terminal on the Pi, using the names `can_up.sh` printed:

```
cansend can0 123#DEADBEEF
cansend can1 123#DEADBEEF
```

Expect `5A2` (bus A) or `5B2` (bus B) with `DE AD BE EF` in `candump`, and
`received 123` on the rear console.

## Afterwards

Put the car firmware back:

```
west build -p always -b nucleo_f401re node3_rear -d node3_rear/build
west flash -d node3_rear/build
```

With `cockpit` running, the rear's DEG LEDs should go off. If every step here passed and
they don't, the fault is in the real firmware or its CAN driver, not the wiring.
