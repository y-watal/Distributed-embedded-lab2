# CAN link test: front and rear STM32s together

Runs on both STM32s at once and shows, for each bus, whether they can talk to each other.
The Pi can watch or join in, but isn't needed. It uses the real firmware's pins and
clocks (`node2_front/app.overlay`, `node3_rear/app.overlay`) and talks to the MCP2515 CAN
chips directly. Motors and servo are held off.

| Node | Message on bus A / B | Reply to a ping |
|---|---|---|
| Rear | `5A1` / `5B1` | `5A2` / `5B2` |
| Front | `5A5` / `5B5` | `5A6` / `5B6` |
| Pi (`pi_link.py`) | `5A9` / `5B9` | Sends the pings (`123`) |

Each node sends 10 messages a second: its name, the bus letter, **`01` if it can hear the
other STM32 (`00` if not)**, an unused byte, and a counter.
From the Pi, that byte is `01` if it hears the rear, `02` the front, `03` both.

## Setup

- Wheels off the ground, `cockpit` stopped.
- 2-position bus switches ON at the front and rear. Termination ON at the front and rear,
  OFF at the Pi. Nothing needs to be switched during the test.

```
west build -p always -b nucleo_f401re tests/can_link -d tests/can_link/build/front -- -DNODE=front
west build -p always -b nucleo_f401re tests/can_link -d tests/can_link/build/rear -- -DNODE=rear
west flash -d tests/can_link/build/front     # ST-LINK on J510
west flash -d tests/can_link/build/rear      # ST-LINK on J502
```

## Step 1: look at the LEDs

On each STM32, **DEG_A off means bus A works both ways** with the other STM32, and DEG_B
the same for bus B. All four off: both buses work, so go to step 4.

## Step 2: read each console

115200 baud: J509 front, J501 rear. `RESULTS` repeats every 15 s:

| Check | If it fails |
|---|---|
| `SPI` | That chip's SPI wiring or chip select |
| `CRYSTAL` | `no clock`: the crystal isn't running. Wrong MHz: wrong crystal |
| `INT` | The chip's interrupt doesn't reach the STM32, so the car firmware can't receive |
| `LINE` | The receive line never goes idle, or most of what it hears is garbled |

Then, every second, one verdict for each bus:

| Verdict | Meaning |
|---|---|
| `GOOD` | Both ways, nothing lost |
| `WEAK` | Both ways, but messages go missing |
| `ONE WAY` | This node hears the other, but not the reverse: the other node can't receive |
| `ALONE` | This node sends correctly and nobody answers |
| `NO ... node, but someone acknowledges` | The Pi hears this node, but the other STM32 is missing |
| `BAD: can't send (bus-off)` | This node can't read back its own signal: its transceiver, or a bus fault |
| `NOT RUNNING` | See the failed check in `RESULTS` |

Put the two consoles side by side for a bad bus:

| One node | Other node | Likely fault |
|---|---|---|
| `BAD` | `ALONE` | The node that says `BAD`: its transceiver or connections |
| `BAD` | `BAD` | Something shared: the bus lines, or one node jamming it (step 3) |
| `ALONE` | `ALONE` | The two aren't connected: a bus switch, or a break between them |

## Step 3: find a node that jams the bus

Press a node's self-test button (S302 front, S303 rear). Its ERR LED comes on and it only
listens. Press again to start sending.

- Front quiet and the rear improves: the front was jamming the bus.
- Rear quiet and the front improves: it was the rear.
- No change either way: look at the bus itself, or the Pi.

A quiet node doesn't acknowledge, so without the Pi the other one should say `ALONE`.
That's a pass here: it means that node can send.

This only stops the CAN chip from sending. A faulty transceiver can still hold the bus;
its 2-position switch is the only way to take that off.

## Step 4: add the Pi

`pi_link.py` is the Pi's version of the test. It sends the same kind of heartbeat, pings
both STM32s once a second, and prints a verdict for each one. It works with the STM32 test
firmware as it is.

```
cd node1_pi && ./can_up.sh && cd ..     # after every PCB power-up
tests/can_link/pi_link.py               # --bus B for one bus only
```

| Under each bus | Meaning |
|---|---|
| `GOOD` | The Pi hears that STM32, and it answers pings |
| `WEAK` | The same, but messages go missing |
| `ONE WAY` | The Pi hears it, but it doesn't answer pings |
| `NOT HEARD` | Nothing from it on this bus |

| Next to `sent` | Meaning |
|---|---|
| `sent 10 ok` | Someone acknowledges the Pi |
| `NOBODY ACKNOWLEDGES` | The Pi sends, but no node on this bus can answer |
| `BAD` | The Pi can't read back its own signal: its transceiver, or a bus fault |

To watch the messages themselves, run `candump any` in a second terminal: `5A9` / `5B9` from
the Pi, `5A1` / `5B1` from the rear, `5A5` / `5B5` from the front. `candump` shows the Pi's
own message only after another node has acknowledged it.

## Afterwards

Put the car firmware back on both:

```
west flash -d node2_front/build      # ST-LINK on J510
west flash -d node3_rear/build       # ST-LINK on J502
```
