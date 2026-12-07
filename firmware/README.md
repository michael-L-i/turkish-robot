# Nucleo firmware

Runs the SO-101 from the NUCLEO-L4R5ZI-P with no Mac in the loop. The programs
share the hardware code in `common/`:

| Program | What it does | Status |
|---|---|---|
| `ice_cream_wireless/` | Holds the cone out, never in one place for long, and whips it away from a reaching hand, using the wireless sensor on the hand | Runs on the arm; dodges tested with faked reaches, not yet against a person, see below |
| `ice_cream/` | The same game for a wired four-zone sensor lying on the table | Built and unit-tested; not yet run on the arm |
| `tap_test/` | Touches a hand held over a table-mounted sensor | Ran once; the arm reached the wrong way, so its arm model is unverified |

```sh
make -C firmware test             # the programs' logic checks, on the Mac
make -C firmware APP=ice_cream_wireless KILL=bench flash   # the wireless ice-cream game
make -C firmware flash            # build and program the wired ice-cream game
make -C firmware APP=tap_test flash
screen /dev/cu.usbmodem* 115200   # console (Ctrl-A then K to quit)
```

The compiler and programmer are the ones bundled with STM32CubeIDE.

## Wiring

| From | To |
|---|---|
| Sensor VIN, GND | Nucleo 3V3, GND |
| Sensor SDA, SCL | Nucleo D14, D15 |
| Nucleo D1, D0, GND | Seeed driver board TX/RX pads and GND |
| Seeed board | arm power supply and servo cable |

The jumper cap on the Seeed board's 2-pin header must be **off** for the Nucleo
to control the arm (on = Mac control over USB). D1 and D0 may go to RX/TX
either way round: the firmware tries both and uses the one that works. Never
connect the Seeed board's 5V, 3V3 or DC pads to the Nucleo.

The retract test, the wave and the link tests that came with the wireless
sensor are described in [docs/wireless-distance-sensor.md](../docs/wireless-distance-sensor.md),
with the wiring for the ESP32 receiver and the kill switch.

## Wireless ice-cream game

`ice_cream_wireless/` plays the game with the one distance sensor that rides on
the arm's hand (hand unit -> ESP-NOW -> ESP32 receiver -> Nucleo `A0`). The
sensor gives a distance but no direction, so the arm cannot tell which side a
hand comes from. It cannot outrun a fast grab either (see Limits), so it also
relies on never being where you expect for long.

### How it plays

- On start the arm unfolds and opens at once; there is no learning tour.
- It holds the cone out low and toward the customer, somewhere different each
  time, for 0.5 to 1.8 seconds. If nobody reaches it moves the cone anyway, to
  another low place or, one time in four, right out of reach.
- Each time the arm stops, what the sensor sees from there is taken as the view:
  the room, the table, or the customer sitting in front. A hand is anything that
  then comes a tenth nearer than that view (at least 40 mm nearer), or anything
  nearer than 220 mm at any time.
- A hand makes it whip the cone to the furthest of four places picked at random
  anywhere it can reach. About one time in three it then wags the cone. It
  waits there 0.4 to 1.3 seconds and glides back out at a random speed.
- If the hand follows, it runs again. After five dodges in a row with no quiet
  moment it holds the cone high and tucked back for 2.5 seconds, ignoring
  everyone, which also rests the motors.
- If a joint falls further behind its target than its speed explains, a hand
  has caught the cone (or something is in the way). It stops pulling and holds
  the arm where it is for 1.2 seconds, then tries to get away. Still held after
  eight tries, it folds and releases.
- If the radio goes quiet it holds the cone high until readings come back.
  After 3 seconds of silence it folds and releases.

The cone can be anywhere in a block of poses built from four moves away from
the lowest, furthest reach: swing to the side (61 degrees each way), lean the
upper arm back (40 degrees), raise the forearm (74 degrees), tip the hand up
(83 degrees). All four joints move on nearly every dodge. By the tap test's arm
model the offered cone is 15 to 28 cm above the table and 31 to 36 cm out, where
the first version held it 39 cm up; nothing comes lower than 14 cm, which
`make test` checks. That model's heights have not been measured on the arm.
Wrist roll and the gripper are still left limp: twisting the cone would not
move it out of reach, and the wrist-roll servo stalled and ran hot in November
(see `docs/hardware.md`).

Limits: the sensor sees a cone about 27 degrees wide in front of the hand, about
11 times a second, and the arm needs roughly a quarter of a second to get the
cone moving. A grab from outside that view, or a fast one from close in, can
still win.

### Running it

1. Fold the arm into its rest pose, facing the customer, switch the hand unit
   on, flash, and open the console. On start-up it checks its timer interrupt
   against the clock (it will not start the arm if that is off), and says what
   the stop switch reads and what answers on the Nucleo's I2C bus. Then it
   prints the distance, kill switch, arm link, supply voltage and servo
   temperatures.
2. Press the blue button (or type `g` in the console). It plays around
   whichever way the arm was facing.
3. When it prints `open for business`, reach for the cone.
4. Press the blue button (or `f`) to fold and release.

Console keys: `g` start, `f` fold, `c` clear a fault, `b` fake a reaching hand
(tests the dodging with nobody near), `k` fake a press of the stop button
(`KILL=bench` only: it makes D8 fall through the pin's own pull resistor, so the
real interrupt fires). While playing it prints twice a second:
the phase, the place as percentages of the four moves, the distance, the
distance it would flee at, dodges, catches, the worst tracking lag, the lowest
supply voltage and the four servo temperatures. It prints a line for every
dodge and every catch.

Typing `g` starts the arm from the Mac, so only do that with the arm in sight.

### Interrupts, timer and I2C

- **Stop switch**: D8 (PF12) raises a pin interrupt (EXTI12) at the highest
  priority. The interrupt latches the stop; the game then folds the arm and
  releases it. To count, the pin has to stay at its stop level for about 40
  microseconds: shorter edges are noise on the wire, and are counted on the
  idle line (`spikes ignored`) instead.
- **Timer**: TIM7 interrupts every 20 ms (`CONTROL_PERIOD_MS`) and each
  interrupt sets off one step of the control loop: read a joint, step the game,
  send the next targets.
- **Serial**: bytes from the radio receiver (USART2) and from the servos
  (USART3) are taken in by interrupts too.
- **I2C**: the distance sensor is read over I2C by the QT Py on the hand, which
  sends each reading by radio. The Nucleo's own I2C bus (D14/D15) carries the
  sensor only in the wired game; here nothing is on it.

### Tuning

Everything is in `ice_cream_wireless/config.h`: the block of poses
(`REACH_FROM_REST` and the four `_TICKS` moves), where in it the cone is offered
(`OFFER_MIN`, `OFFER_MAX`), the distances (`NEAR_MM`, `MARGIN_MM`,
`MARGIN_PART`), the timings and chances of each trick, and the speeds. To hold
the cone lower still, raise the lift and wrist numbers in `REACH_FROM_REST`;
`make test` fails if any place then comes within 14 cm of the table.

### What was measured on the arm

On December 6, with `KILL=bench` and the hand unit on its battery.

The first version (six fixed hiding spots, cone held 39 cm up) ran 71 dodges
over seven runs at 2000 ticks/s. A person could beat it easily: the sensor
looked up over the customer, and hands were only ever seen 3 to 97 mm away.

This version:

- A slow tour (350 ticks/s) of the corners of the block of poses touched
  nothing. Standing still, the elbow sags up to 96 ticks under the forearm.
- With the cone held out toward a person sitting in front, the sensor read 350
  to 510 mm: it now looks at the customer.
- Three runs set off 37 dodges with `b`: 7 at `FLEE_SPEED` 1600 and 30 at 2400
  ticks/s with `FLEE_ACCELERATION` 40000. Joints trailed their targets by up to
  267 ticks at 1600 and 642 at 2400. No false catch. Servos read 32 to 38 C.
  Chasing it with `b` made it give up and hold the cone high, twice.
- 25 seconds of play with nobody reaching set off no dodge.
- **On the 30th dodge at 2400 ticks/s all four servos stopped answering in the
  middle of the flee**, so the arm dropped where it was. The driver board still
  echoed the Nucleo, so the servos had lost power: the supply cut out under the
  load, or a plug came out. Which is not known. They stayed silent until the
  power was restored by hand; all six then answered again.

After that `FLEE_SPEED` and the accelerations went back to the first version's
values (2000 ticks/s, 20000 ticks/s^2), the game began printing the supply
voltage and slowing down if it sags, and the view from a place is now taken
only once the joints have stopped moving. With those changes, two more runs:

- 34 dodges set off with `b`, up to one every 0.9 seconds, and about 40 seconds
  of play with nobody reaching, which set off none. No fault, no false catch.
- Joints trailed their targets by at most 463 ticks (720 allowed at that speed).
- The supply read 11.9 V at rest and never lower than 11.5 V, so the slow-down
  for a sagging supply never came on. What the supply does at 2400 ticks/s was
  not measured.
- With the view taken after the joints stop, it matched the readings that
  followed to within a few millimetres (before, it could be 35 mm out).
- Servos read 32 to 36 C, apart from one reading of 42 C that fell straight back.
- Chasing it with `b` made it give up and hold the cone high, once.

Later that day the control loop was moved onto the timer interrupt:

- At start-up the timer gave 10 interrupts in 0.2 s, as it should, and nothing
  answered on the Nucleo's I2C bus, as expected.
- **On the first start the stop switch tripped 0.65 s into unfolding, with
  nobody at the button.** The arm folded and released, as it should. Why is not
  known. The stop interrupt was then given its 40 microsecond test, and a count
  of the edges that fail it.
- Two more runs, 6 and 26 dodges set off with `b`: no stop, and no short edge
  counted either, so the trip was not explained. Joints trailed their targets
  by at most 382 ticks, the supply never read lower than 11.4 V, and the servos
  read 32 to 36 C apart from one reading of 64 C that fell straight back.
- `k` in the middle of a game stopped it at once; the arm was folded and
  released 2.2 s later.
- A press of the stop button itself, 8 s into a game, did the same: stopped at
  once, folded and released 2.1 s later.

Not tried: a person reaching for the cone in this version, being caught, a
radio dropout, warm motors, a sagging supply and a normally-closed kill switch.

## Wired ice-cream game

### Sensor placement

The sensor stays on the breadboard, lying flat and looking straight up, under
the spot where the cone is held out. Nothing needs measuring: on start the arm
unfolds and the firmware learns what the view looks like with the cone in
place. After that, anything that appears lower than the cone is a hand.

### How it dodges

The sensor is read as four quadrants, about eleven full looks a second.

- Any hand under the cone makes it rise; the higher the hand, the harder it runs.
- A hand on one side of the sensor swings the cone to the other side.
- A hand on the customer's side, or straight underneath, makes it pull back too.
- Pushes build up while the hand is in view, so the cone keeps running. When
  the hand leaves, it waits, then drifts back out to tease.
- Pinned at the end of its sideways travel, it swings to the other side.

Limits of one fixed sensor: it only sees a cone about 27 degrees wide above the
breadboard, and only hands lower than the cone. A hand coming in level with
the cone or from outside that view is not seen.

All dodges are offsets from the wave demo's raised pose, in `ice_cream/config.h`.

### First run

1. Flash, open the console, leave the arm folded. It prints the four quadrant
   distances in mm.
2. Press the blue button. The arm unfolds, spends one second learning the empty
   view (keep hands away), then plays. Blue LED = arm powered.
3. Reach in from one side. If the cone swings **toward** your hand, flip
   `SIDE_SIGN` in `config.h`. If it pulls back only when your hand is on the
   arm's side of the sensor, flip `BACK_SIGN`.
4. Press the button again to fold and release.

If a move looks wrong or too big, change `SIDE_TICKS`, `UP_TICKS`, `BACK_TICKS`
in `config.h`. Speeds and distances are there too.

## Safety behaviour (all programs that move the arm)

- Only goal position and torque are written, to servos 1-4. Wrist roll and the
  gripper are left limp; nothing is written to servo EEPROM.
- Commands are clamped inside the limits read from the servos.
- Every 20 ms one joint is checked for tracking and, in rotation, temperature
  (65 C). On a fault, lost servo link or lost sensor, the arm folds to rest
  before its motors are released. Red LED = fault; the console says why.
- The wireless game treats a joint that cannot follow as a caught cone, not a
  fault: it stops pulling instead of folding. How far behind counts depends on
  how fast the arm was told to go.
- If the servos lose power the arm drops where it is. Nothing in the firmware
  can prevent that.
- A joint counts as too hot when two readings in a row, 0.4 s apart, are at or
  over the limit. Single readings were seen to jump and fall straight back
  (from 32 C to 38, 39 and 59 C, and once to 65 C or more) while the arm was
  dodging.
- If the Nucleo is reset while the arm is powered, the ice-cream programs take
  over on start-up and fold it. **This moves the arm as soon as it boots.**
- When no servo answers, the console prints a wiring diagnosis every second.

## Layout

| Path | Purpose |
|---|---|
| `common/board.c` | Clock, pins, console, I2C, servo serial port and the timer interrupt |
| `common/scan.c`, `vl53l1x.c` | Sweeping the sensor over zones; sensor driver (register values from ST's Ultra Lite Driver) |
| `common/servo.c`, `feetech.c` | Servo bus transactions, health checks, link diagnosis; packet format |
| `common/wireless.c` | Distance readings from the ESP32 receiver; kill switch interrupt |
| `ice_cream_wireless/tease.c` | One distance reading -> where the cone should be: offering, fleeing, taunting, hiding, giving up, being caught |
| `ice_cream_wireless/main.c`, `config.h` | State machine; every tunable |
| `ice_cream/evade.c` | Wired game: hand position -> where the cone should be |
| `ice_cream/slew.c` | Smooth, speed-limited motion toward a moving target |
| `ice_cream/main.c`, `config.h` | Wired game: state machine; every tunable |
| `tap_test/` | Tap test: arm model (`kinematics.c`), hand finder (`hand.c`), state machine |
| `tests/` | Mac-side checks of the hardware-independent parts |
| `tools/urdf_fk.py` | Derives the tap test's arm constants from the SO-101 URDF |
| `vendor/` | ST startup code, linker script, CMSIS headers and the HAL files used, copied unmodified from the STM32CubeL4 package; licences alongside. Also used by `experiments/tof_check/` |
