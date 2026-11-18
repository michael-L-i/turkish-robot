# Nucleo firmware

Runs the SO-101 from the NUCLEO-L4R5ZI-P with no Mac in the loop. Two programs
share the hardware code in `common/`:

| Program | What it does | Status |
|---|---|---|
| `ice_cream/` | Holds the cone out and dodges any hand that reaches for it | Built and unit-tested; not yet run on the arm |
| `tap_test/` | Touches a hand held over a table-mounted sensor | Ran once; the arm reached the wrong way, so its arm model is unverified |

```sh
make -C firmware test             # both programs' logic checks, on the Mac
make -C firmware flash            # build and program the ice-cream game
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

## Ice-cream game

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

## Safety behaviour (both programs)

- Only goal position and torque are written, to servos 1-4. Wrist roll and the
  gripper are left limp; nothing is written to servo EEPROM.
- Commands are clamped inside the limits read from the servos.
- Every 20 ms one joint is checked for tracking and, in rotation, temperature
  (65 C). On a fault, lost servo link or lost sensor, the arm folds to rest
  before its motors are released. Red LED = fault; the console says why.
- If the Nucleo is reset while the arm is powered, the ice-cream program takes
  over on start-up and folds it. **This moves the arm as soon as it boots.**
- When no servo answers, the console prints a wiring diagnosis every second.

## Layout

| Path | Purpose |
|---|---|
| `common/board.c` | Clock, pins, console, I2C and servo serial port |
| `common/scan.c`, `vl53l1x.c` | Sweeping the sensor over zones; sensor driver (register values from ST's Ultra Lite Driver) |
| `common/servo.c`, `feetech.c` | Servo bus transactions, health checks, link diagnosis; packet format |
| `ice_cream/evade.c` | Hand position -> where the cone should be |
| `ice_cream/slew.c` | Smooth, speed-limited motion toward a moving target |
| `ice_cream/main.c`, `config.h` | State machine; every tunable |
| `tap_test/` | Tap test: arm model (`kinematics.c`), hand finder (`hand.c`), state machine |
| `tests/` | Mac-side checks of the hardware-independent parts |
| `tools/urdf_fk.py` | Derives the tap test's arm constants from the SO-101 URDF |
| `vendor/` | ST startup code, linker script, CMSIS headers and the HAL files used, copied unmodified from the STM32CubeL4 package; licences alongside. Also used by `experiments/tof_check/` |
