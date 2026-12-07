# Turkish Robot

Local Mac robot bring-up, starting with one wave and expanding to sensors later.

## Quick start

```sh
uv sync --locked
uv run robot ports
uv run robot ports --json
uv run robot status
uv run robot wave --dry-run
uv run robot wave
```

To receive data at a known baud rate without sending application commands:

```sh
uv run robot listen --port /dev/cu.usbmodem5AAF2637681 --baud 115200 --seconds 5
```

The USB name may change after reconnecting; use `robot ports` to find it again.
Opening a serial port can briefly change reset/boot lines on some hardware, even
with DTR/RTS disabled. `ports` only enumerates devices and does not open them.

## Layout

```text
src/turkish_robot/  Host CLI, serial transport, and future robot adapters
config/            Hardware profiles and calibrated motion limits
docs/              Wiring, protocol references, and bring-up observations
firmware/          Nucleo firmware: the ice-cream game and the earlier tap test
experiments/       Small standalone experiments and future sensor checks
tests/             Host-side protocol and motion checks
logs/              Ignored local run output
```

## Full-arm wave demo (isolated)

```sh
uv run python experiments/full_arm_wave.py --dry-run   # status only
uv run python experiments/full_arm_wave.py             # unfold, wave, fold back, release
```

Start with the arm folded in its rest pose, torque off, and space around it.
The script raises shoulder, elbow, and wrist flex, opens the gripper, waves four
times with wrist flex and shoulder pan, then folds back before releasing torque
(also on Ctrl-C or an error, so the arm is never dropped while extended). Wrist
roll (ID 5) is not driven. Completed on hardware on November 16 at about 11.9 V;
telemetry is in `logs/full-arm-wave-*.json`.

It is a standalone experiment: it reuses only the serial/read plumbing from
`turkish_robot.so101`, and the guarded wrist-only `robot wave` is unchanged.

## Adding sensors

Keep each new device a self-contained script in `experiments/` until it works,
with its port or address in its own file under `config/`. Promote it into
`src/turkish_robot/` (one module per device, like `so101.py`) only when a robot
behavior needs to read it. `robot ports` and `robot listen` identify a new
serial device without sending it anything.

### Time-of-flight sensor check

`experiments/tof_check/` tests the VL53L1X on the Nucleo by itself, with no arm
involved: see [its README](experiments/tof_check/README.md).

## Ice-cream game on the Nucleo

`firmware/` runs the arm from the NUCLEO-L4R5ZI-P with no Mac involved. The
game holds a cone out, never in one place for long, and whips it away from a
reaching hand. `ice_cream_wireless` plays it with the wireless distance sensor
on the arm's hand; `ice_cream` is the earlier version for a wired sensor on the
breadboard. Wiring and the first-run steps are in
[the firmware README](firmware/README.md) and
[the wireless sensor notes](docs/wireless-distance-sensor.md).

```sh
make -C firmware test                                      # logic checks on the Mac
make -C firmware APP=ice_cream_wireless KILL=bench flash   # build and program the wireless game
```

While the Seeed board's jumper cap is off for Nucleo control, the Mac commands
above (`robot status`, `robot wave`, the wave demo) cannot reach the arm.

## First movement

**Hardware history:** a small wrist movement was verified on November 15, but the
full wave stopped at the original 55°C software cutoff. The configurable cutoff
is now 65°C. On November 16, communication was restored to all six servos at about
5 V. The subsequent wave stopped on tracking error: the wrist stayed at 1420 ticks
while load increased. Torque was restored to off. Wrist clearance and the physical
servo voltage label need checking before another attempt.
See [the first-motion record](docs/first-motion.json) and [hardware notes](docs/hardware.md).

The connected arm is an SO-101 with six Feetech STS3215 servos, IDs 1–6,
communicating at 1,000,000 baud. `config/so101.toml` selects the USB adapter by
serial number, so a changed device path does not require changing the code.

`uv run robot status` reads servo model, position, limits, voltage, temperature,
and torque state. `uv run robot wave --dry-run` reads status and displays the
configured motion without writing motion registers.

`uv run robot wave` performs three gentle wrist-roll waves, ±10° around the
current wrist angle, over 15 seconds. Keep the wrist and gripper clear. This is
an isolated wrist test from the current pose; the shoulder and elbow stay at rest.
The adapter permits motion writes only to motor 5 and never writes calibration,
IDs, firmware, or EEPROM. Position feedback checks tracking, range, temperature,
load, and torque throughout the motion. Serial transactions retry up to three
times after a lost/corrupt reply. Each attempt is logged under `logs/`.

The host temperature cutoff is `wave.temperature_limit_c` in `config/so101.toml`
(default 65°C), applied both before motion and throughout the wave. It stops at
or above that value; the servo's stored 70°C protection setting is unchanged.

The wrist returns to its starting angle on success. Its original torque, speed,
and goal-time settings are restored after the run. Ctrl-C attempts cleanup. A
USB or power loss can prevent cleanup; if communication fails, inspect the wrist
before rerunning. Existing holding torque on other joints is never changed.

## Verification

```sh
uv run python -m unittest discover -s tests -v
```

Tests cover bounded motion, restoring settings, stopping on a simulated jam,
rejecting out-of-range motion, blocking writes to other joints/EEPROM, and
bounded serial retries. Hardware observations are in [hardware notes](docs/hardware.md).
