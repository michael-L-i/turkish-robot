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
firmware/          Controller code, only if custom firmware becomes necessary
experiments/       Small standalone experiments and future sensor checks
tests/             Host-side protocol and motion checks
logs/              Ignored local run output
```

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
