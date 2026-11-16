# Turkish Robot

Local Mac robot bring-up, starting with one wave and expanding to sensors later.

## Quick start

```sh
uv sync --locked
uv run robot ports
uv run robot ports --json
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

Status: USB serial detected; robot/controller model and motion protocol pending.
No movement commands or firmware uploads have been sent. A serial USB adapter
identifies the connection chip, not the robot attached to it. The wave will use
the robot's documented interface after the controller and motion limits are known.

See [hardware notes](docs/hardware.md) for the current connection inventory.
