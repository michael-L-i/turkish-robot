# Time-of-flight sensor check

Answers one question: does the VL53L1X see something in front of it? It is
sensor-only. Nothing here talks to the arm, and it is separate from the tap
firmware in `firmware/`.

## Wiring (NUCLEO-L4R5ZI-P)

| Sensor | Nucleo |
|---|---|
| VIN | 3V3 |
| GND | GND |
| SDA | D14 |
| SCL | D15 |

## Run

```sh
make -C experiments/tof_check flash                        # build and program the Nucleo
uv run python experiments/tof_check/watch.py               # live readings, Ctrl-C to stop
uv run python experiments/tof_check/watch.py --seconds 10  # timed run with a summary
```

`watch.py` only listens to the Nucleo's USB serial port. A valid reading closer
than `near_mm` in `config/tof_sensor.toml` (300 mm) prints `DETECTED`; the
Nucleo's blue LED shows the same thing without the Mac. The red LED means the
sensor is not answering.

## Reading the errors

The firmware retries every second, so fix the wiring and watch the message change.

| Message | Meaning |
|---|---|
| `no sensor board seen on D14 or D15` | Sensor unpowered, or both signal wires misplaced |
| `SDA looks connected but SCL does not` (or the reverse) | That one wire is loose or in the wrong hole |
| `both lines look connected but nothing answers` | SDA and SCL are probably swapped |
| `... is held low` | Short to ground or a miswired power pin |

"Connected" means the firmware saw the breakout's pull-up resistor on that line.

## Files

- `firmware/main.c`: bare-metal firmware (I2C scan, sensor start-up, streaming)
- `Makefile`: builds with STM32CubeIDE's compiler, reusing `firmware/vendor`
- `watch.py`: Mac-side viewer
