"""Watch the VL53L1X sensor-check firmware from the Mac.

    uv run python experiments/tof_check/watch.py                 # until Ctrl-C
    uv run python experiments/tof_check/watch.py --seconds 10    # then summarise

Read-only: it listens to the Nucleo's ST-Link serial port and sends nothing.
It never opens the arm's servo adapter.
"""

import argparse
import sys
import time
import tomllib
from pathlib import Path

import serial
from serial.tools import list_ports

CONFIG = Path(__file__).resolve().parents[2] / "config" / "tof_sensor.toml"
STATUS = {
    0: "valid", 1: "noisy", 2: "weak signal", 4: "out of range", 7: "wrapped",
    255: "no result",
}


def find_port(vid: int, pid: int) -> str:
    matches = [p.device for p in list_ports.comports() if (p.vid, p.pid) == (vid, pid)]
    if not matches:
        raise SystemExit("Nucleo not found: plug its ST-Link USB port into the Mac.")
    if len(matches) > 1:
        raise SystemExit(f"Several ST-Link boards found {matches}; choose one with --port.")
    return matches[0]


def main() -> int:
    config = tomllib.loads(CONFIG.read_text())
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", help="serial device; default: find the ST-Link by USB id")
    parser.add_argument("--seconds", type=float, help="stop after this long (default: Ctrl-C)")
    parser.add_argument("--near-mm", type=int, default=config["near_mm"],
                        help="closer than this counts as detected (default: %(default)s)")
    args = parser.parse_args()

    port = args.port or find_port(config["usb_vid"], config["usb_pid"])
    print(f"Listening on {port} at {config['baud']} baud; detection threshold {args.near_mm} mm.")
    readings, valid, detected, errors = [], 0, 0, []
    started = time.monotonic()
    try:
        with serial.Serial(port, config["baud"], timeout=0.5) as link:
            while args.seconds is None or time.monotonic() - started < args.seconds:
                line = link.readline().decode("ascii", "replace").strip()
                if not line:
                    continue
                if not line.startswith("D,"):
                    print(line)
                    if line.startswith("E,"):
                        errors.append(line[2:])
                    continue
                try:
                    _, _, mm, status, signal, ambient = (int(x) if i else x
                                                         for i, x in enumerate(line.split(",")))
                except ValueError:
                    continue  # a line cut off by joining mid-stream
                ok = status == 0
                near = ok and mm < args.near_mm
                readings.append(mm)
                valid += ok
                detected += near
                bar = "#" * min(40, mm // 25) if ok else ""
                flag = "DETECTED" if near else "        "
                print(f"{mm:5d} mm  {STATUS.get(status, f'status {status}'):12s} "
                      f"signal {signal:6d}  ambient {ambient:5d}  {flag} {bar}")
    except KeyboardInterrupt:
        print()
    except serial.SerialException as error:
        raise SystemExit(f"Serial port problem: {error}")

    elapsed = time.monotonic() - started
    if not readings:
        print("No distance readings received." + (f" Last error: {errors[-1]}" if errors else
              " If nothing printed at all, press the Nucleo's black reset button."))
        return 1
    good = [mm for mm in readings if mm]  # informational only
    print(f"\n{len(readings)} readings in {elapsed:.1f} s ({len(readings) / elapsed:.1f}/s), "
          f"{valid} valid, {detected} closer than {args.near_mm} mm; "
          f"range {min(good, default=0)}-{max(readings)} mm.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
