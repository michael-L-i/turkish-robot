"""Small CLI for local hardware bring-up."""

import argparse
import json
import sys
import time
from pathlib import Path

import serial

from .transport import connect, ports


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    discover = commands.add_parser("ports", help="List serial ports without opening them")
    discover.add_argument("--json", action="store_true")
    listen = commands.add_parser("listen", help="Receive serial data without transmitting commands")
    listen.add_argument("--port", required=True)
    listen.add_argument("--baud", type=int, default=115200)
    listen.add_argument("--seconds", type=float, default=5)
    for name in ("status", "wave"):
        command = commands.add_parser(name, help="Read SO-101 servo status" if name == "status" else "Run three small wrist waves")
        command.add_argument("--port", help="Defaults to the configured USB serial number")
        command.add_argument("--config", type=Path)
        if name == "wave":
            command.add_argument("--dry-run", action="store_true", help="Read status and show the wave settings without motion writes")
    args = parser.parse_args()

    if args.command == "ports":
        devices = [{"port": item.device, "description": item.description,
                    "vid": f"{item.vid:04x}" if item.vid is not None else None,
                    "pid": f"{item.pid:04x}" if item.pid is not None else None,
                    "serial_number": item.serial_number} for item in ports()]
        if args.json:
            print(json.dumps(devices, indent=2))
        else:
            for item in devices:
                print(f"{item['port']}  {item['description']}  "
                      f"USB={item['vid']}:{item['pid']}  serial={item['serial_number']}")
            if not devices:
                print("No serial ports found.")
        return 0

    if args.command in ("status", "wave"):
        from .so101 import DEFAULT_CONFIG, SO101Bus, load_config, select_port, wave
        bus = None
        try:
            config = load_config(args.config or DEFAULT_CONFIG)
            bus = SO101Bus(select_port(config, args.port), config["baud"])
            before = bus.status(config)
            if args.command == "status":
                print(json.dumps(before, indent=2))
            elif args.dry_run:
                print(json.dumps({"status": before, "wave": config["wave"], "motion_writes": False}, indent=2))
            else:
                stamp = time.strftime("%Y%m%d-%H%M%S")
                log_path = Path("logs") / f"wave-{stamp}.json"
                print("Starting three gentle wrist waves (±10°). Keep the wrist clear.", flush=True)
                report = wave(bus, config, before, log_path)
                print(f"Wave completed={report['completed']}; telemetry: {log_path}")
            return 0
        except (OSError, RuntimeError, ValueError, KeyError) as error:
            print(f"SO-101 command failed: {error}", file=sys.stderr)
            return 1
        except KeyboardInterrupt:
            print("\nWave interrupted; wrist cleanup attempted.", file=sys.stderr)
            return 130
        finally:
            if bus is not None:
                bus.close()

    if args.baud <= 0 or not 0 < args.seconds <= 60:
        parser.error("baud must be positive and seconds must be between 0 and 60")
    try:
        count = 0
        with connect(args.port, args.baud) as connection:
            print(f"Listening on {args.port} at {args.baud} baud for {args.seconds:g}s; no command bytes sent.")
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline:
                chunk = connection.read(min(connection.in_waiting or 1, 4096))
                if chunk:
                    count += len(chunk)
                    print(f"RX {chunk.hex(' ')} | {chunk!r}", flush=True)
        print(f"Received {count} bytes. Silence alone does not indicate a fault.")
    except (OSError, serial.SerialException) as error:
        print(f"Serial connection failed: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\nStopped listening.")
        return 130
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
