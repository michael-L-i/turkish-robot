"""Small CLI for local hardware bring-up."""

import argparse
import json
import sys
import time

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
