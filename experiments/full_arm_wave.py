"""Isolated demo: unfold the SO-101 from its rest pose, wave, fold back, release.

Standalone on purpose: it only borrows the serial/read plumbing from
turkish_robot.so101 and does not change the guarded wrist-only `robot wave`.
Run from the repo root with the arm folded in its rest pose and torque off:

    uv run python experiments/full_arm_wave.py [--dry-run]

Only volatile registers are written (torque 40, goal position 42). Wrist roll
(ID 5) is left alone: it overheated and stalled in earlier bring-up.
"""

import argparse
import json
import math
import time
from pathlib import Path

from turkish_robot.so101 import ROOT, SO101Bus, load_config, select_port

PAN, LIFT, ELBOW, WRIST, GRIPPER = 1, 2, 3, 4, 6
# Offsets in encoder ticks (4096/rev) from the folded rest pose to the raised pose.
RAISE = {PAN: 0, LIFT: 900, ELBOW: -1400, WRIST: 900, GRIPPER: 600}
WAVE = {WRIST: 260, PAN: 130}        # wave amplitude around the raised pose
WAVE_CYCLES, WAVE_PERIOD = 4, 1.1    # seconds per wave
RAISE_SECONDS, LOWER_SECONDS = 3.0, 3.5
MAX_LAG_TICKS = 400                  # abort if a joint falls this far behind its goal
MAX_TEMPERATURE_C = 65


def sync_write(bus, address, size, values):
    data = [byte for motor, value in values.items() for byte in (motor, *value.to_bytes(size, "little"))]
    time.sleep(0.005)
    bus.check(0, bus.packet.syncWriteTxOnly(bus.port, address, size, data, len(data)), 0)


def run(bus, status, log):
    rows = {row["id"]: row for row in status if row["id"] in RAISE}
    for row in rows.values():
        if row["mode"] != 0 or row["torque"] != 0 or row["temperature_c"] >= MAX_TEMPERATURE_C - 10:
            raise RuntimeError(f"{row['joint']} is not at rest, torque-off and cool: {row}")
    clamp = lambda m, v: max(rows[m]["min"] + 5, min(rows[m]["max"] - 5, round(v)))
    rest = {m: clamp(m, rows[m]["position"]) for m in rows}
    up = {m: clamp(m, rest[m] + RAISE[m]) for m in rows}
    goal = dict(rest)
    start = time.monotonic()
    turn = 0

    def command(target):
        nonlocal turn
        goal.update(target)
        sync_write(bus, 42, 2, goal)
        motor = list(rows)[turn % len(rows)]   # one feedback read per tick keeps the loop fast
        turn += 1
        position = bus.read(motor, 56)
        sample = {"t": round(time.monotonic() - start, 3), "id": motor, "goal": goal[motor], "position": position}
        if turn % 11 == 0:   # coprime with the joint count, so every joint gets sampled
            sample["temperature_c"] = bus.read(motor, 63, 1)
            sample["load"] = bus.read(motor, 60) & 0x3FF
        log["samples"].append(sample)
        return motor, position, sample.get("temperature_c", 0)

    def glide(a, b, seconds, guarded=True):
        began = time.monotonic()
        while True:
            s = min((time.monotonic() - began) / seconds, 1)
            ease = (1 - math.cos(math.pi * s)) / 2
            motor, position, temperature = command({m: round(a[m] + (b[m] - a[m]) * ease) for m in a})
            if guarded and (abs(position - goal[motor]) > MAX_LAG_TICKS or temperature >= MAX_TEMPERATURE_C):
                raise RuntimeError(f"Servo {motor} stopped the demo: position={position}, "
                                   f"goal={goal[motor]}, temperature={temperature}C")
            if s >= 1:
                return

    sync_write(bus, 42, 2, goal)                      # goal = current pose before torque comes on
    sync_write(bus, 40, 1, {m: 1 for m in rows})
    try:
        glide(rest, up, RAISE_SECONDS)
        began = time.monotonic()
        while (elapsed := time.monotonic() - began) < WAVE_CYCLES * WAVE_PERIOD:
            swing = math.sin(2 * math.pi * elapsed / WAVE_PERIOD)
            motor, position, temperature = command({m: clamp(m, up[m] + a * swing) for m, a in WAVE.items()})
            if abs(position - goal[motor]) > MAX_LAG_TICKS or temperature >= MAX_TEMPERATURE_C:
                raise RuntimeError(f"Servo {motor} stopped the wave: position={position}, goal={goal[motor]}")
        log["completed"] = True
    except BaseException as error:
        log["error"] = str(error) or type(error).__name__
        raise
    finally:
        # Never drop an extended arm: always fold back to rest before releasing torque.
        try:
            glide(dict(goal), rest, LOWER_SECONDS, guarded=False)
            time.sleep(0.6)
        finally:
            sync_write(bus, 40, 1, {m: 0 for m in rows})


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port")
    parser.add_argument("--dry-run", action="store_true", help="read status only; no motion writes")
    args = parser.parse_args()
    config = load_config()
    bus = SO101Bus(select_port(config, args.port), config["baud"])
    log = {"started": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "completed": False, "samples": []}
    path = ROOT / "logs" / f"full-arm-wave-{time.strftime('%Y%m%d-%H%M%S')}.json"
    try:
        log["before"] = bus.status(config)
        if args.dry_run:
            print(json.dumps({"status": log["before"], "raise_offsets": RAISE, "motion_writes": False}, indent=2))
            return
        print("Unfolding, waving, folding back. Keep clear of the arm.", flush=True)
        try:
            run(bus, log["before"], log)
        finally:
            try:
                log["after"] = bus.status(config)
            finally:
                path.write_text(json.dumps(log, indent=1) + "\n")
                print(f"completed={log['completed']} error={log.get('error')} log={path}")
    finally:
        bus.close()


if __name__ == "__main__":
    main()
