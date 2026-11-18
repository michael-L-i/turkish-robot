"""Minimal SO-101 adapter using Feetech's SDK, without firmware changes."""

import json
import math
import time
import tomllib
from datetime import datetime, timezone
from pathlib import Path

import scservo_sdk as sdk

from .transport import connect, ports

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = ROOT / "config/so101.toml"


def load_config(path: Path = DEFAULT_CONFIG) -> dict:
    with path.open("rb") as file:
        return tomllib.load(file)


def select_port(config: dict, override: str | None) -> str:
    if override:
        return override
    matches = [item.device for item in ports() if item.serial_number == config["usb_serial"]]
    if len(matches) != 1:
        raise RuntimeError("Expected one configured SO-101 USB adapter. Run robot ports or supply --port.")
    return matches[0]


class SO101Bus:
    def __init__(self, port: str, baud: int = 1_000_000):
        self.port = sdk.PortHandler(port)
        self.port.ser = connect(port, baud)
        self.port.ser.timeout = 0
        self.port.ser.reset_input_buffer()
        self.port.is_open = True
        self.port.baudrate = baud
        self.port.tx_time_per_byte = 10_000 / baud
        self.packet = sdk.PacketHandler(0)

    def close(self):
        self.port.closePort()

    def check(self, motor: int, result: int, error: int):
        if result != sdk.COMM_SUCCESS or error:
            raise RuntimeError(f"Servo {motor}: {self.packet.getTxRxResult(result)}; device error={error}")

    def transact(self, method, motor, *args):
        # Recover a lost/corrupt USB reply before issuing the next request.
        # All writes exposed by this adapter are idempotent register assignments.
        for attempt in range(3):
            # Give USB serial buffering time to settle between exchanges.
            time.sleep(0.02 if attempt == 0 else 0.05)
            self.port.ser.reset_input_buffer()
            result = method(self.port, motor, *args)
            communication, error = result[-2:]
            if communication == sdk.COMM_SUCCESS or error:
                self.check(motor, communication, error)
                return result
        self.check(motor, communication, error)

    def read(self, motor: int, address: int, size: int = 2) -> int:
        method = self.packet.read2ByteTxRx if size == 2 else self.packet.read1ByteTxRx
        value, _, _ = self.transact(method, motor, address)
        return value

    def write(self, motor: int, address: int, value: int, size: int = 2):
        # Only volatile motion registers, only wrist roll. Never write EEPROM.
        if motor != 5 or (address, size) not in {(40, 1), (42, 2), (44, 2), (46, 2)}:
            raise ValueError("First-move adapter permits only wrist-roll motion registers")
        # Use the same no-ack sync-write path as robot-control loops, with only
        # this motor included. Feedback reads still validate device status.
        data = [motor, *value.to_bytes(size, "little")]
        time.sleep(0.02)
        self.port.ser.reset_input_buffer()
        result = self.packet.syncWriteTxOnly(self.port, address, size, data, len(data))
        self.check(motor, result, 0)

    def status(self, config: dict) -> list[dict]:
        rows = []
        for motor, name in enumerate(config["joint_names"], start=1):
            model, _, _ = self.transact(self.packet.ping, motor)
            if model != config["model_number"]:
                raise RuntimeError(f"Servo {motor}: expected model {config['model_number']}, got {model}")
            row = {"id": motor, "joint": name, "model": model}
            for field, address, size in [
                ("position", 56, 2), ("torque", 40, 1), ("min", 9, 2),
                ("max", 11, 2), ("mode", 33, 1), ("voltage_tenths", 62, 1),
                ("temperature_c", 63, 1), ("goal", 42, 2), ("speed", 46, 2),
                ("goal_time", 44, 2), ("moving", 66, 1),
            ]:
                row[field] = self.read(motor, address, size)
            rows.append(row)
        return rows


def wave(bus: SO101Bus, config: dict, before: list[dict], log_path: Path) -> dict:
    options = config["wave"]
    motor = options["motor_id"]
    amplitude = round(options["amplitude_degrees"] * 4096 / 360)
    cycles, period, hz = options["cycles"], options["period_seconds"], options["update_hz"]
    speed = options["speed_ticks_per_second"]
    temperature_limit = options["temperature_limit_c"]
    if not 0 < temperature_limit < 70:
        raise ValueError("Temperature cutoff must be below the servo's stored 70°C limit")
    if (motor != 5 or not 1 <= amplitude <= 171 or not 1 <= cycles <= 3
            or not 5 <= period <= 10 or not 10 <= hz <= 30 or not 1 <= speed <= 200
            or 2 * math.pi * amplitude / period > speed):
        raise ValueError("Wave must use wrist roll, amplitude <=15 degrees, <=3 slow cycles, speed <=200 ticks/s")
    wrist = next(row for row in before if row["id"] == motor)
    if wrist["mode"] != 0 or wrist["torque"] not in (0, 1) or wrist["moving"]:
        raise RuntimeError("Wrist must be stationary in position mode with normal torque state")
    center = bus.read(motor, 56)
    if abs(center - wrist["position"]) > 10:
        raise RuntimeError("Wrist moved during preflight; rerun when stationary")
    if not (0 <= wrist["min"] <= center - amplitude - 16
            and center + amplitude + 16 <= wrist["max"] <= 4095):
        raise RuntimeError("Insufficient wrist range for the bounded wave")
    if wrist["temperature_c"] >= temperature_limit or wrist["voltage_tenths"] == 0:
        raise RuntimeError(f"Wrist preflight failed: temperature={wrist['temperature_c']}°C "
                           f"(limit {temperature_limit}°C), voltage={wrist['voltage_tenths'] / 10:g}V")
    report = {"timestamp": datetime.now(timezone.utc).isoformat(), "before": before,
              "center": center, "amplitude_ticks": amplitude,
              "temperature_limit_c": temperature_limit, "samples": [], "completed": False}
    # Make the log writable before touching motion registers.
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_path.write_text(json.dumps(report, indent=2) + "\n")
    modified = False
    try:
        modified = True
        bus.write(motor, 46, speed)
        bus.write(motor, 44, 0)
        bus.write(motor, 42, center)  # Eliminate a stale goal BEFORE enabling torque.
        bus.write(motor, 40, 1, 1)
        start = time.monotonic()
        duration = cycles * period
        while True:
            elapsed = min(time.monotonic() - start, duration)
            target = round(center + amplitude * math.sin(2 * math.pi * elapsed / period))
            bus.write(motor, 42, target)
            position = bus.read(motor, 56)
            load_raw = bus.read(motor, 60)
            load = load_raw & 0x3FF
            temperature = bus.read(motor, 63, 1)
            torque = bus.read(motor, 40, 1)
            report["samples"].append({"t": round(elapsed, 3), "target": target,
                                      "position": position, "load": load, "temperature_c": temperature,
                                      "torque": torque})
            if abs(position - target) > 60 or not center - amplitude - 20 <= position <= center + amplitude + 20:
                raise RuntimeError("Wrist tracking error exceeded the first-move limit")
            if load > 500 or temperature >= temperature_limit or torque != 1:
                raise RuntimeError(f"Wrist health check stopped motion: load={load}/1000, "
                                   f"temperature={temperature}°C (limit {temperature_limit}°C), torque={torque}")
            if elapsed >= duration:
                break
            time.sleep(1 / hz)
        deadline = time.monotonic() + 2
        while abs(bus.read(motor, 56) - center) > 12:
            if time.monotonic() > deadline:
                raise RuntimeError("Wrist did not return to its starting angle")
            time.sleep(0.05)
        report["completed"] = True
    except BaseException as error:
        report["error"] = str(error) or type(error).__name__
        raise
    finally:
        if modified:
            # Try each cleanup even if another fails; don't release the rest of the arm.
            cleanup_errors = []
            for action in [lambda: bus.write(motor, 42, bus.read(motor, 56)),
                           lambda: bus.write(motor, 40, wrist["torque"], 1),
                           lambda: bus.write(motor, 46, wrist["speed"]),
                           lambda: bus.write(motor, 44, wrist["goal_time"])]:
                try:
                    action()
                except Exception as error:
                    cleanup_errors.append(str(error))
            if cleanup_errors:
                report["cleanup_errors"] = cleanup_errors
                report["completed"] = False
        log_path.write_text(json.dumps(report, indent=2) + "\n")
        if report.get("cleanup_errors"):
            raise RuntimeError(f"Wrist cleanup failed; inspect the arm: {report['cleanup_errors']}")
    return report
