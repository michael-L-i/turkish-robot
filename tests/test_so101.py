import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from unittest.mock import Mock

import scservo_sdk as sdk

from turkish_robot.so101 import SO101Bus, load_config, wave


class FakeBus:
    def __init__(self, jammed=False):
        self.position = 2000
        self.jammed = jammed
        self.registers = {40: 0, 42: 2000, 44: 7, 46: 0, 60: 0, 63: 30}
        self.writes = []

    def read(self, motor, address, size=2):
        return self.position if address == 56 else self.registers[address]

    def write(self, motor, address, value, size=2):
        self.writes.append((motor, address, value, size))
        self.registers[address] = value
        if address == 42 and not self.jammed:
            self.position = value


class WaveTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.before = [{"id": 5, "mode": 0, "torque": 0, "moving": 0,
                        "position": 2000, "min": 0, "max": 4095,
                        "temperature_c": 30, "voltage_tenths": 116,
                        "speed": 0, "goal_time": 7}]
        self.clock = 0

    def sleep(self, seconds):
        self.clock += seconds

    def run_wave(self, bus):
        with tempfile.TemporaryDirectory() as directory:
            with patch("turkish_robot.so101.time.monotonic", side_effect=lambda: self.clock), \
                    patch("turkish_robot.so101.time.sleep", side_effect=self.sleep):
                return wave(bus, self.config, self.before, Path(directory) / "wave.json")

    def test_wave_stays_bounded_and_restores_registers(self):
        bus = FakeBus()
        report = self.run_wave(bus)
        self.assertTrue(report["completed"])
        self.assertGreater(max(row["position"] for row in report["samples"]), 2100)
        self.assertLess(min(row["position"] for row in report["samples"]), 1900)
        self.assertTrue(all(1886 <= row["position"] <= 2114 for row in report["samples"]))
        self.assertTrue(all(motor == 5 for motor, *_ in bus.writes))
        self.assertEqual(bus.position, 2000)
        self.assertEqual([bus.registers[address] for address in (40, 46, 44)], [0, 0, 7])
        self.assertLess(next(i for i, item in enumerate(bus.writes) if item[1] == 42),
                        next(i for i, item in enumerate(bus.writes) if item[1] == 40))

    def test_jam_aborts_and_restores_torque(self):
        bus = FakeBus(jammed=True)
        with self.assertRaisesRegex(RuntimeError, "tracking"):
            self.run_wave(bus)
        self.assertLess(self.clock, 2)
        self.assertEqual(bus.registers[40], 0)
        self.assertEqual(bus.registers[46], 0)

    def test_limits_reject_before_any_writes(self):
        bus = FakeBus()
        self.before[0]["max"] = 2010
        with self.assertRaisesRegex(RuntimeError, "range"):
            self.run_wave(bus)
        self.assertEqual(bus.writes, [])

    def test_temperature_rise_stops_motion_and_restores_torque(self):
        bus = FakeBus()
        bus.registers[63] = 65
        with self.assertRaisesRegex(RuntimeError, "temperature=65.*limit 65"):
            self.run_wave(bus)
        self.assertEqual(bus.registers[40], 0)
        self.assertEqual(bus.registers[46], 0)

    def test_temperature_below_new_cutoff_completes(self):
        bus = FakeBus()
        bus.registers[63] = 64
        self.before[0]["temperature_c"] = 57
        self.assertTrue(self.run_wave(bus)["completed"])

    def test_hot_preflight_does_not_write(self):
        bus = FakeBus()
        self.before[0]["temperature_c"] = 65
        with self.assertRaisesRegex(RuntimeError, "preflight.*temperature=65"):
            self.run_wave(bus)
        self.assertEqual(bus.writes, [])

    def test_configured_temperature_limit_is_used(self):
        self.config["wave"]["temperature_limit_c"] = 60
        bus = FakeBus()
        bus.registers[63] = 60
        with self.assertRaisesRegex(RuntimeError, "temperature=60.*limit 60"):
            self.run_wave(bus)
        self.assertEqual(bus.registers[40], 0)

    def test_cutoff_cannot_exceed_stored_servo_limit(self):
        self.config["wave"]["temperature_limit_c"] = 70
        bus = FakeBus()
        with self.assertRaisesRegex(ValueError, "Temperature cutoff"):
            self.run_wave(bus)
        self.assertEqual(bus.writes, [])

    def test_other_joints_and_eeprom_cannot_be_written(self):
        bus = object.__new__(SO101Bus)
        for motor, address, size in [(2, 42, 2), (5, 9, 2), (5, 31, 2), (5, 40, 2)]:
            with self.assertRaises(ValueError):
                bus.write(motor, address, 0, size)

    def test_sync_write_addresses_only_the_wrist(self):
        bus = object.__new__(SO101Bus)
        bus.port = Mock()
        bus.packet = Mock()
        bus.packet.syncWriteTxOnly.return_value = sdk.COMM_SUCCESS
        with patch("turkish_robot.so101.time.sleep"):
            bus.write(5, 42, 2000)
        bus.packet.syncWriteTxOnly.assert_called_once_with(bus.port, 42, 2, [5, 208, 7], 3)

    def test_corrupt_reply_retries_but_exhausted_replies_fail(self):
        bus = object.__new__(SO101Bus)
        bus.port = Mock()
        bus.packet = Mock()
        read = Mock(side_effect=[(0, sdk.COMM_RX_CORRUPT, 0), (42, sdk.COMM_SUCCESS, 0)])
        with patch("turkish_robot.so101.time.sleep"):
            self.assertEqual(bus.transact(read, 5, 56), (42, sdk.COMM_SUCCESS, 0))
            self.assertEqual(read.call_count, 2)
            failed = Mock(return_value=(0, sdk.COMM_RX_TIMEOUT, 0))
            with self.assertRaises(RuntimeError):
                bus.transact(failed, 5, 56)
            self.assertEqual(failed.call_count, 3)


if __name__ == "__main__":
    unittest.main()
