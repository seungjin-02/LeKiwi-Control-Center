"""Calibration workflow against an in-memory bus; no device connection."""

from dataclasses import dataclass, asdict
from contextlib import nullcontext
import importlib.util
import json
from pathlib import Path
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

from lekiwi_control_center.device import Pi
from lekiwi_control_center.motion import ARM, BASE
from lekiwi_control_center.controller import Controller


@dataclass
class Record:
    id: int
    drive_mode: int
    homing_offset: int
    range_min: int
    range_max: int


def load_helper():
    motors = ModuleType("lerobot.motors")
    motors.MotorCalibration = Record
    feetech = ModuleType("lerobot.motors.feetech")
    feetech.FeetechMotorsBus = object
    feetech.OperatingMode = SimpleNamespace(POSITION=SimpleNamespace(value=0))
    draccus = ModuleType("draccus")
    draccus.config_type = lambda _format: nullcontext()
    draccus.dump = lambda values, output, indent: json.dump(
        {k: asdict(v) for k, v in values.items()}, output, indent=indent
    )
    modules = {
        "fcntl": ModuleType("fcntl"),
        "termios": ModuleType("termios"),
        "draccus": draccus,
        "lerobot": ModuleType("lerobot"),
        "lerobot.motors": motors,
        "lerobot.motors.feetech": feetech,
    }
    spec = importlib.util.spec_from_file_location(
        "lekiwi_control_center.calibration",
        Path(__file__).parents[1] / "src/lekiwi_control_center/calibration.py",
    )
    helper = importlib.util.module_from_spec(spec)
    with patch.dict("sys.modules", {**modules, spec.name: helper}):
        spec.loader.exec_module(helper)
    return helper


class MemoryBus:
    protocol_version = 0

    def __init__(self):
        self.motors = {name: SimpleNamespace(id=i) for i, name in enumerate(ARM + BASE, 1)}
        self.records = {
            name: Record(motor.id, 0, 0, 0, 4095) for name, motor in self.motors.items()
        }
        self.current = dict.fromkeys(ARM, 2047)
        self.calls = []
        self.calibration = self.records.copy()

    def sync_read(self, register, names, normalize=False):
        self.calls.append(("read", register, tuple(names)))
        if register == "Torque_Enable":
            return dict.fromkeys(names, 0)
        return {k: self.current[k] for k in names}

    def disable_torque(self, names):
        self.calls.append(("disable", tuple(names)))

    def write(self, register, name, value):
        self.calls.append(("write", register, name, value))

    def read_calibration(self):
        return self.records.copy()

    def write_calibration(self, records):
        self.records = records.copy()
        self.calls.append(("calibration", records.copy()))

    def set_half_turn_homings(self, names):
        self.calls.append(("homing", tuple(names)))
        return {k: 10 + i for i, k in enumerate(names)}


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.device = Pi.__new__(Pi)
        self.device.cal = load_helper()
        self.device.bus = self.bus = MemoryBus()
        self.device.path = Path(self.directory.name) / "robot.json"
        self.device.restore = self.device.path.with_suffix(".restore")
        # Exercise the real filesystem transaction with a synthetic motor model.
        self.device.cal.save_calibration_file(
            self.device.path, {k: asdict(v) for k, v in self.bus.records.items()}
        )
        self.controller = Controller(self.device)
        self.controller.owner = object()

    def command(self, op):
        self.controller.command({"op": op})

    def begin(self):
        self.command("start")
        self.assertEqual(self.controller.stage, "center")
        self.command("middle")
        self.assertEqual(self.controller.stage, "range_ready")
        self.assertTrue(self.device.restore.exists())
        self.command("ranges_start")
        self.assertEqual(self.controller.stage, "range")

    def test_stages_five_axes_and_exact_calibration(self):
        self.begin()
        for value in (1500, 2600):
            self.bus.current.update(dict.fromkeys(ARM, value))
            self.device.calibration("sample")
        self.assertTrue(all(self.controller.measured()))
        self.command("finish")
        self.assertTrue(self.device.calibrated)
        self.assertFalse(self.device.restore.exists())
        for i, name in enumerate(ARM + BASE, 1):
            full = name in BASE or name == ARM[4]
            expected = Record(
                i, 0, 0 if name in BASE else i + 9, 0 if full else 1500, 4095 if full else 2600
            )
            self.assertEqual(self.bus.records[name], expected)
            self.assertEqual(
                self.device.cal.load_calibration_file(self.device.path)[name], expected
            )
        for call in self.bus.calls:
            if call[0] in ("disable", "homing") or call[:2] == ("read", "Present_Position"):
                self.assertEqual(call[-1], tuple(ARM))
            if call[0] == "write":
                self.assertIn(call[2], ARM)

    def test_cancel_restores_and_does_not_save(self):
        before = self.bus.records.copy()
        bytes_before = self.device.path.read_bytes()
        self.begin()
        self.bus.records[ARM[0]] = Record(1, 0, 50, 120, 3000)
        self.command("cancel")
        self.assertEqual(self.bus.records, before)
        self.assertEqual(self.device.path.read_bytes(), bytes_before)
        self.assertFalse(self.device.restore.exists())

    def test_incomplete_ranges_are_rejected(self):
        self.begin()
        with self.assertRaises(ValueError):
            self.command("finish")
        self.assertEqual(self.controller.stage, "range")
        self.assertTrue(self.device.restore.exists())

    def test_failed_readback_keeps_recovery_marker(self):
        self.begin()
        for value in (1500, 2600):
            self.bus.current.update(dict.fromkeys(ARM, value))
            self.device.calibration("sample")
        original = self.bus.write_calibration

        def mismatch(records):
            original(records)
            self.bus.records[ARM[0]] = Record(1, 0, 80, 120, 3000)

        self.bus.write_calibration = mismatch
        with self.assertRaises(RuntimeError):
            self.command("finish")
        self.assertTrue(self.device.restore.exists())
        self.assertFalse(self.device.calibrated)
        self.controller.fail(RuntimeError("readback"))
        self.assertTrue(self.device.restore.exists())

    def test_failed_atomic_replace_preserves_previous_file(self):
        previous = self.device.path.read_bytes()
        records = {k: asdict(v) for k, v in self.bus.records.items()}
        records[ARM[0]]["range_min"] = 100
        with patch.object(
            self.device.cal.os, "replace", side_effect=OSError("injected replace failure")
        ) as replace:
            with self.assertRaises(OSError):
                self.device.cal.save_calibration_file(self.device.path, records)
            replace.assert_called_once()
        self.assertEqual(self.device.path.read_bytes(), previous)
        self.assertFalse(list(self.device.path.parent.glob("*.tmp")))
        backups = list(self.device.path.parent.glob("robot.json.bak-*"))
        self.assertTrue(backups)
        self.assertEqual(backups[0].read_bytes(), previous)

    def test_failed_calibration_save_rolls_back_motor_records(self):
        before = self.bus.records.copy()
        contents = self.device.path.read_bytes()
        self.begin()
        for value in (1500, 2600):
            self.bus.current.update(dict.fromkeys(ARM, value))
            self.device.calibration("sample")
        with patch.object(
            self.device.cal, "save_calibration_file", side_effect=OSError("injected disk failure")
        ):
            with self.assertRaises(OSError):
                self.command("finish")
        self.assertEqual(self.bus.records, before)
        self.assertEqual(self.device.path.read_bytes(), contents)
        self.assertTrue(self.device.restore.exists())
        self.assertFalse(self.device.calibrated)

    def test_directory_sync_failure_retains_marker_when_file_differs(self):
        self.begin()
        for value in (1500, 2600):
            self.bus.current.update(dict.fromkeys(ARM, value))
            self.device.calibration("sample")
        old_hardware = self.bus.records.copy()
        with patch.object(
            self.device.cal, "_fsync_directory", side_effect=OSError("directory sync")
        ):
            with self.assertRaises(OSError) as failure:
                self.command("finish")
        self.assertEqual(self.bus.records, old_hardware)
        self.assertTrue(self.device.restore.exists())
        self.controller.fail(failure.exception)
        self.assertTrue(self.device.restore.exists())
        self.assertTrue(self.controller.fault)
        self.assertFalse(self.device.calibrated)
        self.assertIn("보정 복구 필요", self.controller.error)

    def test_cancel_readback_mismatch_retains_recovery_marker(self):
        self.begin()
        original = self.bus.write_calibration

        def mismatch(records):
            original(records)
            self.bus.records[ARM[0]] = Record(1, 0, 0, 120, 3000)

        self.bus.write_calibration = mismatch
        with self.assertRaises(RuntimeError):
            self.command("cancel")
        self.assertTrue(self.device.restore.exists())
        self.assertFalse(self.device.calibrated)


if __name__ == "__main__":
    unittest.main()
