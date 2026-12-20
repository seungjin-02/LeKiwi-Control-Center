"""No hardware, sudo or network changes."""

import json
import socket
import sys
import unittest
from unittest.mock import MagicMock, patch
from types import SimpleNamespace

from lekiwi_control_center.device import Demo
from lekiwi_control_center.controller import Controller
from lekiwi_control_center.health import MOTORS
from lekiwi_control_center.preflight import validate, port_available


class Deployment(unittest.TestCase):
    def setUp(self):
        self.bus = MagicMock()
        self.device = SimpleNamespace(live=True, bus=self.bus, calibrated=False, ranges=None)
        self.c = Controller(self.device)
        self.c.owner = object()

    def test_preflight_rejects_active_listener(self):
        with socket.socket() as listener:
            listener.bind(("127.0.0.1", 0))
            listener.listen(1)
            port = listener.getsockname()[1]
            with self.assertRaises(OSError):
                port_available("127.0.0.1", port)

    @unittest.skipUnless(sys.platform == "linux", "Linux socket restart behavior")
    def test_preflight_reuses_time_wait(self):
        with socket.socket() as listener:
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind(("127.0.0.1", 0))
            listener.listen(1)
            port = listener.getsockname()[1]
            with socket.create_connection(("127.0.0.1", port)) as client:
                connection, _ = listener.accept()
                connection.close()
                client.recv(1)
        self.assertTrue(port_available("127.0.0.1", port))

    def test_systemd_module_entrypoint(self):
        from lekiwi_control_center.install_pi import render

        unit = render(
            "robot",
            "/opt/robot/bin/python",
            "/opt/center",
            "192.168.42.1",
            8080,
            "/dev/serial/by-id/usb-123",
            "sample_robot",
            "wlan0",
        )
        self.assertIn("ExecStart=/opt/robot/bin/python -B -m lekiwi_control_center", unit)
        self.assertIn("! /usr/bin/fuser /dev/serial/by-id/usb-123", unit)
        self.assertIn("User=robot", unit)

    def test_valid(self):
        validate("192.168.42.1", 8080, "/dev/serial/by-id/usb-123", "kiwi_01", "wlan0")

    def test_bad_config(self):
        for i, bad in enumerate(["0.0.0.0", 80, "/dev/null", "../bad", "wlan0;id"]):
            config = ["192.168.42.1", 8080, "/dev/ttyUSB0", "test", "wlan0"]
            config[i] = bad
            with self.assertRaises(ValueError):
                validate(*config)

    def test_idle_only(self):
        for mode, stage in [("drive", ""), ("joint", ""), ("idle", "range")]:
            self.c.mode, self.c.stage = mode, stage
            with self.assertRaises(ValueError):
                self.c.command(dict(op="inspect"))
        self.assertFalse(self.bus.mock_calls)

    def test_read_only_and_cooldown(self):
        self.bus.sync_read.side_effect = [dict.fromkeys(MOTORS, v) for v in (0, 118, 40)]
        with (
            patch("lekiwi_control_center.controller.clock", return_value=10),
            patch("lekiwi_control_center.health.time.monotonic", return_value=10),
        ):
            self.c.command(dict(op="inspect"))
            self.c.command(dict(op="inspect"))
        self.assertEqual(self.bus.sync_read.call_count, 3)
        self.assertTrue(all(c[0] == "sync_read" for c in self.bus.mock_calls))
        sample = self.c.state()["health"]["sample"]
        self.assertEqual((sample["voltage"], sample["hottest"]), (11.8, 40))
        json.dumps(self.c.state())

    def test_sensor_unavailable(self):
        self.bus.sync_read.side_effect = [dict.fromkeys(MOTORS, 0), TimeoutError, TimeoutError]
        self.c.command(dict(op="inspect"))
        self.assertIsNone(self.c.health.sample["voltage"])
        self.assertIsNone(self.c.health.sample["hottest"])

    def test_partial_disconnect(self):
        self.bus.sync_read.side_effect = TimeoutError
        self.bus.read.side_effect = [0] * 7 + [TimeoutError, 0]
        with self.assertRaises(RuntimeError) as ctx:
            self.c.command(dict(op="inspect"))
        self.c.fail(ctx.exception)
        self.assertEqual(self.c.health.sample["torque"], [0] * 7 + [None, 0])
        self.c.command(dict(op="mode", mode="drive"))
        self.assertTrue(self.c.fault)
        self.assertFalse(self.c.base_on)
        self.assertFalse(self.bus.write.called)

    def test_torque_mismatch(self):
        self.bus.sync_read.return_value = dict.fromkeys(MOTORS, 1)
        with self.assertRaises(RuntimeError):
            self.c.command(dict(op="inspect"))

    def test_fake_fault_rejected_live(self):
        with self.assertRaises(ValueError):
            self.c.command(dict(op="simulate"))
        self.assertFalse(self.c.health.missing)

    def test_demo_recovery(self):
        c = Controller(Demo())
        c.command(dict(op="simulate"))
        for cmd in [dict(op="mode", mode="drive"), dict(op="start")]:
            with self.assertRaises(ValueError):
                c.command(cmd)
        c.command(dict(op="simulate"))
        self.assertFalse(c.health.missing)
        self.assertEqual(c.mode, "idle")
        self.assertFalse(c.base_on)

    def test_base_stop_write_failure_still_disables(self):
        self.c.base_on = True
        self.device.drive = MagicMock(side_effect=TimeoutError)
        self.device.disable = MagicMock()
        self.c.fail(TimeoutError())
        self.device.disable.assert_called_once()
        self.assertFalse(self.c.base_on)
        self.assertTrue(self.c.fault)

    def test_events_bounded(self):
        for i in range(100):
            self.c.health.note(str(i))
        self.assertEqual(len(self.c.health.events), 12)
        self.assertTrue(self.c.health.events[0].endswith("99"))
