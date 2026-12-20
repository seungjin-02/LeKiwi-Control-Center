"""Entrypoint and deployment checks with mocked I/O; no real hardware access."""

import contextlib
from pathlib import Path, PurePosixPath
import io
import sys
import tempfile
import unittest
from unittest.mock import MagicMock, patch
from types import SimpleNamespace, ModuleType

from lekiwi_control_center import cli, preflight, install_pi
from lekiwi_control_center.motion import ARM, BASE
from lekiwi_control_center.joint_jog import sync_read_recovering
from lekiwi_control_center.wheels import lerobot_body_to_wheel_raw

ARGS = ["--host", "192.168.42.1", "--serial", "/dev/ttyACM0", "--robot-id", "sample_robot"]


class CliTests(unittest.TestCase):
    def invoke(self, *args):
        with (
            patch.object(sys, "argv", ["lekiwi-center", *args]),
            contextlib.redirect_stdout(io.StringIO()),
            contextlib.redirect_stderr(io.StringIO()),
        ):
            cli.main()

    def test_cli_requires_explicit_hardware_configuration(self):
        with patch.object(cli, "Pi") as pi, patch.object(cli, "serve") as serve:
            with self.assertRaises(SystemExit):
                self.invoke()
            pi.assert_not_called()
            serve.assert_not_called()

    def test_invalid_cli_arguments(self):
        for args in (["--probe"], ["--serial", "/dev/ttyACM0"], ["--host", "0.0.0.0"]):
            with patch.object(cli, "Pi") as pi, self.assertRaises(SystemExit):
                self.invoke(*args)
            pi.assert_not_called()

    def test_live_preflight_failure_never_opens_hardware(self):
        with (
            patch.object(preflight, "check", return_value=False),
            patch.object(cli, "Pi") as pi,
            self.assertRaises(SystemExit) as error,
        ):
            self.invoke(*ARGS)
        self.assertEqual(error.exception.code, 75)
        pi.assert_not_called()

    def test_probe_disconnects_even_on_diagnostics_failure(self):
        with (
            patch.object(preflight, "check", return_value=True),
            patch.object(cli, "Pi") as pi,
            patch.object(cli, "Controller") as controller,
        ):
            controller.return_value.health.scan.side_effect = RuntimeError("injected read error")
            with self.assertRaises(RuntimeError):
                self.invoke(*ARGS, "--probe")
            pi.return_value.bus.disconnect.assert_called_once_with(disable_torque=False)

    def test_successful_probe_returns_without_server(self):
        with (
            patch.object(preflight, "check", return_value=True),
            patch.object(cli, "Pi") as pi,
            patch.object(cli, "Controller") as controller,
            patch.object(cli, "serve") as server,
        ):
            controller.return_value.health.sample = {"torque": [0] * 9}
            self.invoke(*ARGS, "--probe")
            server.assert_not_called()
            pi.return_value.bus.disconnect.assert_called_once_with(disable_torque=False)


class PreflightTests(unittest.TestCase):
    def test_preflight_success_and_occupied_port(self):
        with (
            tempfile.TemporaryDirectory() as directory,
            contextlib.ExitStack() as stack,
            contextlib.redirect_stdout(io.StringIO()),
        ):
            root = Path(directory)
            path = root / ".cache/huggingface/lerobot/calibration/robots/lekiwi/sample_robot.json"
            path.parent.mkdir(parents=True)
            path.write_text("{}")
            stack.enter_context(patch.object(preflight.Path, "home", return_value=root))
            stack.enter_context(patch.object(preflight.Path, "is_char_device", return_value=True))
            stack.enter_context(
                patch.object(preflight.Path, "resolve", return_value=PurePosixPath("/dev/ttyACM0"))
            )
            stack.enter_context(patch.object(preflight.os, "access", return_value=True))
            stack.enter_context(
                patch.object(preflight.os, "geteuid", return_value=1000, create=True)
            )
            stack.enter_context(patch.object(preflight.sys, "platform", "linux"))
            stack.enter_context(
                patch.object(
                    preflight.subprocess,
                    "check_output",
                    return_value=b'[{"addr_info":[{"local":"192.168.42.1"}]}]',
                )
            )
            stack.enter_context(
                patch.object(
                    preflight.subprocess,
                    "run",
                    return_value=SimpleNamespace(returncode=1, stdout=b"", stderr=b""),
                )
            )
            records = {k: SimpleNamespace(id=i) for i, k in enumerate(ARM + BASE, 1)}
            stack.enter_context(
                patch.object(
                    preflight.importlib,
                    "import_module",
                    return_value=SimpleNamespace(load_calibration_file=lambda _: records),
                )
            )
            stack.enter_context(
                patch.object(
                    preflight,
                    "version",
                    side_effect=lambda name: {"lerobot": "0.6.0", "websockets": "17.4"}[name],
                )
            )
            available = stack.enter_context(
                patch.object(preflight, "port_available", return_value=True)
            )
            self.assertTrue(
                preflight.check("192.168.42.1", 8080, "/dev/ttyACM0", "sample_robot", "wlan0")
            )
            available.side_effect = OSError("port occupied")
            self.assertFalse(
                preflight.check("192.168.42.1", 8080, "/dev/ttyACM0", "sample_robot", "wlan0")
            )

    def test_systemd_preview_does_not_install(self):
        pwd = ModuleType("pwd")
        pwd.getpwuid = lambda _: SimpleNamespace(pw_name="robot")
        with (
            patch.object(sys, "argv", ["install_pi", *ARGS]),
            patch.object(sys, "platform", "linux"),
            patch.dict(sys.modules, {"pwd": pwd}),
            patch.object(install_pi.os, "getuid", return_value=1000, create=True),
            patch.object(install_pi, "render", return_value="unit"),
            patch.object(install_pi.subprocess, "run") as run,
            contextlib.redirect_stdout(io.StringIO()),
        ):
            install_pi.main()
            run.assert_not_called()


class MotionHelperTests(unittest.TestCase):
    def test_port_recovery_retries_once(self):
        bus = MagicMock()
        bus.port_handler.is_using = True
        bus.sync_read.side_effect = [RuntimeError("port busy"), {"sample": 2048}]
        self.assertEqual(sync_read_recovering(bus, ["sample"], False), {"sample": 2048})
        self.assertFalse(bus.port_handler.is_using)
        self.assertEqual(bus.sync_read.call_count, 2)

    def test_wheel_signs_and_saturation(self):
        self.assertEqual(lerobot_body_to_wheel_raw(0, 0, 0), {7: 0, 8: 0, 9: 0})
        clockwise = lerobot_body_to_wheel_raw(0, 0, -60)
        opposite = lerobot_body_to_wheel_raw(0, 0, 60)
        self.assertEqual(clockwise, {key: -value for key, value in opposite.items()})
        self.assertEqual(len(set(clockwise.values())), 1)
        saturated = lerobot_body_to_wheel_raw(4, 2, 90, max_raw=3000)
        self.assertEqual(max(abs(v) for v in saturated.values()), 3000)


if __name__ == "__main__":
    unittest.main()
