import json
import unittest
import numpy as np
from lekiwi_control_center.controller import Controller, clock
from lekiwi_control_center.motion import next_pose, LOW, HIGH
from lekiwi_control_center.device import Demo


class Checks(unittest.TestCase):
    def setUp(self):
        self.c = Controller(Demo())
        self.c.owner = object()

    def test_timeout(self):
        self.c.command(dict(op="mode", mode="drive"))
        self.c.command(dict(op="move", mode="drive", axes=[1, 0, 0, 0, 0, 0]))
        self.c.tick()
        self.assertTrue(any(self.c.device.wheels.values()))
        self.c.motion_time = clock() - 0.26
        self.c.tick()
        self.assertFalse(any(self.c.device.wheels.values()))

    def test_release(self):
        self.c.command(dict(op="mode", mode="drive"))
        self.c.last = clock() - 2
        self.c.tick()
        self.assertIsNone(self.c.owner)
        self.assertFalse(self.c.base_on)

    def test_calibration_lock(self):
        self.c.command(dict(op="start"))
        self.c.command(dict(op="pose", joints=[0, 0, 0, 0, 0, 50]))
        for mode in ["drive", "joint", "eef"]:
            with self.assertRaises(ValueError):
                self.c.command(dict(op="mode", mode=mode, layout="joint-pads-locked"))
        self.c.command(dict(op="middle"))
        json.dumps(self.c.state(), allow_nan=False)
        self.c.release()
        self.assertFalse(self.c.stage)
        self.assertIsNone(self.c.device.ranges)

    def test_arm_hold(self):
        self.c.device.calibrated = True
        self.c.command(dict(op="mode", mode="joint"))
        self.c.release()
        self.assertTrue(self.c.arm_on)
        with self.assertRaises(ValueError):
            self.c.command(dict(op="start"))

    def test_invalid_axes(self):
        self.c.device.calibrated = True
        self.c.command(dict(op="mode", mode="joint"))
        for value in [1.2, float("nan"), True, "4"]:
            with self.assertRaises(ValueError):
                self.c.command(dict(op="move", mode="joint", axes=[value] * 6))

    def test_bound(self):
        with self.assertRaises(ValueError):
            next_pose(HIGH, "joint", [1] * 6, 0.02, LOW, HIGH)

    def test_demo_pose_and_gate(self):
        with self.assertRaises(ValueError):
            self.c.command(dict(op="mode", mode="eef", layout="joint-pads-locked"))
        self.c.command(dict(op="start"))
        with self.assertRaises(ValueError):
            self.c.command(dict(op="middle"))
        self.c.command(dict(op="pose", joints=[1, 0, 0, 0, 0, 50]))
        self.c.command(dict(op="middle"))
        self.assertEqual(self.c.state()["ranges"]["arm_shoulder_pan"]["center"], 1)
        self.c.command(dict(op="pose", joints=LOW.tolist()))
        with self.assertRaises(ValueError):
            self.c.command(dict(op="finish"))
        self.c.command(dict(op="pose", joints=HIGH.tolist()))
        self.assertTrue(all(self.c.measured()))
        self.c.command(dict(op="finish"))
        self.c.command(dict(op="mode", mode="eef", layout="joint-pads-locked"))
        self.assertTrue(self.c.arm_on)
        self.c.command(dict(op="mode", mode="drive"))
        self.c.command(dict(op="move", mode="drive", axes=[1, 0, 0, 0, 0, 0]))
        self.c.tick_time -= 0.02
        self.c.tick()
        self.assertGreater(self.c.state()["simulation"]["pose"][0], 0)

    def test_arm_pad_joint_directions(self):
        q = self.c.device.read()
        for axis in np.eye(6)[:4]:
            for sign in [-1, 1]:
                target = next_pose(q, "eef", axis * sign, 0.02, LOW, HIGH)
                np.testing.assert_allclose(target - q, axis * sign * 0.36, atol=1e-9)

    def test_demo_speed_levels(self):
        from unittest.mock import patch

        for mode, axis, expected in [("drive", 0, 600), ("joint", 0, 108), ("eef", 2, 108)]:
            for fraction in (0.1, 0.5, 1):
                with self.subTest(mode=mode, fraction=fraction):
                    c = Controller(Demo())
                    c.owner = object()
                    c.device.calibrated = True
                    c.command(dict(op="mode", mode=mode, layout="joint-pads-locked"))
                    axes = [0] * 6
                    axes[axis] = fraction
                    c.command(dict(op="move", mode=mode, axes=axes, layout="joint-pads-locked"))
                    start = c.device.read()
                    for _ in range(10):
                        with patch(
                            "lekiwi_control_center.controller.clock",
                            return_value=c.tick_time + 0.02,
                        ):
                            c.tick()
                    end = c.device.read()
                    distance = {
                        "drive": c.device.pose[0] * 1000,
                        "joint": end[0] - start[0],
                        "eef": end[2] - start[2],
                    }[mode]
                    self.assertAlmostEqual(distance, expected * fraction * 0.2, delta=0.3)

    def test_slider_stops_at_target(self):
        from unittest.mock import patch

        self.c.device.calibrated = True
        self.c.command(dict(op="mode", mode="joint"))
        self.c.command(dict(op="move", mode="joint", axes=[1, 0, 0, 0, 0, 0], targets=[1.5]))
        for _ in range(5):
            with patch(
                "lekiwi_control_center.controller.clock", return_value=self.c.tick_time + 0.02
            ):
                self.c.tick()
        self.assertAlmostEqual(self.c.device.read()[0], 1.5)

    def test_live_pose_rejected(self):
        self.c.command(dict(op="start"))
        self.c.device.live = True
        with self.assertRaises(ValueError):
            self.c.command(dict(op="pose", joints=[1] * 6))

    def test_gripper(self):
        q = self.c.device.read()
        target = next_pose(q, "eef", [0, 0, 0, 0, 0, 1], 0.02, LOW, HIGH)
        self.assertGreater(target[5], q[5])
        np.testing.assert_allclose(target[:5], q[:5])

    def test_demo_automatic_return_uses_calibration_pose(self):
        from unittest.mock import patch

        self.c.device.calibrated = True
        initial = self.c.device.calibration_center.copy()
        self.c.device.move(initial + np.array([5, -6, 4, -3, 2, -4]))
        self.c.command(dict(op="mode", mode="eef", layout="joint-pads-locked"))
        self.c.command(dict(op="return_pose", mode="eef", speed=100))
        for _ in range(120):
            now = self.c.tick_time + 0.02
            with patch("lekiwi_control_center.controller.clock", return_value=now):
                self.c.last = now
                self.c.tick()
            if not self.c.returning:
                break
        self.assertTrue(self.c.at_initial_pose())
        self.assertFalse(self.c.returning)
        np.testing.assert_allclose(self.c.device.read()[:5], initial[:5], atol=0.3)
        self.assertEqual(self.c.device.read()[5], initial[5] - 4)


if __name__ == "__main__":
    unittest.main()
