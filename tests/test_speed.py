"""Exercise the Pi adapter with in-memory registers, never open a serial port."""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from lekiwi_control_center.device import Pi, calibration_center_from_records
from lekiwi_control_center.motion import ARM, BASE, HIGH, LOW
from lekiwi_control_center.joint_jog import jog_lead
from reference_jog import jog_step
from lekiwi_control_center.controller import Controller


class Bus:
    def __init__(self):
        self.writes = []
        self.velocity = {}
        self.torque = False
        self.pos = dict.fromkeys(ARM, 2048)
        self.raw_goal = {}
        self.drop = False
        self.stalled = False
        self.feedback = dict(zip(ARM, [0.0, -25.0, 30.0, 15.0, 0.0, 55.0]))

    def write(self, name, motor, value, **kwargs):
        self.writes.append((name, {motor: value}))
        if name == "Goal_Position":
            self.raw_goal[motor] = value

    def sync_write(self, name, values, *, normalize=True):
        self.writes.append((name, values.copy()))
        if name == "Goal_Velocity":
            self.velocity.update(values)
            if self.drop:
                self.velocity[ARM[2]] = 0
                self.drop = False
        if name == "Goal_Position" and not self.stalled:
            if normalize:
                self.feedback.update(values)
            else:
                self.pos.update(values)

    def sync_read(self, name, motors, *, normalize, num_retry=0):
        if name == "Torque_Limit":
            return dict.fromkeys(motors, 1000)
        if name == "Torque_Enable":
            return dict.fromkeys(motors, int(self.torque))
        if name == "Goal_Velocity":
            return self.velocity.copy()
        if name == "Goal_Position":
            return {k: self.raw_goal[k] for k in motors}
        if name == "Present_Position":
            return {k: (self.feedback if normalize else self.pos)[k] for k in motors}
        raise AssertionError(name)

    def enable_torque(self, group):
        self.torque = True

    def disable_torque(self, group):
        self.torque = False


class SpeedTests(unittest.TestCase):
    def setUp(self):
        device = Pi.__new__(Pi)
        self.bus = device.bus = Bus()
        device.cal = SimpleNamespace(
            OperatingMode=SimpleNamespace(POSITION=SimpleNamespace(value=0))
        )
        device.verify = lambda: None
        device.calibrated = True
        device.calibration_center = np.array([0.0, -25.0, 30.0, 15.0, 0.0, 55.0])
        device.low, device.high = LOW, HIGH
        self.c = Controller(device)
        self.c.owner = object()

    def tick(self):
        with patch("lekiwi_control_center.controller.clock", return_value=self.c.tick_time + 0.04):
            self.c.tick()

    def test_speed_and_displacement(self):
        for mode in ("joint", "eef"):
            for speed in (10, 50, 100):
                with self.subTest(mode=mode, speed=speed):
                    self.c.command(
                        dict(op="mode", mode=mode, speed=speed, layout="joint-pads-locked")
                    )
                    self.assertEqual(self.bus.velocity, dict.fromkeys(ARM, speed * 10))
                    self.assertEqual(self.c.state()["armRaw"], speed * 10)
                    axes = [1, 0, 0, 0, 0, 0] if mode == "joint" else [0, 0, 1, 0, 0, 0]
                    start = self.c.goal.copy()
                    self.c.command(
                        dict(
                            op="move", mode=mode, axes=axes, speed=speed, layout="joint-pads-locked"
                        )
                    )
                    self.tick()
                    lead = jog_lead(speed * 10)
                    if mode == "joint":
                        self.assertAlmostEqual(self.c.goal[0] - start[0], lead)
                        self.assertEqual(set(self.bus.writes[-1][1]), {ARM[0]})
                    else:
                        self.assertAlmostEqual(self.c.goal[2] - start[2], lead)
                        self.assertEqual(set(self.bus.writes[-1][1]), {ARM[2]})
        for _, values in self.bus.writes:
            self.assertFalse(set(BASE).intersection(values))

    def test_change_while_held(self):
        self.c.command(dict(op="mode", mode="joint", speed=100))
        for speed in (100, 10, 10):
            self.c.command(dict(op="move", mode="joint", axes=[1, 0, 0, 0, 0, 0], speed=speed))
            before = self.c.goal.copy()
            self.tick()
            self.assertAlmostEqual(self.c.goal[0] - before[0], jog_lead(speed * 10))
        writes = [v for k, v in self.bus.writes if k == "Goal_Velocity"]
        self.assertEqual(writes, [dict.fromkeys(ARM, 1000), dict.fromkeys(ARM, 100)])

    def test_invalid(self):
        for speed in (True, 0, 9, 101, 35.5, "100"):
            with self.assertRaises(ValueError):
                self.c.command(dict(op="mode", mode="joint", speed=speed))
        self.assertFalse(self.bus.writes)

    def test_failure_before_torque(self):
        self.bus.drop = True
        with self.assertRaises(RuntimeError):
            self.c.command(dict(op="mode", mode="joint", speed=50))
        self.assertFalse(self.bus.torque)
        self.assertIsNone(self.c.device.velocity)

    def test_partial_write(self):
        self.c.command(dict(op="mode", mode="joint", speed=35))
        self.c.command(dict(op="move", mode="joint", speed=35, axes=[1, 0, 0, 0, 0, 0]))
        self.bus.drop = True
        with self.assertRaises(RuntimeError):
            self.c.command(dict(op="speed", speed=80))
        self.assertEqual(self.bus.velocity, dict.fromkeys(ARM, 350))
        self.assertFalse(any(self.c.axes))
        self.assertEqual(self.c.state()["armRaw"], 350)

    def test_gripper_limit(self):
        self.c.command(dict(op="mode", mode="joint", speed=100))
        self.c.command(dict(op="move", mode="joint", speed=100, axes=[0, 0, 0, 0, 0, 1]))
        self.tick()
        self.assertEqual(set(self.bus.writes[-1][1]), {ARM[5]})
        self.assertAlmostEqual(self.bus.feedback[ARM[5]], 55 + jog_lead(1000))

    def test_vendor_joint_jog_parity(self):
        for speed in (100, 200, 300, 1000):
            for i in (0, 1, 2, 3, 5):
                for sign in (-1, 1):
                    with self.subTest(speed=speed, motor=i, sign=sign):
                        self.setUp()
                        self.c.command(dict(op="mode", mode="joint", speed=speed // 10))
                        reference = Bus()
                        jog_step(
                            reference,
                            ARM,
                            {ARM[i]: sign},
                            jog_lead(speed),
                            dict(zip(ARM, zip(LOW, HIGH))),
                        )
                        axes = [0] * 6
                        axes[i] = sign
                        self.c.command(dict(op="move", mode="joint", axes=axes, speed=speed // 10))
                        self.tick()
                        self.assertEqual(self.bus.writes[-1], reference.writes[-1])

    def test_vendor_setup_and_partial_stop(self):
        self.c.command(dict(op="mode", mode="joint", speed=30))
        for i in ARM:
            for name, value in [
                ("P_Coefficient", 16),
                ("I_Coefficient", 0),
                ("D_Coefficient", 32),
                ("Goal_Position", 2048),
            ]:
                self.assertIn((name, {i: value}), self.bus.writes)
        self.c.command(dict(op="move", mode="joint", axes=[1, 0, 0, 0, 0, 0], speed=30))
        self.tick()
        self.c.command(dict(op="stop"))
        self.assertEqual(set(self.bus.writes[-1][1]), {ARM[0]})
        self.assertFalse(self.c.active)

    def test_stalled_joint_stops_without_accumulating(self):
        self.c.command(dict(op="mode", mode="joint", speed=30))
        self.bus.stalled = True
        self.c.command(dict(op="move", mode="joint", axes=[0, -1, 0, 0, 0, 0], speed=30))
        initial = self.c.tick_time
        for i in range(16):
            now = initial + 0.04 * (i + 1)
            self.c.last = self.c.motion_time = now
            with patch("lekiwi_control_center.controller.clock", return_value=now):
                self.c.tick()
        self.assertIn("추종 지연", self.c.error)
        self.assertFalse(any(self.c.axes))
        goals = [
            v[ARM[1]] for k, v in self.bus.writes if k == "Goal_Position" and set(v) == {ARM[1]}
        ]
        self.assertAlmostEqual(goals[-1], -25)
        self.assertAlmostEqual(min(goals), -25 - jog_lead(300))

    def test_drive_with_no_calibration(self):
        self.c.device.calibrated = False
        self.c.device.drive = lambda *args: None
        self.c.device.enable = lambda group: self.assertEqual(group, BASE)
        self.c.device.read = lambda: self.fail("drive must not read arm")
        self.c.command(dict(op="mode", mode="drive"))
        self.c.command(dict(op="move", mode="drive", axes=[1, 0, 0, 0, 0, 0]))
        self.tick()
        self.assertTrue(self.c.base_on)

    def test_arm_pad_directions_match_physical_labs(self):
        for speed in (100, 300, 1000):
            for i in range(4):
                for sign in (-1, 1):
                    with self.subTest(speed=speed, motor=i, sign=sign):
                        self.setUp()
                        self.c.command(
                            dict(
                                op="mode", mode="eef", speed=speed // 10, layout="joint-pads-locked"
                            )
                        )
                        reference = Bus()
                        jog_step(
                            reference,
                            ARM,
                            {ARM[i]: sign},
                            jog_lead(speed),
                            dict(zip(ARM, zip(LOW, HIGH))),
                        )
                        axes = [0] * 6
                        axes[i] = sign
                        self.c.command(
                            dict(
                                op="move",
                                mode="eef",
                                axes=axes,
                                speed=speed // 10,
                                layout="joint-pads-locked",
                            )
                        )
                        self.tick()
                        self.assertEqual(self.bus.writes[-1], reference.writes[-1])
                        self.c.command(dict(op="stop"))
                        self.assertEqual(set(self.bus.writes[-1][1]), {ARM[i]})

    def test_two_joysticks_one_joint_each_and_limit(self):
        self.c.command(dict(op="mode", mode="eef", speed=30, layout="joint-pads-locked"))
        self.bus.feedback[ARM[0]] = HIGH[0]
        self.c.command(
            dict(
                op="move", mode="eef", axes=[1, 0, 1, 0, 0, 0], speed=30, layout="joint-pads-locked"
            )
        )
        self.tick()
        self.assertEqual(set(self.bus.writes[-1][1]), {ARM[2]})
        self.assertEqual(self.bus.feedback[ARM[0]], HIGH[0])
        self.c.command(
            dict(
                op="move",
                mode="eef",
                axes=[0, -1, 0, 1, 0, 0],
                speed=30,
                layout="joint-pads-locked",
            )
        )
        self.tick()
        self.assertEqual(set(self.bus.writes[-1][1]), {ARM[1], ARM[3]})
        self.assertEqual(self.c.active, {1, 3})
        self.c.command(
            dict(
                op="move", mode="eef", axes=[0, 0, 0, 1, 0, 0], speed=30, layout="joint-pads-locked"
            )
        )
        self.tick()
        self.assertEqual(self.c.active, {3})
        self.assertEqual(set(self.bus.writes[-1][1]), {ARM[3]})

    def test_rejects_diagonal_commands_for_each_joystick(self):
        self.c.command(dict(op="mode", mode="eef", speed=30, layout="joint-pads-locked"))
        for axes in ([1, 1, 0, 0, 0, 0], [0, 0, 1, -1, 0, 0], [1, -1, 1, -1, 0, 0]):
            before = len(self.bus.writes)
            with self.assertRaises(ValueError):
                self.c.command(
                    dict(op="move", mode="eef", axes=axes, speed=30, layout="joint-pads-locked")
                )
            self.assertEqual(len(self.bus.writes), before)

    def test_stale_cartesian_page_is_rejected(self):
        with self.assertRaises(ValueError):
            self.c.command(dict(op="mode", mode="eef", speed=30))
        self.assertFalse(self.bus.torque)
        with self.assertRaises(ValueError):
            self.c.command(dict(op="mode", mode="eef", speed=30, layout="joint-pads"))
        self.c.command(dict(op="mode", mode="eef", speed=30, layout="joint-pads-locked"))
        with self.assertRaises(ValueError):
            self.c.command(dict(op="move", mode="eef", axes=[1, 0, 0, 0, 0, 0], speed=30))

    def test_slider_absolute_target(self):
        self.c.command(dict(op="mode", mode="joint", speed=30))
        self.c.command(
            dict(op="move", mode="joint", axes=[1, 0, 0, 0, 0, 0], speed=30, targets=[0.8])
        )
        self.tick()
        self.assertAlmostEqual(self.bus.feedback[ARM[0]], 0.8)
        self.assertEqual(set(self.bus.writes[-1][1]), {ARM[0]})

    def test_eef_wrist_slider_only_targets_roll(self):
        self.c.command(dict(op="mode", mode="eef", speed=30, layout="joint-pads-locked"))
        targets = [None] * 6
        targets[4] = 5.0
        self.c.command(
            dict(
                op="move",
                mode="eef",
                axes=[0, 0, 0, 0, 1, 0],
                speed=30,
                targets=targets,
                layout="joint-pads-locked",
            )
        )
        self.tick()
        self.assertEqual(set(self.bus.writes[-1][1]), {ARM[4]})
        self.assertGreater(self.bus.feedback[ARM[4]], 0)
        self.c.command(dict(op="stop"))
        self.assertFalse(self.c.active)
        with self.assertRaises(ValueError):
            self.c.command(
                dict(
                    op="move",
                    mode="eef",
                    axes=[1, 0, 0, 0, 1, 0],
                    speed=30,
                    targets=targets,
                    layout="joint-pads-locked",
                )
            )
        with self.assertRaises(ValueError):
            self.c.command(
                dict(
                    op="move",
                    mode="eef",
                    axes=[0, 0, 0, 0, 1, 0],
                    speed=30,
                    layout="joint-pads-locked",
                )
            )

    def test_arm_pad_gripper_buttons_only_target_gripper(self):
        for sign in (-1, 1):
            self.setUp()
            self.c.command(dict(op="mode", mode="eef", speed=30, layout="joint-pads-locked"))
            self.c.command(
                dict(
                    op="move",
                    mode="eef",
                    axes=[0, 0, 0, 0, 0, sign],
                    speed=30,
                    layout="joint-pads-locked",
                )
            )
            self.tick()
            self.assertEqual(set(self.bus.writes[-1][1]), {ARM[5]})
            self.assertAlmostEqual(self.bus.feedback[ARM[5]], 55 + sign * jog_lead(300))
            self.c.command(dict(op="stop"))
            self.assertFalse(self.c.active)

    def test_failed_arm_torque_readback_marks_possible_hold(self):
        original = self.bus.sync_read

        def readback_failure(name, motors, **kwargs):
            if name == "Torque_Enable" and self.bus.torque:
                raise TimeoutError("injected torque readback failure")
            return original(name, motors, **kwargs)

        self.bus.sync_read = readback_failure
        with self.assertRaises(TimeoutError) as failure:
            self.c.command(dict(op="mode", mode="joint", speed=30))
        self.assertTrue(self.bus.torque)
        self.assertTrue(self.c.arm_on)
        self.assertTrue(self.c.device.arm_torque_uncertain)
        self.c.fail(failure.exception)
        self.assertTrue(self.c.fault)
        self.assertFalse(any(self.c.axes))

    def test_one_click_returns_to_calibration_center_at_fixed_speed(self):
        center = np.array([2.0, -3.0, 4.0, -5.0, 6.0, 50.0])
        self.c.device.calibration_center = center.copy()
        self.c.command(dict(op="mode", mode="eef", speed=100, layout="joint-pads-locked"))
        np.testing.assert_array_equal(self.c.initial_pose, center[:5])
        writes_before = len(self.bus.writes)
        grip_before = self.bus.feedback[ARM[5]]
        self.c.command(dict(op="return_pose", mode="eef", speed=100))
        deadline = self.c.return_deadline
        self.assertEqual(set(self.c.targets), set(range(5)))
        for _ in range(40):
            now = self.c.tick_time + 0.04
            with patch("lekiwi_control_center.controller.clock", return_value=now):
                self.c.last = now  # Heartbeat, no additional return commands.
                self.c.tick()
            if not self.c.returning:
                break
        self.assertTrue(self.c.at_initial_pose())
        self.assertFalse(self.c.returning)
        self.assertEqual(self.bus.velocity, dict.fromkeys(ARM, 700))
        np.testing.assert_allclose(self.c.device.read()[:5], center[:5], atol=0.3)
        self.assertEqual(self.bus.feedback[ARM[5]], grip_before)
        self.assertTrue(
            all(
                ARM[5] not in values and len(values) <= 5
                for reg, values in self.bus.writes[writes_before:]
                if reg == "Goal_Position"
            )
        )
        self.assertEqual(
            set(
                next(
                    values
                    for reg, values in self.bus.writes[writes_before:]
                    if reg == "Goal_Position"
                )
            ),
            set(ARM[:5]),
        )
        self.assertFalse(any(self.c.axes))
        self.assertIsNone(self.c.return_deadline)
        self.assertTrue(all(not set(BASE).intersection(values) for _, values in self.bus.writes))

    def test_return_retries_stalled_shoulder_once_in_isolation(self):
        for recover in (True, False):
            with self.subTest(recover=recover):
                self.setUp()
                self.c.device.calibration_center = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 55.0])
                self.c.command(dict(op="mode", mode="joint", speed=10))
                original_write = self.bus.sync_write

                def write_with_stall(name, values, *, normalize=True):
                    before = self.bus.feedback[ARM[1]]
                    original_write(name, values, normalize=normalize)
                    if name == "Goal_Position" and normalize and ARM[1] in values:
                        if not recover or self.c.return_retry_axis != 1:
                            self.bus.feedback[ARM[1]] = before

                self.bus.sync_write = write_with_stall
                self.c.command(dict(op="return_pose", mode="joint", speed=10))
                for _ in range(120):
                    self.c.last = self.c.tick_time + 0.04
                    self.tick()
                    if not self.c.returning:
                        break
                self.assertFalse(self.c.returning)
                events = str(self.c.health.events)
                self.assertEqual(events.count("중앙 복귀 단일 관절 재시도"), 1)
                self.assertEqual(self.c.at_initial_pose(), recover)
                self.assertEqual(self.bus.feedback[ARM[5]], 55.0)
                if not recover:
                    self.assertIn("어깨 높이", self.c.error)
                    self.assertFalse(self.c.active)
                    self.assertTrue(self.c.arm_on)

    def test_return_ignores_manual_watchdog_but_stops_on_disconnect(self):
        self.c.command(dict(op="mode", mode="joint", speed=30))
        self.bus.feedback[ARM[0]] = 20.0
        self.c.command(dict(op="return_pose", mode="joint", speed=30))
        deadline = self.c.return_deadline
        self.c.command(dict(op="return_pose", mode="joint", speed=30))
        self.assertEqual(self.c.return_deadline, deadline)
        self.c.motion_time = self.c.tick_time - 0.3
        self.tick()
        self.assertTrue(self.c.returning)
        self.c.last = self.c.tick_time - 2
        self.tick()
        self.assertFalse(self.c.returning)
        self.assertFalse(any(self.c.axes))
        self.assertIsNone(self.c.owner)

    def test_return_deadline_and_manual_override(self):
        self.c.command(dict(op="mode", mode="joint", speed=30))
        self.bus.feedback[ARM[0]] = 20.0
        self.c.command(dict(op="return_pose", mode="joint", speed=30))
        self.tick()
        self.c.command(dict(op="move", mode="joint", speed=30, axes=[0, 1, 0, 0, 0, 0]))
        self.assertFalse(self.c.returning)
        self.assertEqual(self.c.axes, [0, 1, 0, 0, 0, 0])
        self.c.command(dict(op="stop"))
        self.c.command(dict(op="return_pose", mode="joint", speed=30))
        self.c.return_deadline = self.c.tick_time
        self.tick()
        self.assertFalse(self.c.returning)
        self.assertIn("복귀 시간 초과", self.c.error)

    def test_calibration_center_does_not_change_with_new_control_start(self):
        self.c.command(dict(op="mode", mode="joint", speed=30))
        center = self.c.initial_pose.copy()
        self.bus.feedback[ARM[0]] = 15.0
        self.c.command(dict(op="mode", mode="idle"))
        self.assertIsNone(self.c.initial_pose)
        self.c.command(dict(op="mode", mode="eef", speed=30, layout="joint-pads-locked"))
        np.testing.assert_array_equal(self.c.initial_pose, center[:5])
        writes_before = len(self.bus.writes)
        grip_before = self.bus.feedback[ARM[5]]
        self.c.command(dict(op="relax"))
        self.assertIsNone(self.c.initial_pose)
        with self.assertRaises(ValueError):
            self.c.command(dict(op="return_pose", mode="eef", speed=30))

    def test_center_conversion_uses_calibration_not_range_midpoint(self):
        minimum = np.array([1100, 1500, 1500, 1500, 0, 1600], float)
        span = np.array([2200, 1100, 1100, 1100, 4095, 1000], float)
        result = calibration_center_from_records(minimum, span)
        self.assertAlmostEqual(result[0], (2047 - 2200) * 360 / 4095)
        self.assertAlmostEqual(result[5], 44.7)
        self.assertNotEqual(result[0], 0)

    def test_return_refuses_missing_calibration_center(self):
        self.c.device.calibration_center = None
        self.c.command(dict(op="mode", mode="joint", speed=30))
        self.assertIsNone(self.c.initial_pose)
        with self.assertRaises(ValueError):
            self.c.command(dict(op="return_pose", mode="joint", speed=30))
        self.assertFalse(self.c.returning)
