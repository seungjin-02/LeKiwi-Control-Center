from pathlib import Path
import numpy as np
from .wheels import lerobot_body_to_wheel_raw
from .motion import ARM, BASE, LOW, HIGH
from .joint_jog import hold_present, sync_read_recovering, jog_hold

MAX_ARM_RAW = 1000
REFERENCE_RAW = 260
CALIBRATION_CENTER_TICK = 2047.0


def arm_velocity(percent):
    if type(percent) is not int or not 10 <= percent <= 100:
        raise ValueError("팔 속도는 10~100% 정수로 지정하세요")
    return MAX_ARM_RAW * percent // 100


def calibration_center_from_records(minimum, span):
    """Convert the nominal LeRobot half-turn homing tick to normalized joints."""
    minimum = np.asarray(minimum, dtype=float)
    span = np.asarray(span, dtype=float)
    center = (CALIBRATION_CENTER_TICK - (minimum + span / 2)) * 360 / 4095
    center[5] = (CALIBRATION_CENTER_TICK - minimum[5]) * 100 / span[5]
    return center


def range_ready(name, record, live):
    if name == "arm_wrist_roll":
        return True
    if live:
        return (
            record["max"] - record["min"] >= 100
            and record["min"] < record["center"] < record["max"]
        )
    i = ARM.index(name)
    return record["min"] <= LOW[i] + 2 and record["max"] >= HIGH[i] - 2


class Demo:
    live = False
    calibrated = False
    low, high = LOW, HIGH
    ranges = None

    def __init__(self):
        self.pose = [0.0, 0.0, 0.0]
        self.spin = [0.0, 0.0, 0.0]
        self.q = np.array([0.0, -25.0, 30.0, 15.0, 0.0, 55.0])
        self.calibration_center = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 50.0])
        self.drive(0, 0, 0)

    def drive(self, x, y, yaw):
        self.wheels = lerobot_body_to_wheel_raw(x, y, yaw, max_raw=32767)

    def integrate(self, x, y, yaw, dt):
        heading = self.pose[2] + np.radians(yaw) * dt / 2
        self.pose[0] += (x * np.cos(heading) - y * np.sin(heading)) * dt
        self.pose[1] += (x * np.sin(heading) + y * np.cos(heading)) * dt
        self.pose[2] += np.radians(yaw) * dt
        for i, motor in enumerate((8, 7, 9)):
            self.spin[i] += self.wheels[motor] * dt * 2 * np.pi / 4096

    def read(self):
        return self.q.copy()

    def move(self, goal):
        self.q = goal.copy()

    def enable(self, group):
        pass

    def disable(self, group):
        pass

    def calibration(self, action):
        if action == "start":
            self.previous = self.q.copy()
            self.ranges = None
        elif action == "middle":
            if np.any(abs(self.q - (LOW + HIGH) / 2) > 6):
                raise ValueError("각 관절을 중앙에 맞춰 주세요")
            self.ranges = {k: dict(min=v, center=v, now=v, max=v) for k, v in zip(ARM, self.q)}
        elif action == "sample":
            for name, value in zip(ARM, self.q):
                row = self.ranges[name]
                row["now"] = value
                row["min"] = min(row["min"], value)
                row["max"] = max(row["max"], value)
        else:
            if action == "finish":
                self.calibrated = True
                self.q = np.array([self.ranges[k]["center"] for k in ARM])
                self.calibration_center = self.q.copy()
            else:
                self.q = self.previous
            self.ranges = None


class Pi:
    live = True
    velocity = None
    ranges = None
    session = None
    calibrated = False
    arm_torque_uncertain = False
    calibration_center = None

    def __init__(self, port, robot_id):
        from . import calibration as cal

        self.cal = cal
        self.port = port
        if not cal.is_valid_id(robot_id):
            raise ValueError("잘못된 로봇 ID")
        directory = Path.home() / ".cache/huggingface/lerobot/calibration/robots/lekiwi"
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / (robot_id + ".json")
        self.restore = directory / (robot_id + ".restore")
        self.bus = cal.open_lekiwi_bus(port, robot_id)
        try:
            if any(self.bus.motors[k].id != i for i, k in enumerate(ARM + BASE, 1)):
                raise RuntimeError("모터 ID 불일치")
            if self.bus.sync_read("Torque_Enable", normalize=False) != dict.fromkeys(ARM + BASE, 0):
                raise RuntimeError("기존 토크 활성 · 장비와 기존 제어기를 점검하세요")
            self.verify()
        except BaseException:
            self.bus.disconnect(disable_torque=False)
            raise

    def verify(self):
        self.calibrated = False
        self.calibration_center = None
        if self.restore.exists() or not self.path.exists():
            return
        data = self.cal.load_calibration_file(self.path)
        if set(data) != set(ARM + BASE) or not self.cal.calibration_matches(
            data, self.bus.read_calibration(), self.bus.protocol_version
        ):
            return
        for i, name in enumerate(ARM + BASE, 1):
            item = data[name]
            if item.id != i or item.drive_mode or not 0 <= item.range_min < item.range_max <= 4095:
                return
        minimum = np.array([data[k].range_min for k in ARM])
        span = np.array([data[k].range_max for k in ARM]) - minimum
        if min(span) < 100:
            return
        scale = np.array([4095 / 360] * 5 + [span[5] / 100])
        self.bus.calibration = data
        bound = (span / 2 - 5) / scale
        self.low = np.maximum(LOW, -bound)
        self.high = np.minimum(HIGH, bound)
        self.high[5] = 99
        center = calibration_center_from_records(minimum, span)
        if (
            np.all(minimum[:5] <= CALIBRATION_CENTER_TICK)
            and np.all(CALIBRATION_CENTER_TICK <= minimum[:5] + span[:5])
            and np.all(center[:5] >= self.low[:5])
            and np.all(center[:5] <= self.high[:5])
        ):
            self.calibration_center = center
        self.calibrated = True

    def read(self):
        positions = sync_read_recovering(self.bus, ARM, True)
        q = np.array([positions[k] for k in ARM], dtype=float)
        if not np.isfinite(q).all():
            raise RuntimeError("Invalid arm feedback")
        return q

    def move(self, goal, indices):
        values = {ARM[i]: float(goal[i]) for i in indices}
        if values:
            self.bus.sync_write("Goal_Position", values, normalize=True)

    def hold(self, indices):
        present = jog_hold(self.bus, ARM, [ARM[i] for i in indices])
        return np.array([present[k] for k in ARM], dtype=float)

    def drive(self, x, y, yaw):
        raw = lerobot_body_to_wheel_raw(x, y, yaw)
        if not any(raw.values()):
            for name in BASE:
                self.bus.write("Goal_Velocity", name, 0, normalize=False, num_retry=2)
            return
        self.bus.sync_write(
            "Goal_Velocity", {k: raw[i] for i, k in enumerate(BASE, 7)}, normalize=False
        )

    def set_arm_velocity(self, raw):
        if type(raw) is not int or not arm_velocity(10) <= raw <= MAX_ARM_RAW:
            raise ValueError("팔 속도 범위 오류")
        if raw == self.velocity:
            return
        previous = self.velocity
        self.velocity = None

        def apply(value):
            expected = dict.fromkeys(ARM, value)
            self.bus.sync_write("Goal_Velocity", expected, normalize=False)
            actual = self.bus.sync_read("Goal_Velocity", ARM, normalize=False, num_retry=1)
            if actual != expected:
                raise RuntimeError("팔 속도 읽기 불일치")

        try:
            apply(raw)
        except Exception as exc:
            if previous is not None:
                try:
                    apply(previous)
                    self.velocity = previous
                except Exception as rollback:
                    raise RuntimeError("팔 속도 복구 실패") from rollback
            raise RuntimeError("팔 속도 적용 실패") from exc
        self.velocity = raw

    def enable(self, group, velocity=REFERENCE_RAW):
        if group == ARM:
            self.verify()
            if not self.calibrated:
                raise ValueError("보정 파일과 모터 확인 필요")
        mode = self.cal.OperatingMode
        if group == ARM:
            self.bus.disable_torque(ARM)
            if self.bus.sync_read("Torque_Enable", ARM, normalize=False) != dict.fromkeys(ARM, 0):
                raise RuntimeError("Torque release readback mismatch")
        for name in group:
            self.bus.write(
                "Operating_Mode", name, mode.POSITION.value if group == ARM else mode.VELOCITY.value
            )
            if group == ARM:
                for register, value in [
                    ("P_Coefficient", 16),
                    ("I_Coefficient", 0),
                    ("D_Coefficient", 32),
                ]:
                    self.bus.write(register, name, value)
        if group == ARM:
            q = self.read()
            if np.any(q < self.low - 2) or np.any(q > self.high + 2):
                raise ValueError("관절 범위 밖 · 팔을 지지하고 중간 자세로 맞추세요")
            self.velocity = None
            self.set_arm_velocity(velocity)
            # Physical Labs defaults its force slider to 1000 u.
            # Preserve a lower configured limit; never raise it automatically.
            torque_limit = self.bus.sync_read("Torque_Limit", ARM, normalize=False)
            if set(torque_limit) != set(ARM) or any(
                not 0 <= v <= 1000 for v in torque_limit.values()
            ):
                raise RuntimeError("Invalid arm torque limit")
            self.torque_limits = torque_limit
            hold_present(self.bus, ARM)
            raw_goal = self.bus.sync_read("Goal_Position", ARM, normalize=False)
            raw_present = self.bus.sync_read("Present_Position", ARM, normalize=False)
            if any(abs(raw_goal[k] - raw_present[k]) > 6 for k in ARM):
                raise RuntimeError("Initial hold readback mismatch")
        else:
            self.drive(0, 0, 0)
        if group == ARM:
            self.arm_torque_uncertain = True
        self.bus.enable_torque(group)
        if self.bus.sync_read("Torque_Enable", group, normalize=False) != dict.fromkeys(group, 1):
            raise RuntimeError("토크 확인 실패")
        if group == ARM:
            self.arm_torque_uncertain = False

    def disable(self, group):
        self.bus.disable_torque(group)
        if group == ARM:
            self.velocity = None
        if self.bus.sync_read("Torque_Enable", group, normalize=False) != dict.fromkeys(group, 0):
            raise RuntimeError("토크 해제 확인 실패")
        if group == ARM:
            self.arm_torque_uncertain = False

    def verify_after_calibration(self):
        # Keep the recovery marker until the EEPROM and saved file agree.
        data = self.cal.load_calibration_file(self.path)
        if not self.cal.calibration_matches(
            data, self.bus.read_calibration(), self.bus.protocol_version
        ):
            raise RuntimeError("Calibration readback mismatch")
        self.bus.calibration = data

    def _verify_restored_snapshot(self, snapshot):
        actual = self.bus.read_calibration()
        if not self.cal.calibration_matches(snapshot, actual, self.bus.protocol_version):
            raise RuntimeError("Calibration recovery snapshot mismatch")
        return actual

    def _verify_cancelled_calibration(self):
        actual = self._verify_restored_snapshot(self.cal.load_calibration_file(self.restore))
        if self.path.exists():
            saved = self.cal.load_calibration_file(self.path)
            if not self.cal.calibration_matches(saved, actual, self.bus.protocol_version):
                raise RuntimeError(
                    "Saved calibration differs from restored motors; recovery marker retained"
                )
            self.bus.calibration = saved

    def calibration(self, action):
        if action == "start":
            self.calibrated = False
            self.session = self.cal.CalibrationSession(self.bus)
            if self.restore.exists():
                snapshot = self.cal.load_calibration_file(self.restore)
                self.bus.write_calibration(snapshot)
                self._verify_restored_snapshot(snapshot)
                self.session = self.cal.CalibrationSession(self.bus)
            else:
                self.cal.save_calibration_file(
                    self.restore, self.cal.calibration_from_motors(self.bus)
                )
        elif action == "middle":
            self.session.middle()
            self.ranges = self.session.sample()
            self.centers = {k: v["now"] for k, v in self.ranges.items()}
        elif action == "ranges_start":
            self.session.begin_ranges()
            self.ranges = self.session.sample()
        elif action == "sample":
            self.ranges = self.session.sample()
        else:
            if action == "finish":
                if any(not range_ready(k, self.ranges[k], True) for k in ARM):
                    raise ValueError("관절별 가동 범위를 더 측정하세요")
                self.session.finish(self.path)
            else:
                if self.session.state == self.cal.STATE_DONE:
                    raise RuntimeError("Calibration saved but readback requires recovery")
                self.session.cancel()
            if action == "finish":
                self.verify_after_calibration()
            else:
                self._verify_cancelled_calibration()
            self.restore.unlink(missing_ok=True)
            self.session = self.ranges = None
            self.verify()
        if self.ranges:
            for name, row in self.ranges.items():
                row["center"] = self.centers[name]
