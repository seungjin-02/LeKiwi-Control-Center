"""Serialized control state machine with exclusive ownership and watchdogs."""

import threading
import time
import numpy as np
from .health import Health
from .device import range_ready, arm_velocity
from .motion import ARM, BASE, next_pose
from .joint_jog import jog_lead, JOG_TICK_S

clock = time.monotonic
ZERO = [0.0] * 6
DEMO_GAIN = {"drive": 5, "joint": 6, "eef": 6}
ARM_PAD_LAYOUT = "joint-pads-locked"
SESSION_TIMEOUT_S = 1.5
MOTION_TIMEOUT_S = 0.25
MAX_TICK_S = 0.04
IDLE_FEEDBACK_S = 0.5
STALL_TIMEOUT_S = 0.5
RETURN_SPEED_PERCENT = 70
RETURN_LEAD_SECONDS = 0.16
RETURN_STALL_SECONDS = 1.25
RETURN_LABELS = ("어깨 회전", "어깨 높이", "팔꿈치", "손목 굽힘", "손목 회전")
RETURN_TOLERANCE = 0.3
RETURN_TIMEOUT_S = 60.0


class Controller:
    def __init__(self, device):
        self.device = device
        self.health = Health()
        self.closing = False
        self.lock = threading.RLock()
        self.mode = "idle"
        self.stage = ""
        self.axes = ZERO
        self.motion_time = clock()
        self.goal = None
        self.targets = {}
        self.error = ""
        self.last = self.tick_time = clock()
        self.fault = False
        self.owner = None
        self.arm_on = self.base_on = False
        self.q = None
        self.active = set()
        self.tracking = {}
        self.next_jog = 0.0
        self.initial_pose = None
        self.returning = False
        self.return_deadline = None
        self.return_retry_axis = None
        self.return_retried = set()

    def _hold_active_arm(self):
        """Cancel outstanding arm goals at measured positions without releasing torque."""
        if not self.arm_on:
            return
        if self.device.live:
            if self.active:
                self.goal = self.q = self.device.hold(self.active)
        else:
            self.goal = self.q = self.device.read()
            self.device.move(self.q)

    def stop(self):
        self.returning = False
        self.return_deadline = None
        self.return_retry_axis = None
        self.return_retried.clear()
        self.axes = ZERO
        self.targets = {}
        if self.base_on:
            self.device.drive(0, 0, 0)
        self._hold_active_arm()
        self.active.clear()
        self.tracking.clear()

    def release(self):
        self.owner = None
        self.stop()
        if self.base_on:
            self.device.disable(BASE)
            self.base_on = False
        if self.stage:
            self.device.calibration("cancel")
            self.stage = ""
        self.mode = "idle"
        self.health.note("제어 연결 종료")

    def fail(self, exc):
        self.returning = False
        self.return_deadline = None
        self.return_retry_axis = None
        self.return_retried.clear()
        self.fault = True
        self.mode = "idle"
        self.targets = {}
        self.error = "장비 오류 · 전원 및 연결 확인 필요 / " + type(exc).__name__
        self.axes = ZERO
        if self.arm_on:
            try:
                self._hold_active_arm()
                self.active.clear()
                self.tracking.clear()
            except Exception:
                self.error += " · 팔 정지 미확인"
        if self.base_on:
            try:
                self.device.drive(0, 0, 0)
            except Exception:
                self.error += " · 속도 0 전송 실패"
            try:
                self.device.disable(BASE)
                self.base_on = False
            except Exception:
                self.error += " · 바퀴 정지 미확인"
        if self.stage:
            try:
                self.device.calibration("cancel")
                self.stage = ""
            except Exception:
                self.error += " · 보정 복구 필요"

        self.health.note(self.error)

    def change_speed(self, percent):
        raw = arm_velocity(percent)
        if self.device.velocity == raw:
            return
        # Anchor the new profile at feedback, never at a pending faster target.
        self.stop()
        self.device.set_arm_velocity(raw)
        self.tick_time = clock()

    def command(self, msg):
        op = msg["op"]
        if self.closing:
            return
        if op == "stop":
            self.stop()
            return
        if self.fault:
            return
        if op in ("inspect", "simulate"):
            if self.mode != "idle" or self.stage or self.base_on or any(self.axes):
                raise ValueError("조작 종료 후 점검하세요")
            if op == "simulate":
                if self.device.live:
                    raise ValueError("데모 전용")
                self.health.missing = not self.health.missing
            if (
                self.health.scanned is None
                or clock() - self.health.scanned >= 1
                or not self.device.live
            ):
                self.health.scan(self.device, self.arm_on)
            self.error = ""
            return
        if op == "heartbeat":
            return
        self.error = ""
        if self.health.missing and not (
            op == "mode" and msg.get("mode") == "idle" or op == "relax"
        ):
            raise ValueError("관리에서 모의 장애를 복구하세요")
        if op == "mode":
            self._select_mode(msg)
        elif op == "speed" and self.device.live and self.mode in ("joint", "eef"):
            self.change_speed(msg.get("speed"))
        elif op == "relax" and self.arm_on and not self.stage:
            self.stop()
            self.device.disable(ARM)
            self.health.sample = None
            self.health.note("팔 토크 해제")
            self.arm_on = False
            self.initial_pose = None
            if self.mode in ("joint", "eef"):
                self.mode = "idle"
        elif op == "return_pose":
            self.return_pose(msg)
        elif op == "move":
            self._accept_motion(msg)
        elif op == "pose" and self.stage and not self.device.live:
            joints = msg.get("joints")
            if (
                not isinstance(joints, list)
                or len(joints) != 6
                or not all(
                    type(v) in (int, float) and -float("inf") < v < float("inf") for v in joints
                )
            ):
                raise ValueError("모의 자세 오류")
            q = np.asarray(joints, dtype=float)
            if not np.isfinite(q).all():
                raise ValueError("모의 자세 오류")
            self.device.move(np.clip(q, self.device.low, self.device.high))
            if self.stage == "range":
                self.device.calibration("sample")
        elif op in ("start", "middle", "ranges_start", "finish", "cancel"):
            self._calibrate(op)
        else:
            raise ValueError("현재 사용할 수 없는 명령")

    def _select_mode(self, msg):
        mode = msg.get("mode")
        if self.stage or mode not in ("drive", "joint", "eef", "idle"):
            raise ValueError("보정을 먼저 종료하세요")
        if mode == "eef" and msg.get("layout") != ARM_PAD_LAYOUT:
            raise ValueError("모바일 화면을 새로고침하세요")
        self.stop()
        if self.base_on:
            self.device.disable(BASE)
            self.base_on = False
        self.mode = "idle"
        self.initial_pose = None
        if mode == "drive":
            self.base_on = True
            self.device.enable(BASE)
        elif mode in ("joint", "eef"):
            if not self.device.calibrated:
                raise ValueError("먼저 팔로워를 보정하세요")
            if not self.arm_on:
                if self.device.live:
                    try:
                        self.device.enable(ARM, arm_velocity(msg.get("speed", 26)))
                    except Exception:
                        # An enable write can succeed even if its readback fails.
                        self.arm_on = getattr(self.device, "arm_torque_uncertain", False)
                        raise
                    self.arm_on = True
                    limits = self.device.torque_limits
                    self.health.note(
                        "팔 힘 한계 · " + ", ".join(str(limits[k]) for k in ARM) + " u"
                    )
                else:
                    self.device.enable(ARM)
                self.arm_on = True
            elif self.device.live:
                self.change_speed(msg.get("speed", 26))
            self.q = self.goal = self.device.read()
            center = self.device.calibration_center
            if center is not None and self.pose_in_bounds(center[:5]):
                self.initial_pose = center[:5].copy()
            self.next_jog = clock()
        self.mode = mode
        if mode != "idle":
            self.health.sample = None
            self.health.note("조작 시작 · " + mode)

    def _accept_motion(self, msg):
        if self.returning:
            self.stop()
        axes = msg.get("axes")
        if (
            self.mode == "idle"
            or msg.get("mode") != self.mode
            or not isinstance(axes, list)
            or len(axes) != 6
        ):
            raise ValueError("조작 모드 확인 필요")
        if not all(type(a) in (float, int) and -1 <= a <= 1 for a in axes):
            raise ValueError("입력 범위 오류")
        if self.mode == "drive" and any(axes[3:]):
            raise ValueError("주행 입력 오류")
        targets = {}
        if self.mode in ("joint", "eef"):
            requested = msg.get("targets", [])
            if not isinstance(requested, list) or len(requested) > 6:
                raise ValueError("잘못된 관절 목표")
            for i, value in enumerate(requested):
                if value is None:
                    continue
                if (
                    i >= 6
                    or (self.mode == "eef" and i != 4)
                    or type(value) not in (int, float)
                    or not self.device.low[i] <= value <= self.device.high[i]
                ):
                    raise ValueError("잘못된 관절 목표")
                targets[i] = value
        if self.mode == "eef":
            if msg.get("layout") != ARM_PAD_LAYOUT:
                raise ValueError("모바일 화면을 새로고침하세요")
            if (axes[0] and axes[1]) or (axes[2] and axes[3]):
                raise ValueError("조이스틱 하나당 관절 하나만 조작하세요")
            if (axes[4] and 4 not in targets) or (4 in targets and any(axes[:4])):
                raise ValueError("손목 회전 슬라이더를 따로 조작하세요")
        if self.device.live and self.mode in ("joint", "eef"):
            self.change_speed(msg.get("speed", 26))
        self.targets = targets
        if not any(axes) and (any(self.axes) or self.active):
            self.stop()
        else:
            if not any(self.axes) and any(axes):
                self.next_jog = clock()
            self.axes = axes

    def _calibrate(self, op):
        allowed = {
            "": ["start"],
            "center": ["middle", "cancel"],
            "range_ready": ["ranges_start", "cancel"],
            "range": ["finish", "cancel"],
        }
        if self.mode != "idle" or self.arm_on or op not in allowed[self.stage]:
            raise ValueError("정지 및 토크 상태를 확인하세요")
        if op == "finish" and not all(self.measured()):
            raise ValueError("각 관절을 중앙에서 양쪽으로 움직여 주세요")
        self.device.calibration(op)
        self.initial_pose = None
        self.health.note("캘리브레이션 · " + op)
        self.q = None
        self.stage = {
            "start": "center",
            "middle": "range_ready" if self.device.live else "range",
            "ranges_start": "range",
        }.get(op, "")

    def pose_in_bounds(self, pose):
        return (
            pose is not None
            and pose.shape == (5,)
            and np.isfinite(pose).all()
            and np.all(pose >= self.device.low[:5])
            and np.all(pose <= self.device.high[:5])
        )

    def at_initial_pose(self):
        return (
            self.initial_pose is not None
            and self.q is not None
            and np.all(np.abs(self.initial_pose - self.q[:5]) <= RETURN_TOLERANCE)
        )

    def return_pose(self, msg):
        if (
            self.mode not in ("joint", "eef")
            or msg.get("mode") != self.mode
            or self.stage
            or not self.arm_on
            or not self.device.calibrated
            or not self.pose_in_bounds(self.initial_pose)
        ):
            raise ValueError("보정 중앙 자세를 확인하고 조작을 시작하세요")
        arm_velocity(msg.get("speed", 10))  # Validate the request; automatic speed is fixed.
        if self.returning:
            return  # Duplicate click/request must not extend the automatic deadline.
        self.stop()
        self.q = self.goal = self.device.read()
        self.next_jog = clock()
        if self.at_initial_pose():
            self.stop()
            return
        if self.device.live:
            self.change_speed(RETURN_SPEED_PERCENT)
        self.returning = True
        self.return_deadline = clock() + RETURN_TIMEOUT_S
        self.plan_return(self.q)
        self.health.note(f"중앙 자세 자동 복귀 시작 · {RETURN_SPEED_PERCENT}%")

    def plan_return(self, q):
        remaining = {i for i in range(5) if abs(self.initial_pose[i] - q[i]) > RETURN_TOLERANCE}
        if self.return_retry_axis not in remaining:
            self.return_retry_axis = None
        active = remaining if self.return_retry_axis is None else {self.return_retry_axis}
        self.axes = [0.0] * 6
        factor = 1 if self.device.live else RETURN_SPEED_PERCENT / 100
        for i in active:
            self.axes[i] = float(np.sign(self.initial_pose[i] - q[i])) * factor
        self.targets = {i: float(self.initial_pose[i]) for i in active}

    def return_stall(self, i, q, goal):
        detail = (
            f"{RETURN_LABELS[i]} · 현재 {q[i]:.1f}° · 목표 {self.initial_pose[i]:.1f}° "
            f"· 이동 명령 {goal[i]:.1f}° · 속도 {self.device.velocity} u"
        )
        if i in self.return_retried:
            self.stop()
            self.error = "중앙 복귀 추종 지연 · " + RETURN_LABELS[i] + " · 정지"
            self.health.note(self.error + " · " + detail)
            return
        # Stop the moving group before one bounded isolated retry of the slow axis.
        self.health.note("중앙 복귀 단일 관절 재시도 · " + detail)
        if self.active:
            self.q = self.goal = self.device.hold(self.active)
        self.active.clear()
        self.tracking.clear()
        self.return_retried.add(i)
        self.return_retry_axis = i
        self.plan_return(self.q)

    def finish_return(self):
        self.stop()
        self.health.note("중앙 자세 자동 복귀 완료")

    def tick(self):
        now = clock()
        dt = min(MAX_TICK_S, now - self.tick_time)
        self.tick_time = now
        if self.owner is None or self.closing:
            return
        if now - self.last > SESSION_TIMEOUT_S:
            self.release()
            return
        if self.fault:
            return
        if self.stage == "range" and self.device.live:
            self.device.calibration("sample")
        if not any(self.axes) and not self.active:
            if (
                self.device.live
                and self.arm_on
                and self.mode in ("joint", "eef")
                and now >= self.next_jog
            ):
                self.q = self.device.read()
                self.next_jog = now + IDLE_FEEDBACK_S
            return
        if self.returning and now >= self.return_deadline:
            self.stop()
            self.error = "초기 자세 복귀 시간 초과 · 정지"
            self.health.note(self.error)
            return
        if not self.returning and now - self.motion_time > MOTION_TIMEOUT_S:
            self.stop()
            self.error = "입력 시간 초과 · 정지"
            self.health.note(self.error)
            return
        gain = 1 if self.device.live else DEMO_GAIN[self.mode]
        if self.mode == "drive":
            x, y, yaw = self.axes[:3]
            velocity = (x * 0.12 * gain, y * 0.12 * gain, yaw * 25 * gain)
            self.device.drive(*velocity)
            if not self.device.live:
                self.device.integrate(*velocity, dt)
        elif self.device.live:
            if now >= self.next_jog:
                self.next_jog = now + JOG_TICK_S
                self.live_arm_step(now)
        else:
            self.q = self.device.read()
            if self.returning and self.at_initial_pose():
                self.finish_return()
                return
            if self.returning:
                self.plan_return(self.q)
            try:
                for _ in range(gain):
                    self.goal = next_pose(
                        self.goal,
                        self.mode,
                        self.axes,
                        dt,
                        self.device.low,
                        self.device.high,
                        self.targets,
                    )
            except ValueError as exc:
                self.stop()
                self.error = str(exc)
                return
            self.device.move(self.goal)

    def live_arm_step(self, now):
        # Physical Labs JOG: every 33 ms re-anchor at the measured position.
        # Both joint controls use the same direct motor JOG path.
        q = self.q = self.device.read()
        if self.returning and self.at_initial_pose():
            self.finish_return()
            return
        if np.any(q < self.device.low - 2) or np.any(q > self.device.high + 2):
            self.stop()
            self.error = "관절 범위 밖"
            return
        lead = jog_lead(self.device.velocity)
        if self.returning:
            self.plan_return(q)
            lead = min(8.0, max(lead, self.device.velocity * 360 / 4096 * RETURN_LEAD_SECONDS))
        goal = q + np.sign(self.axes) * lead
        for i, target in self.targets.items():
            goal[i] = q[i] + np.clip(target - q[i], -lead, lead)
        goal = np.clip(goal, np.minimum(q, self.device.low), np.maximum(q, self.device.high))
        active = {i for i in range(6) if abs(goal[i] - q[i]) > 0.05}
        released = self.active - active
        if released:
            self.device.hold(released)
        # Detect stalled feedback independently of the intentional lead distance.
        for i in active:
            sign = np.sign(goal[i] - q[i])
            previous, since, direction = self.tracking.get(i, (q[i], now, sign))
            if direction != sign or (q[i] - previous) * sign >= 0.12:
                previous, since = q[i], now
            stall_seconds = RETURN_STALL_SECONDS if self.returning else STALL_TIMEOUT_S
            stall_distance = RETURN_TOLERANCE if self.returning else 0.5
            if abs(goal[i] - q[i]) >= stall_distance and now - since > stall_seconds:
                if self.returning:
                    self.return_stall(i, q, goal)
                    return
                self.stop()
                self.error = "관절 추종 지연 · 정지"
                self.health.note(self.error)
                return
            self.tracking[i] = (previous, since, sign)
        self.tracking = {i: self.tracking[i] for i in active}
        self.active = active
        self.goal = goal
        self.device.move(goal, active)

    def run(self):
        while True:
            delay = 0.02
            with self.lock:
                if self.closing:
                    return
                try:
                    self.tick()
                    if self.device.live and self.mode in ("joint", "eef") and any(self.axes):
                        delay = max(0.001, min(delay, self.next_jog - clock()))
                except Exception as exc:
                    self.fail(exc)
            time.sleep(delay)

    def measured(self):
        records = self.device.ranges
        return [bool(range_ready(k, records[k], self.device.live)) for k in ARM] if records else []

    def state(self):
        return dict(
            health=self.health.status(self.device),
            stamp=clock(),
            live=self.device.live,
            mode=self.mode,
            stage=self.stage,
            measured=self.measured(),
            gains=DEMO_GAIN if not self.device.live else dict(drive=1, joint=1, eef=1),
            armRaw=self.device.velocity if self.device.live and self.arm_on else None,
            simulation=(
                None
                if self.device.live
                else dict(
                    pose=self.device.pose.copy(),
                    spin=self.device.spin.copy(),
                    joints=self.device.read().tolist(),
                )
            ),
            bounds=(
                [self.device.low.tolist(), self.device.high.tolist()]
                if self.device.calibrated or not self.device.live
                else None
            ),
            ready=self.device.calibrated,
            torque=self.arm_on,
            fault=self.fault,
            ranges=self.device.ranges,
            error=self.error,
            axes=self.axes,
            initialReady=self.initial_pose is not None,
            returning=self.returning,
            atInitial=bool(self.at_initial_pose()),
            q=None if self.q is None else self.q.round(1).tolist(),
        )
