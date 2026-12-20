"""Robot joint ordering, configured bounds and simulated joint steps."""

import numpy as np

ARM = [
    "arm_" + k
    for k in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
]
BASE = ["base_left_wheel", "base_back_wheel", "base_right_wheel"]
LOW = np.array([-109.0, -99.0, -95.0, -94.0, -156.0, 1.0])
HIGH = np.array([109.0, 99.0, 95.0, 94.0, 161.0, 99.0])


def next_pose(q, mode, axes, dt, low, high, targets=None):
    rates = np.asarray(axes, dtype=float) * [18, 18, 18, 18, 22, 30]
    goal = q + rates * dt
    if targets:
        for i, target in targets.items():
            # A held slider may receive several control ticks before the next UI frame.
            step = abs(rates[i] * dt)
            goal[i] = q[i] + np.clip(target - q[i], -step, step)
    if mode == "eef":
        return np.clip(goal, np.minimum(q, low), np.maximum(q, high))
    if np.any(goal < np.minimum(q, low)) or np.any(goal > np.maximum(q, high)):
        raise ValueError("관절 한계 · 반대 방향으로 이동하세요")
    return goal
