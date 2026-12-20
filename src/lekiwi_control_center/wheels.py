"""Map body velocity to three Feetech wheel velocity registers.

Adapted from XLeRobot 5.0.0 LeKiwi host kinematics and LeRobot LeKiwi
body-to-wheel conversion. Motor order: left (7), back (8), right (9).
See docs/PROVENANCE.md for source attribution.
"""

import math

from typing import Final

# lerobot LeKiwi 바퀴 모터 ID: base_left_wheel, base_back_wheel, base_right_wheel
LEROBOT_WHEEL_IDS: Final[tuple[int, int, int]] = (7, 8, 9)
# STS3215 속도 raw 단위 (lerobot _degps_to_raw · _raw_to_degps)
STEPS_PER_DEG: Final[float] = 4096.0 / 360.0


def _degps_to_raw(degps: float) -> int:
    """lerobot LeKiwi._degps_to_raw: 반올림 · 부호 있는 16비트로 자름."""
    speed = int(round(degps * STEPS_PER_DEG))
    return max(-0x8000, min(0x7FFF, speed))


def lerobot_body_to_wheel_raw(
    x_mps: float,
    y_mps: float,
    theta_degps: float,
    *,
    wheel_radius: float = 0.05,
    base_radius: float = 0.125,
    max_raw: int = 3000,
) -> dict[int, int]:
    """lerobot LeKiwi._body_to_wheel_raw 와 같은 식 (max_raw 를 넘으면 세 바퀴를 같은 비율로 줄임까지).

    Args:
        x_mps: 앞 [m/s].
        y_mps: 왼쪽 [m/s].
        theta_degps: 반시계 [deg/s].
        wheel_radius: 바퀴 반지름 [m].
        base_radius: 몸체 중심 ↔ 바퀴 [m].
        max_raw: 바퀴 하나의 raw 상한.

    Returns:
        {모터 ID 7 · 8 · 9: raw 속도 (정수 값)}.
    """
    theta_radps = theta_degps * (math.pi / 180.0)
    wheel_degps = []
    for mount_deg in (240.0, 0.0, 120.0):
        angle = math.radians(mount_deg - 90.0)
        linear = math.cos(angle) * x_mps + math.sin(angle) * y_mps + base_radius * theta_radps
        wheel_degps.append((linear / wheel_radius) * (180.0 / math.pi))
    peak_raw = max(abs(degps) * STEPS_PER_DEG for degps in wheel_degps)
    if peak_raw > max_raw:
        scale = max_raw / peak_raw
        wheel_degps = [degps * scale for degps in wheel_degps]
    return {
        motor_id: _degps_to_raw(degps) for motor_id, degps in zip(LEROBOT_WHEEL_IDS, wheel_degps)
    }
