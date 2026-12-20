"""Physical Labs 0.0.15 EEF_LEKIWI_PY primitives, copied from installed source.
Adapted to the mobile controller. See docs/PROVENANCE.md.
"""

JOG_TICK_S = 0.033

JOG_LEAD_S = 0.10

JOG_FALLBACK_DEGPS = 60.0

JOG_MIN_LEAD = 1.0

DEG_PER_VELOCITY_UNIT = 360.0 / 4096.0


def sync_read_recovering(bus, names, normalize):
    """scservo 의 'Port is in use!' 스턱 플래그를 1회 복구하고 재시도.

    (services/lerobot_eef_controller._read_observation_recovering 과 같은 패턴.)
    """
    try:
        return bus.sync_read("Present_Position", names, normalize=normalize)
    except Exception:
        handler = getattr(bus, "port_handler", None)
        if handler is not None:
            handler.is_using = False
        return bus.sync_read("Present_Position", names, normalize=normalize)


def jog_lead(vel_raw):
    """서보 속도에서 역산한 '앞을 보는 거리' (정규화 단위 — 팔 5축은 °, 그리퍼는 0~100)."""
    degps = vel_raw * DEG_PER_VELOCITY_UNIT if vel_raw > 0 else JOG_FALLBACK_DEGPS
    return max(JOG_MIN_LEAD, degps * JOG_LEAD_S)


def jog_hold(bus, arm, dirs):
    """조그 종료 — 움직이던 관절의 목표를 현재 위치로 되돌려 세운다 (lead 만큼 더 가지 않게)."""
    present = sync_read_recovering(bus, arm, True)
    goal = {n: float(present[n]) for n in dirs if n in present}
    if goal:
        bus.sync_write("Goal_Position", goal)
    return present


def hold_present(bus, arm):
    """Present → Goal 복사. 토크 재활성 시 RAM 에 남은 옛 목표로 팔이 튀는 것을 막는다."""
    positions = bus.sync_read("Present_Position", arm, normalize=False)
    for name, value in positions.items():
        bus.write("Goal_Position", name, int(value), normalize=False)
