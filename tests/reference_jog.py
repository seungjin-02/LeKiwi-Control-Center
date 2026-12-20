"""Reference motor target calculation from Physical Labs 0.0.15 for parity tests."""

from lekiwi_control_center.joint_jog import sync_read_recovering


def jog_step(bus, arm, dirs, lead, limits):
    """현재 위치를 읽고, 조그 중인 관절마다 lead 만큼 앞을 목표로 쓴다. 현재 위치를 돌려준다."""
    present = sync_read_recovering(bus, arm, True)
    goal = {}
    for name, sign in dirs.items():
        if name not in present:
            continue
        target = float(present[name]) + sign * lead
        lim = limits.get(name)
        if lim is not None:
            target = max(lim[0], min(lim[1], target))
        goal[name] = target
    if goal:
        bus.sync_write("Goal_Position", goal)
    return present
