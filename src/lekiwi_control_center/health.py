"""Idle-only diagnostics. Never write registers during a scan."""

from collections import deque
import logging
from pathlib import Path
import time

from .motion import ARM, BASE

MOTORS = ARM + BASE


def cpu_temp():
    try:
        return round(int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000, 1)
    except (OSError, ValueError):
        return None


class Health:
    def __init__(self):
        self.events = deque(maxlen=12)
        self.sample = None
        self.started = time.monotonic()
        self.scanned = None
        self.missing = False
        self.note("제어센터 시작")

    def note(self, message):
        self.events.appendleft(time.strftime("%H:%M:%S") + "  " + message)
        logging.getLogger("kiwi").info("%s", message)

    def scan(self, device, arm_on):
        self.scanned = time.monotonic()
        self.sample = None
        if device.live:
            bus = device.bus
            torque = {}
            try:
                torque = bus.sync_read("Torque_Enable", MOTORS, normalize=False)
            except Exception:
                for name in MOTORS:
                    try:
                        torque[name] = bus.read("Torque_Enable", name, normalize=False)
                    except Exception:
                        continue
            rows = [torque.get(k) for k in MOTORS]
            voltage, temps = {}, {}
            if None not in rows:
                for key, dest in [("Present_Voltage", voltage), ("Present_Temperature", temps)]:
                    try:
                        dest.update(bus.sync_read(key, MOTORS, normalize=False))
                    except Exception:
                        self.note(key + " 조회 실패")
            self.sample = dict(
                torque=rows,
                cpu=cpu_temp(),
                voltage=min(voltage.values()) / 10 if len(voltage) == 9 else None,
                hottest=max(temps.values()) if len(temps) == 9 else None,
            )
            if rows != [int(arm_on)] * 6 + [0] * 3:
                self.note("모터 응답 또는 토크 불일치")
                raise RuntimeError("motor state")
        else:
            rows = [int(arm_on)] * 6 + [0] * 3
            if self.missing:
                rows[7] = None
            self.sample = dict(torque=rows, cpu=48.2, voltage=11.9, hottest=36)
        self.note("모터 8번 응답 없음 · 모의" if self.missing else "모터 9개 응답 확인")

    def status(self, device):
        now = time.monotonic()
        return dict(
            sample=self.sample,
            events=list(self.events),
            uptime=int(now - self.started),
            age=None if self.scanned is None else int(now - self.scanned),
            robot=(
                device.path.stem if hasattr(device, "path") else ("LIVE" if device.live else "DEMO")
            ),
            port=getattr(device, "port", "—"),
            restore=bool(hasattr(device, "restore") and device.restore.exists()),
            missing=self.missing,
        )
