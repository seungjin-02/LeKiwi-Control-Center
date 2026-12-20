"""Generate a systemd unit for the current non-root account. Install only on opt-in."""

import argparse
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
from .preflight import validate, check
from . import __version__

UNIT = "lekiwi-center.service"


def render(user, python, root, host, port, serial, robot_id, interface):
    validate(host, port, serial, robot_id, interface)
    if not re.fullmatch("[a-z_][a-z0-9_-]*", user) or user == "root":
        raise ValueError("일반 사용자로 실행하세요")
    for path in (python, root):
        if not re.fullmatch("/[a-zA-Z0-9_./+-]+", path):
            raise ValueError("공백과 특수문자 없는 설치 경로가 필요합니다")
    return f"""[Unit]
Description=LeKiwi Control Center {__version__}
After=network-online.target
Wants=network-online.target
StartLimitIntervalSec=180
StartLimitBurst=6

[Service]
Type=simple
User={user}
WorkingDirectory={root}
Environment=PYTHONUNBUFFERED=1
UMask=0077
NoNewPrivileges=yes
PrivateTmp=yes
ProtectSystem=full
ExecStartPre=+/bin/sh -ec 'test -c {serial} && test -x /usr/bin/fuser && ! /usr/bin/fuser {serial}'
ExecStart={python} -B -m lekiwi_control_center --host {host} --port {port} --serial {serial} --robot-id {robot_id} --interface {interface}
Restart=on-failure
RestartSec=12
TimeoutStopSec=15
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
"""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", required=True)
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--serial", required=True)
    parser.add_argument("--robot-id", required=True)
    parser.add_argument("--interface", default="wlan0")
    parser.add_argument("--install", action="store_true")
    args = vars(parser.parse_args())
    install = args.pop("install")
    if sys.platform != "linux":
        parser.error("systemd installation requires Linux")
    import pwd

    root = Path.cwd().resolve()
    unit = render(pwd.getpwuid(os.getuid()).pw_name, sys.executable, str(root), **args)
    print(unit, flush=True)
    if not install:
        return
    if not check(**args):
        raise SystemExit(75)
    dest = Path("/etc/systemd/system") / UNIT
    if (
        dest.exists()
        or dest.is_symlink()
        or subprocess.run(["systemctl", "cat", UNIT], stdout=subprocess.DEVNULL).returncode == 0
    ):
        raise SystemExit("기존 서비스 발견 · 덮어쓰기 중단")
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / UNIT
        path.write_text(unit)
        subprocess.run(["systemd-analyze", "verify", str(path)], check=True)
        subprocess.run(["sudo", "install", "-m", "0644", str(path), str(dest)], check=True)
    subprocess.run(["sudo", "systemctl", "daemon-reload"], check=True)
    print("설치 완료 · 서비스 시작 및 부팅 자동 실행은 별도로 설정하세요")


if __name__ == "__main__":
    main()
