"""Read-only Linux checks. Never open the motor bus."""

import argparse
import importlib
from importlib.metadata import version
import ipaddress
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import sys


def validate(host, port, serial, robot_id, interface):
    addr = ipaddress.IPv4Address(host)
    if (
        not addr.is_private
        or addr.is_loopback
        or addr.is_unspecified
        or addr.is_reserved
        or addr.is_link_local
    ):
        raise ValueError("AP 전용 사설 IPv4 필요")
    if not 1024 <= port <= 65535 or not re.fullmatch("[A-Za-z0-9_-]{1,40}", robot_id):
        raise ValueError("포트 또는 기체 ID 오류")
    if not re.fullmatch("[a-zA-Z0-9_.-]{1,15}", interface):
        raise ValueError("AP 인터페이스 오류")
    if not re.fullmatch(r"/dev/(tty(USB|ACM)[0-9]+|serial/by-(id|path)/[a-zA-Z0-9_.:+-]+)", serial):
        raise ValueError("시리얼 경로 오류")


def port_available(host, port):
    with socket.socket() as sock:
        # Match the WebSocket server's Linux bind behavior after a restart.
        if sys.platform == "linux":
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((host, port))
        return True


def check(host, port, serial, robot_id, interface):
    validate(host, port, serial, robot_id, interface)
    failures = []

    def test(label, fn):
        try:
            if not fn():
                failures.append(label)
                print("FAIL", label)
            else:
                print("OK", label)
        except Exception as exc:
            failures.append(label)
            print("FAIL", label, type(exc).__name__)

    def network():
        out = subprocess.check_output(
            ["ip", "-j", "-4", "addr", "show", "dev", interface], timeout=4
        )
        return any(a["local"] == host for i in json.loads(out) for a in i["addr_info"])

    def free():
        result = subprocess.run(["fuser", serial], capture_output=True, timeout=5)
        if result.stdout.strip():
            print("PID", result.stdout.decode().strip())
        return result.returncode == 1 and not result.stderr.strip()

    def dependencies():
        for module in (
            "numpy",
            "websockets.sync.server",
            "lekiwi_control_center.calibration",
            "lerobot.robots.lekiwi",
            "scservo_sdk",
            "serial",
        ):
            importlib.import_module(module)
        return version("lerobot") == "0.6.0" and version("websockets") == "17.4"

    test("Linux / non-root", lambda: sys.platform == "linux" and os.geteuid() != 0)
    test("AP IPv4 / " + interface, network)
    test("TCP " + str(port), lambda: port_available(host, port))
    test(
        "serial / permissions",
        lambda: Path(serial).is_char_device()
        and re.fullmatch("/dev/tty(USB|ACM)[0-9]+", str(Path(serial).resolve()))
        and os.access(serial, os.R_OK | os.W_OK),
    )
    test("serial / fuser (visible processes)", free)
    test("Python / LeRobot 0.6.0 / Feetech", dependencies)
    root = Path.home() / ".cache/huggingface/lerobot/calibration/robots/lekiwi"
    parent = root
    while not parent.exists() and parent != parent.parent:
        parent = parent.parent
    test("calibration directory", lambda: parent.is_dir() and os.access(parent, os.W_OK | os.X_OK))
    path = root / (robot_id + ".json")
    if path.exists():

        def calibration():
            data = importlib.import_module(
                "lekiwi_control_center.calibration"
            ).load_calibration_file(path)
            from .motion import ARM, BASE

            return set(data) == set(ARM + BASE) and all(
                data[k].id == n for n, k in enumerate(ARM + BASE, 1)
            )

        test("calibration IDs", calibration)
    else:
        print("WARN calibration required")
    if path.with_suffix(".restore").exists():
        print("WARN unfinished calibration / arm locked")
    return not failures


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", required=True)
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--serial", required=True)
    parser.add_argument("--robot-id", required=True)
    parser.add_argument("--interface", default="wlan0")
    raise SystemExit(0 if check(**vars(parser.parse_args())) else 75)
