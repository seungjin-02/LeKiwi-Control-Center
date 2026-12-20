"""Command-line entry point for the physical robot."""

import argparse
import json
import logging
import signal
import threading
from websockets.sync.server import serve
from .device import Pi
from .controller import Controller
from .server import page, session
from . import __version__


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--serial", required=True)
    parser.add_argument("--robot-id", required=True)
    parser.add_argument("--probe", action="store_true", help="read-only motor check, then exit")
    parser.add_argument("--interface", default="wlan0")
    args = parser.parse_args()
    if args.host in ("0.0.0.0", "::"):
        parser.error("AP의 개별 IPv4 주소를 지정하세요")
    from .preflight import check

    if not check(args.host, args.port, args.serial, args.robot_id, args.interface):
        raise SystemExit(75)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s", force=True)
    logging.getLogger("websockets").setLevel(logging.CRITICAL)
    device = Pi(args.serial, args.robot_id)
    control = Controller(device)
    if args.probe:
        try:
            control.health.scan(device, False)
            print(json.dumps(control.health.sample), "calibrated=", device.calibrated)
        finally:
            device.bus.disconnect(disable_torque=False)
        return
    origin = f"http://{args.host}:{args.port}"

    def shutdown(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, shutdown)
    print(f"LeKiwi {__version__}", "LIVE", origin + "/mobile/", flush=True)
    worker = threading.Thread(target=control.run, name="robot-control", daemon=True)
    worker.start()
    try:
        with serve(
            lambda ws: session(ws, control),
            args.host,
            args.port,
            origins=[origin],
            process_request=page,
            max_size=2048,
            compression=None,
            close_timeout=1,
        ) as server:
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        with control.lock:
            control.closing = True
            try:
                control.release()
            finally:
                if device.live:
                    device.bus.disconnect(disable_torque=False)
        worker.join(timeout=2)


if __name__ == "__main__":
    main()
