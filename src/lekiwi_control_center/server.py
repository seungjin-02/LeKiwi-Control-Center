"""Loopback/AP HTTP assets and request-response WebSocket transport."""

import json
from pathlib import Path
from http import HTTPStatus
from websockets.exceptions import ConnectionClosed
from .controller import clock

ROOT = Path(__file__).parent / "web"
MAX_COMMAND_AGE_S = 0.4
RECEIVE_TIMEOUT_S = 2


def parse_request(raw):
    """Reject malformed transport messages before touching controller state."""
    message = json.loads(raw)
    if not isinstance(message, dict) or not isinstance(message.get("op"), str):
        raise ValueError("Invalid command envelope")
    stamp = message.get("stamp")
    if type(stamp) not in (int, float) or not -float("inf") < stamp < float("inf"):
        raise ValueError("Invalid state timestamp")
    return message


def page(conn, request):
    if request.path == "/control":
        return None
    files = {
        "/": "index.html",
        "/mobile/": "index.html",
        "/app.js": "app.js",
        "/style.css": "style.css",
    }
    files.update({"/" + name: name for name in ("icon.svg", "calibration.js")})
    if request.path not in files:
        return conn.respond(HTTPStatus.NOT_FOUND, "404")
    name = files[request.path]
    response = conn.respond(HTTPStatus.OK, "")
    response.body = (ROOT / name).read_bytes()
    del response.headers["Content-Length"]
    response.headers["Content-Length"] = str(len(response.body))
    del response.headers["Content-Type"]
    response.headers["Content-Type"] = {
        "html": "text/html",
        "js": "text/javascript",
        "svg": "image/svg+xml",
        "css": "text/css",
    }[name.split(".")[-1]] + "; charset=utf-8"
    response.headers["Cache-Control"] = "no-store"
    response.headers["X-Frame-Options"] = "DENY"
    return response


def session(ws, control):
    try:
        with control.lock:
            if control.closing:
                return
            denied = control.owner is not None
            if not denied:
                control.owner = ws
                control.last = clock()
                state = control.state()
        if denied:
            ws.send('{"denied":"다른 기기가 제어 중입니다"}')
            return
        while True:
            ws.send(json.dumps(state, allow_nan=False))
            msg = parse_request(ws.recv(timeout=RECEIVE_TIMEOUT_S))
            with control.lock:
                if control.owner is not ws:
                    return
                try:
                    now = clock()
                    if msg["stamp"] != state["stamp"] or now - state["stamp"] > MAX_COMMAND_AGE_S:
                        control.stop()
                        control.error = "응답 지연 · 입력 폐기"
                        control.health.note(control.error)
                    else:
                        control.last = now
                        if msg["op"] in ("move", "return_pose"):
                            control.motion_time = now
                        control.command(msg)
                except ValueError as exc:
                    try:
                        control.stop()
                    except Exception as stop_error:
                        control.fail(stop_error)
                    else:
                        control.error = str(exc)
                        control.health.note("입력 거부 · " + type(exc).__name__)
                except Exception as exc:
                    control.fail(exc)
                state = control.state()
    except (ConnectionClosed, TimeoutError, KeyError, ValueError, TypeError, AttributeError):
        pass
    finally:
        with control.lock:
            if control.owner is ws:
                try:
                    control.release()
                except Exception as exc:
                    control.fail(exc)
