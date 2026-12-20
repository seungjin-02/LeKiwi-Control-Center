"""Network-only regression tests with an in-memory robot."""

import json
import threading
import unittest
from unittest.mock import patch
from websockets.sync.client import connect
from websockets.sync.server import serve
from websockets.exceptions import ConnectionClosed
from lekiwi_control_center.controller import Controller
from lekiwi_control_center.device import Demo
from lekiwi_control_center.server import session


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.control = Controller(Demo())
        self.server = serve(lambda ws: session(ws, self.control), "127.0.0.1", 0)
        self.url = "ws://127.0.0.1:" + str(self.server.socket.getsockname()[1])
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.addCleanup(self.server.shutdown)

    def initial(self, ws):
        return json.loads(ws.recv(timeout=2))

    def test_exclusive(self):
        with connect(self.url) as a:
            self.assertEqual(self.initial(a)["mode"], "idle")
            with connect(self.url) as b:
                self.assertIn("denied", self.initial(b))

    def test_automatic_connection_is_idle(self):
        with connect(self.url) as ws:
            state = self.initial(ws)
            self.assertEqual(state["mode"], "idle")
            self.assertFalse(state["torque"])
            self.assertFalse(self.control.base_on)
            self.assertFalse(any(state["axes"]))

    def test_replay(self):
        with connect(self.url) as ws:
            state = self.initial(ws)
            ws.send(json.dumps(dict(op="mode", mode="drive", stamp=state["stamp"] - 5)))
            result = json.loads(ws.recv(timeout=2))
            self.assertEqual(result["mode"], "idle")
            self.assertTrue(result["error"])

    def test_malformed_envelope_releases_owner_without_latching_fault(self):
        with connect(self.url) as ws:
            state = self.initial(ws)
            ws.send(json.dumps({"stamp": state["stamp"]}))
            with self.assertRaises(ConnectionClosed):
                ws.recv(timeout=2)
        with connect(self.url) as replacement:
            state = self.initial(replacement)
            self.assertFalse(state["fault"])
            self.assertEqual(state["mode"], "idle")

    def test_invalid_axis_payload_is_not_hardware_fault(self):
        with connect(self.url) as ws:
            state = self.initial(ws)
            ws.send(json.dumps({"op": "mode", "mode": "drive", "stamp": state["stamp"]}))
            state = self.initial(ws)
            ws.send(
                json.dumps({"op": "move", "mode": "drive", "axes": None, "stamp": state["stamp"]})
            )
            state = self.initial(ws)
            self.assertFalse(state["fault"])
            self.assertTrue(state["error"])
            self.assertFalse(any(state["axes"]))

    def test_malformed_envelope_stops_active_drive(self):
        with connect(self.url) as ws:
            state = self.initial(ws)
            ws.send(json.dumps({"op": "mode", "mode": "drive", "stamp": state["stamp"]}))
            state = self.initial(ws)
            ws.send(
                json.dumps(
                    {
                        "op": "move",
                        "mode": "drive",
                        "axes": [1, 0, 0, 0, 0, 0],
                        "stamp": state["stamp"],
                    }
                )
            )
            state = self.initial(ws)
            with self.control.lock:
                self.control.tick()
            self.assertTrue(any(self.control.device.wheels.values()))
            ws.send(json.dumps({"stamp": state["stamp"]}))
            with self.assertRaises(ConnectionClosed):
                ws.recv(timeout=2)
        self.assertFalse(any(self.control.device.wheels.values()))
        self.assertFalse(self.control.base_on)
        self.assertFalse(self.control.fault)

    def test_rejected_command_stop_failure_latches_fault(self):
        with connect(self.url) as ws:
            state = self.initial(ws)
            ws.send(json.dumps({"op": "mode", "mode": "drive", "stamp": state["stamp"]}))
            state = self.initial(ws)
            with patch.object(
                self.control.device, "drive", side_effect=TimeoutError("stop write failed")
            ):
                ws.send(
                    json.dumps(
                        {"op": "move", "mode": "drive", "axes": None, "stamp": state["stamp"]}
                    )
                )
                state = self.initial(ws)
            self.assertTrue(state["fault"])
            self.assertFalse(any(state["axes"]))
            self.assertFalse(self.control.base_on)
