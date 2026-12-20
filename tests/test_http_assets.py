"""HTTP asset allowlist and lifecycle are exercised without physical hardware."""

import threading
import unittest
from urllib.error import HTTPError
from urllib.request import urlopen

from websockets.sync.server import serve

from lekiwi_control_center.controller import Controller
from lekiwi_control_center.device import Demo
from lekiwi_control_center.server import page, session


class HttpAssetTests(unittest.TestCase):
    def setUp(self):
        self.control = Controller(Demo())
        self.server = serve(
            lambda ws: session(ws, self.control), "127.0.0.1", 0, process_request=page
        )
        self.url = f"http://127.0.0.1:{self.server.socket.getsockname()[1]}"
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.addCleanup(self.server.shutdown)

    def test_mobile_and_control_ui_are_present(self):
        with urlopen(self.url + "/mobile/", timeout=3) as response:
            body = response.read().decode("utf-8")
            self.assertEqual(response.status, 200)
            self.assertEqual(response.headers["Cache-Control"], "no-store")
            self.assertIn("2.0.7", body)
            self.assertIn("axisHint", body)
        with urlopen(self.url + "/app.js", timeout=3) as response:
            self.assertIn("joint-pads-locked", response.read().decode("utf-8"))

    def test_demo_artifacts_are_not_exposed(self):
        for path in ("/geometry.json", "/geometry.bin", "/view.js"):
            with self.assertRaises(HTTPError) as error:
                urlopen(self.url + path, timeout=3)
            self.assertEqual(error.exception.code, 404)
        with urlopen(self.url + "/mobile/", timeout=3) as response:
            body = response.read().decode("utf-8")
            for marker in ('id="scene"', 'id="example"', 'id="simulate"'):
                self.assertNotIn(marker, body)

    def test_unlisted_paths_are_not_exposed(self):
        for path in ("/device.py", "/../pyproject.toml", "/unknown"):
            with self.assertRaises(HTTPError) as error:
                urlopen(self.url + path, timeout=3)
            self.assertEqual(error.exception.code, 404)

    def test_controller_thread_can_stop(self):
        worker = threading.Thread(target=self.control.run)
        worker.start()
        with self.control.lock:
            self.control.closing = True
        worker.join(1)
        self.assertFalse(worker.is_alive())


if __name__ == "__main__":
    unittest.main()
