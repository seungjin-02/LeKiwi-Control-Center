"""Exercise the production mobile UI against an isolated in-memory test device."""

from pathlib import Path
import os
import shutil
import subprocess
import threading
from tempfile import TemporaryDirectory

from websockets.sync.server import serve
from lekiwi_control_center.controller import Controller
from lekiwi_control_center.device import Demo
from lekiwi_control_center.server import page, session


def main() -> None:
    root = Path(__file__).resolve().parents[1]
    playwright = shutil.which("playwright-cli.cmd") or shutil.which("playwright-cli")
    if playwright is None:
        raise SystemExit("Install Playwright CLI: npm install -g @playwright/cli@0.1.21")
    device = Demo()
    device.calibrated = True
    device.q = device.calibration_center.copy()
    control = Controller(device)
    worker = threading.Thread(target=control.run, daemon=True)
    worker.start()
    with serve(lambda ws: session(ws, control), "127.0.0.1", 0, process_request=page) as server:
        server_thread = threading.Thread(target=server.serve_forever, daemon=True)
        server_thread.start()
        port = server.socket.getsockname()[1]
        browser = [playwright, f"-s=lekiwi-e2e-{os.getpid()}"]
        try:
            subprocess.run(
                browser + ["open", f"http://127.0.0.1:{port}/", "--browser=chrome"],
                cwd=root,
                check=True,
            )
            # Playwright CLI evaluates a function expression, so remove the formatter's
            # trailing statement terminator before handing it to the CLI.
            source = (root / "tools/mobile_e2e.js").read_text(encoding="utf-8")
            with TemporaryDirectory() as temporary:
                snippet = Path(temporary) / "mobile_e2e.js"
                snippet.write_text(source.rstrip().removesuffix(";") + "\n", encoding="utf-8")
                subprocess.run(
                    browser + ["run-code", f"--filename={snippet}"], cwd=root, check=True
                )
        finally:
            subprocess.run(browser + ["close"], cwd=root, check=False)
            with control.lock:
                control.closing = True
                control.release()
            server.shutdown()
            worker.join(timeout=2)
            server_thread.join(timeout=2)


if __name__ == "__main__":
    main()
