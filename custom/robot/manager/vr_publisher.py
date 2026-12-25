"""Run the official VR publisher in the robotis-applications container."""

from __future__ import annotations

import subprocess
import threading
import time
from collections import deque
from typing import Any


CONTAINER = "robotis-applications"
MODELS = {"sg2", "sh5"}

# Runs inside the container. Killing `docker exec` does not stop the process it
# started, so this supervisor stops the launch when its stdin closes: on Stop,
# and also if the console exits or crashes.
SUPERVISOR = r"""
import os, select, signal, subprocess, sys
if subprocess.run(["pgrep", "-f", "[v]r_publisher_"], stdout=subprocess.DEVNULL).returncode == 0:
    sys.exit("A VR publisher is already running in this container. Stop it first.")
# The launch must not inherit an ignored SIGINT.
signal.signal(signal.SIGINT, signal.default_int_handler)
child = subprocess.Popen(sys.argv[1:], stdin=subprocess.DEVNULL, start_new_session=True)
try:
    while child.poll() is None:
        if select.select([sys.stdin], [], [], 0.5)[0]:
            break
finally:
    for stop_signal in (signal.SIGINT, signal.SIGKILL):
        try:
            os.killpg(child.pid, stop_signal)
            child.wait(timeout=8)
        except ProcessLookupError:
            break
        except subprocess.TimeoutExpired:
            pass
sys.exit(child.wait())
"""


class VrPublisher:
    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._process: subprocess.Popen[str] | None = None
        self._reader: threading.Thread | None = None
        self._lines: deque[str] = deque(maxlen=300)
        self._model: str | None = None
        self._started_at = 0.0

    def _running(self) -> bool:
        return bool(self._process and self._process.poll() is None)

    def state(self) -> dict[str, Any]:
        with self._lock:
            running = self._running()
            return {
                "running": running,
                "model": self._model if running else None,
                "started_at": self._started_at if running else None,
            }

    def logs(self) -> dict[str, Any]:
        with self._lock:
            return {**self.state(), "role": "vr_publisher", "lines": list(self._lines)}

    def start(self, model: str, settle_seconds: float = 3.0) -> None:
        if model not in MODELS:
            raise ValueError("Unknown VR model.")
        with self._lock:
            if self._running():
                return
            # bash -i loads the container's own ROS and vuer environment, as the `vr` alias does.
            command = [
                "docker", "exec", "-i", CONTAINER,
                "bash", "-ic", 'exec python3 -u -c "$0" "$@"', SUPERVISOR,
                "ros2", "launch", "robotis_vuer", "vr.launch.py", f"model:={model}",
            ]
            self._lines = deque(maxlen=300)
            process = subprocess.Popen(
                command,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
            )
            self._process = process
            self._model = model
            self._started_at = time.time()
            self._reader = threading.Thread(target=self._read, args=(process, self._lines), daemon=True)
            self._reader.start()
        # Report an immediate failure (bad launch, port in use) instead of "started".
        try:
            process.wait(timeout=settle_seconds)
        except subprocess.TimeoutExpired:
            return
        self._reader.join(timeout=1)
        detail = next((line for line in reversed(self._lines) if line.strip()), "no output")
        raise RuntimeError(f"The VR publisher exited during startup: {detail}")

    @staticmethod
    def _read(process: subprocess.Popen[str], lines: deque[str]) -> None:
        try:
            for line in process.stdout or ():
                lines.append(line.rstrip("\r\n"))
        except (OSError, ValueError):
            pass

    def stop(self) -> None:
        with self._lock:
            process = self._process
            if not process or process.poll() is not None:
                return
            try:
                process.stdin.close()
            except OSError:
                pass
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
                raise RuntimeError(
                    f"The VR publisher did not confirm it stopped. Check the {CONTAINER} container."
                )
