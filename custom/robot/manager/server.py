#!/usr/bin/env python3
"""Small host-side web manager for the ROBOTIS AI Worker robot."""

from __future__ import annotations

import argparse
import importlib.metadata
import http.server
import json
import math
import mimetypes
import os
import platform
import queue
import re
import secrets
import shutil
import signal
import socket
import ssl
import subprocess
import struct
import tempfile
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any

from vr_publisher import CONTAINER as VR_CONTAINER, MODELS as VR_MODELS, VrPublisher


MANAGER_DIR = Path(__file__).resolve().parent
REPO_ROOT = MANAGER_DIR.parents[2]
STATIC_DIR = MANAGER_DIR / "static"
VIDEO_DIR = REPO_ROOT / "custom/shared/record/videos"
AGENT_IN_CONTAINER = "/root/ros2_ws/src/ai_worker/custom/robot/manager/container_agent.py"
AI_WORKER = "ai_worker"
ZENOH_NAMES = ("zenoh_daemon", "zenoh-daemon", "rmw_zenoh")
FOXGLOVE_PORT = 8765
MANAGER_VERSION = "0.1.0"
JOINT_PRESETS_FILE = REPO_ROOT / "custom/robot/manager/state/joint_presets.json"
ALLOWED_PRESET_PROFILES = {"sg2", "sh5", "sg2l_sh5r"}
ALLY_GYRO_BRIDGE_PORT = 26761
INTERNET_CHECK_URL = "https://connectivitycheck.gstatic.com/generate_204"
INTERNET_CHECK_INTERVAL = 30.0
INTERNET_CHECK_TIMEOUT = 2.5


class ManagerError(RuntimeError):
    pass


class RosAgentClient:
    """Request/response channel to the RCLPY agent running inside ai_worker."""

    def __init__(self, owner: "ManagerBackend") -> None:
        self.owner = owner
        self.process: subprocess.Popen[str] | None = None
        self._lock = threading.RLock()
        self._write_lock = threading.Lock()
        self._next_id = 0
        self._pending: dict[int, queue.Queue[dict[str, Any]]] = {}
        self._stderr: list[str] = []
        self._closing = False

    def _start_locked(self) -> None:
        if self.process and self.process.poll() is None:
            return
        if self.process:
            self._close_streams(self.process)
            self.process = None
        worker = self.owner.container_state(AI_WORKER)
        if not worker["running"]:
            raise ManagerError("The ai_worker container is stopped. Start a bringup action before requesting ROS data.")
        shell_command = (
            "source /opt/ros/jazzy/setup.bash && "
            "source /root/ros2_ws/install/setup.bash && "
            "export RMW_IMPLEMENTATION=rmw_zenoh_cpp && "
            "export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30} && "
            f"exec python3 -u {AGENT_IN_CONTAINER}"
        )
        try:
            process = subprocess.Popen(
                ["docker", "exec", "-i", AI_WORKER, "bash", "-c", shell_command],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                bufsize=1,
            )
        except FileNotFoundError as exc:
            raise ManagerError("Docker CLI was not found on the Robot PC.") from exc
        self.process = process
        threading.Thread(target=self._read_responses, args=(process,), daemon=True).start()
        threading.Thread(target=self._read_errors, args=(process,), daemon=True).start()

    @staticmethod
    def _close_streams(process: subprocess.Popen[str]) -> None:
        for stream in (process.stdin, process.stdout, process.stderr):
            if stream:
                try:
                    stream.close()
                except OSError:
                    pass

    def _read_responses(self, process: subprocess.Popen[str]) -> None:
        if process.stdout is None:
            return
        for line in process.stdout:
            try:
                response = json.loads(line)
            except json.JSONDecodeError:
                with self._lock:
                    self._stderr.append(line.rstrip())
                    self._stderr = self._stderr[-100:]
                continue
            request_id = response.get("id")
            with self._lock:
                waiter = self._pending.get(request_id)
            if waiter:
                waiter.put(response)

    def _read_errors(self, process: subprocess.Popen[str]) -> None:
        if process.stderr is None:
            return
        for line in process.stderr:
            with self._lock:
                self._stderr.append(line.rstrip())
                self._stderr = self._stderr[-100:]

    def call(self, operation: str, timeout: float = 8.0, **values: Any) -> Any:
        with self._lock:
            if operation != "shutdown":
                if self._closing:
                    raise ManagerError("The manager is shutting down.")
                self._start_locked()
            process = self.process
            if not process or process.poll() is not None or process.stdin is None:
                details = "\n".join(self._stderr[-8:])
                raise ManagerError("The ROS bridge did not start." + (f"\n{details}" if details else ""))
            self._next_id += 1
            request_id = self._next_id
            waiter: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=1)
            self._pending[request_id] = waiter
        payload = {"id": request_id, "op": operation, **values}
        try:
            with self._write_lock:
                process.stdin.write(json.dumps(payload, separators=(",", ":")) + "\n")
                process.stdin.flush()
            deadline = time.monotonic() + timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    with self._lock:
                        details = "\n".join(self._stderr[-8:])
                    message = f"ROS bridge request '{operation}' timed out."
                    if details:
                        message += f"\n{details}"
                    raise ManagerError(message)
                try:
                    response = waiter.get(timeout=min(remaining, 0.25))
                    break
                except queue.Empty:
                    if process.poll() is not None:
                        with self._lock:
                            details = "\n".join(self._stderr[-8:])
                        message = f"ROS bridge process exited during request '{operation}'."
                        if details:
                            message += f"\n{details}"
                        raise ManagerError(message)
        except (BrokenPipeError, OSError) as exc:
            raise ManagerError("The ROS bridge connection closed.") from exc
        finally:
            with self._lock:
                self._pending.pop(request_id, None)
        if not response.get("ok"):
            raise ManagerError(str(response.get("error", "ROS bridge request failed.")))
        return response.get("result")

    def is_running(self) -> bool:
        with self._lock:
            return bool(self.process and self.process.poll() is None)

    def diagnostic_lines(self) -> list[str]:
        with self._lock:
            return list(self._stderr[-20:])

    def close(self) -> None:
        with self._lock:
            self._closing = True
            process = self.process
        if not process or process.poll() is not None:
            return
        try:
            self.call("shutdown", timeout=155)
        except ManagerError as exc:
            print(f"ROS bridge shutdown: {exc}", flush=True)
        try:
            if process.stdin:
                process.stdin.close()
            process.wait(timeout=5)
        except (OSError, subprocess.TimeoutExpired):
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
        with self._lock:
            if self.process is process:
                self.process = None
            self._close_streams(process)


class ManagerBackend:
    _internet_lock = threading.Lock()
    _internet_cache_until = 0.0
    _internet_cache: dict[str, Any] = {
        "connected": None,
        "status": "Checking",
        "detail": "Internet status has not been checked yet.",
        "checked_at": None,
    }

    def __init__(self) -> None:
        self.agent = RosAgentClient(self)
        self.vr_publisher = VrPublisher()
        self._lock = threading.RLock()

    @classmethod
    def _internet_status(cls) -> dict[str, Any]:
        now = time.monotonic()
        with cls._internet_lock:
            if now < cls._internet_cache_until:
                return dict(cls._internet_cache)

            request = urllib.request.Request(
                INTERNET_CHECK_URL,
                headers={"User-Agent": "CustomRobotManager/1.0"},
            )
            try:
                with urllib.request.urlopen(request, timeout=INTERNET_CHECK_TIMEOUT) as response:
                    connected = response.status == 204
                    detail = (
                        "Robot PC reached the internet check endpoint over HTTPS."
                        if connected
                        else f"Internet check endpoint returned HTTP {response.status}; expected HTTP 204."
                    )
            except (OSError, urllib.error.URLError, TimeoutError, ValueError) as exc:
                connected = False
                reason = getattr(exc, "reason", exc)
                detail = f"Robot PC could not reach the internet check endpoint: {reason}"

            cls._internet_cache = {
                "connected": connected,
                "status": "Connected" if connected else "No access",
                "detail": detail,
                "checked_at": time.time(),
            }
            cls._internet_cache_until = time.monotonic() + INTERNET_CHECK_INTERVAL
            return dict(cls._internet_cache)

    def joint_presets(self) -> dict[str, Any]:
        with self._lock:
            try:
                value = json.loads(JOINT_PRESETS_FILE.read_text())
            except FileNotFoundError:
                value = {"presets": []}
            except (OSError, json.JSONDecodeError) as exc:
                raise ManagerError(f"Could not read saved joint poses: {exc}") from exc
        presets = value.get("presets", []) if isinstance(value, dict) else []
        return {"presets": presets if isinstance(presets, list) else []}

    def save_joint_preset(self, values: dict[str, Any]) -> dict[str, Any]:
        name = str(values.get("name", "")).strip()
        profile = str(values.get("profile", ""))
        positions = values.get("positions")
        if not name or len(name) > 40 or any(ord(character) < 32 for character in name):
            raise ValueError("Preset name must be 1–40 printable characters.")
        if profile not in ALLOWED_PRESET_PROFILES:
            raise ValueError("Choose a supported robot profile for this preset.")
        if not isinstance(positions, dict) or not positions or len(positions) > 80:
            raise ValueError("Preset must contain at least one joint position.")
        normalized: dict[str, float] = {}
        for joint, position in positions.items():
            if not isinstance(joint, str) or len(joint) > 100:
                raise ValueError("Preset contains an invalid joint name.")
            if isinstance(position, bool):
                raise ValueError(f"Preset position for {joint} must be numeric.")
            try:
                numeric_position = float(position)
            except (TypeError, ValueError):
                raise ValueError(f"Preset position for {joint} must be numeric.") from None
            if not (numeric_position == numeric_position and abs(numeric_position) != float("inf")):
                raise ValueError(f"Preset position for {joint} must be finite.")
            normalized[joint] = numeric_position

        with self._lock:
            presets = self.joint_presets()["presets"]
            presets = [
                preset for preset in presets
                if not (isinstance(preset, dict) and preset.get("name") == name and preset.get("profile") == profile)
            ]
            presets.append({"name": name, "profile": profile, "positions": normalized})
            presets.sort(key=lambda preset: (str(preset.get("profile", "")), str(preset.get("name", "")).casefold()))
            temporary_path: Path | None = None
            try:
                JOINT_PRESETS_FILE.parent.mkdir(parents=True, exist_ok=True)
                with tempfile.NamedTemporaryFile(
                    mode="w", encoding="utf-8", dir=JOINT_PRESETS_FILE.parent,
                    prefix="joint_presets.", suffix=".tmp", delete=False,
                ) as stream:
                    temporary_path = Path(stream.name)
                    stream.write(json.dumps({"presets": presets}, indent=2, allow_nan=False) + "\n")
                os.chmod(temporary_path, 0o600)
                os.replace(temporary_path, JOINT_PRESETS_FILE)
            except OSError as exc:
                if temporary_path:
                    try:
                        temporary_path.unlink(missing_ok=True)
                    except OSError:
                        pass
                raise ManagerError(f"Could not save joint poses: {exc}") from exc
        return {"saved": True, "name": name, "profile": profile}

    def delete_joint_preset(self, values: dict[str, Any]) -> dict[str, Any]:
        name = str(values.get("name", "")).strip()
        profile = str(values.get("profile", ""))
        if not name or profile not in ALLOWED_PRESET_PROFILES:
            raise ValueError("Choose a saved pose and robot profile.")
        with self._lock:
            presets = self.joint_presets()["presets"]
            remaining = [
                preset for preset in presets
                if not (isinstance(preset, dict) and preset.get("name") == name and preset.get("profile") == profile)
            ]
            if len(remaining) == len(presets):
                raise ValueError("Saved pose was not found.")
            temporary_path: Path | None = None
            try:
                JOINT_PRESETS_FILE.parent.mkdir(parents=True, exist_ok=True)
                with tempfile.NamedTemporaryFile(
                    mode="w", encoding="utf-8", dir=JOINT_PRESETS_FILE.parent,
                    prefix="joint_presets.", suffix=".tmp", delete=False,
                ) as stream:
                    temporary_path = Path(stream.name)
                    stream.write(json.dumps({"presets": remaining}, indent=2, allow_nan=False) + "\n")
                os.chmod(temporary_path, 0o600)
                os.replace(temporary_path, JOINT_PRESETS_FILE)
            except OSError as exc:
                if temporary_path:
                    try:
                        temporary_path.unlink(missing_ok=True)
                    except OSError:
                        pass
                raise ManagerError(f"Could not delete saved pose: {exc}") from exc
        return {"deleted": True, "name": name, "profile": profile}

    @staticmethod
    def _read_text(path: str) -> str:
        try:
            return Path(path).read_text(errors="replace")
        except OSError:
            return ""

    @classmethod
    def _host_snapshot(cls) -> dict[str, Any]:
        os_release: dict[str, str] = {}
        try:
            os_release = platform.freedesktop_os_release()
        except (AttributeError, OSError):
            for line in cls._read_text("/etc/os-release").splitlines():
                key, separator, value = line.partition("=")
                if separator:
                    os_release[key] = value.strip().strip('"')

        cpu_model = "Unknown"
        for line in cls._read_text("/proc/cpuinfo").splitlines():
            if line.lower().startswith(("model name", "hardware")):
                _, _, cpu_model = line.partition(":")
                cpu_model = cpu_model.strip()
                break

        memory: dict[str, int] = {}
        for line in cls._read_text("/proc/meminfo").splitlines():
            parts = line.split()
            if len(parts) >= 2 and parts[0].rstrip(":") in {"MemTotal", "MemAvailable"}:
                try:
                    memory[parts[0].rstrip(":")] = int(parts[1]) * 1024
                except ValueError:
                    pass
        total_memory = memory.get("MemTotal")
        available_memory = memory.get("MemAvailable")
        used_memory = total_memory - available_memory if total_memory and available_memory is not None else None

        try:
            disk = shutil.disk_usage(REPO_ROOT)
            storage = {"total": disk.total, "free": disk.free, "used": disk.used}
        except OSError:
            storage = {"total": None, "free": None, "used": None}

        temperatures: list[float] = []
        for temperature_path in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
            try:
                with temperature_path.open("rb") as stream:
                    raw_value = stream.read()
                if not isinstance(raw_value, (bytes, bytearray)) or not raw_value.strip():
                    continue
                raw_temperature = int(raw_value.strip())
                temperatures.append(raw_temperature / 1000 if raw_temperature > 1000 else float(raw_temperature))
            except (OSError, TypeError, ValueError):
                continue
        try:
            load_1m = os.getloadavg()[0]
        except OSError:
            load_1m = None

        return {
            "hostname": platform.node() or "Unknown",
            "os": os_release.get("PRETTY_NAME", platform.platform()),
            "architecture": platform.machine(),
            "cpu_model": cpu_model,
            "cpu_count": os.cpu_count(),
            "load_1m": load_1m,
            "memory": {
                "total": total_memory,
                "used": used_memory,
                "available": available_memory,
                "percent": (used_memory / total_memory * 100) if total_memory and used_memory is not None else None,
            },
            "storage": {
                **storage,
                "percent": (storage["used"] / storage["total"] * 100) if storage["total"] else None,
            },
            "temperature_c": max(temperatures) if temperatures else None,
        }

    @staticmethod
    def _git(args: list[str]) -> str:
        try:
            result = subprocess.run(
                ["git", "--no-optional-locks", "-C", str(REPO_ROOT), *args],
                capture_output=True,
                text=True,
                timeout=3,
                check=False,
            )
        except (FileNotFoundError, subprocess.TimeoutExpired):
            return ""
        return result.stdout.strip() if result.returncode == 0 else ""

    def _source_version(self) -> dict[str, Any]:
        branch = self._git(["rev-parse", "--abbrev-ref", "HEAD"])
        commit = self._git(["rev-parse", "--short=12", "HEAD"])
        upstream = self._git(["rev-parse", "--abbrev-ref", "--symbolic-full-name", "@{upstream}"])
        custom_changes = self._git(["status", "--short", "--untracked-files=normal", "--", "custom"])
        ahead: int | None = None
        behind: int | None = None
        if upstream:
            counts = self._git(["rev-list", "--left-right", "--count", f"HEAD...{upstream}"])
            try:
                ahead_text, behind_text = counts.split()
                ahead, behind = int(ahead_text), int(behind_text)
            except (ValueError, TypeError):
                pass

        if not branch or not commit:
            update_status = "Git revision unavailable"
        elif not upstream:
            update_status = "No tracking branch"
        elif behind is None:
            update_status = "Comparison unavailable"
        elif behind:
            update_status = f"{behind} commit(s) behind last fetched ref"
        elif ahead:
            update_status = f"Current at last fetch; {ahead} local commit(s) ahead"
        else:
            update_status = "Current at last fetched ref"

        return {
            "branch": branch or "Unknown",
            "commit": commit or "Unknown",
            "upstream": upstream,
            "ahead": ahead,
            "behind": behind,
            "custom_changes": len(custom_changes.splitlines()),
            "update_status": update_status,
        }

    def dashboard(self) -> dict[str, Any]:
        host = self._host_snapshot()
        source = self._source_version()
        docker_status: dict[str, Any] = {"available": False, "server_version": None, "error": None}
        containers: list[dict[str, str]] = []
        image: dict[str, str] = {}
        try:
            engine = self._docker(["version", "--format", "{{.Server.Version}}"], timeout=5)
            if engine.returncode == 0:
                docker_status = {"available": True, "server_version": engine.stdout.strip(), "error": None}
            else:
                docker_status["error"] = engine.stderr.strip() or "Docker engine is unavailable."
            listing = self._docker([
                "ps", "-a", "--format", "{{.Names}}|{{.Image}}|{{.Status}}|{{.State}}"
            ], timeout=8)
            if listing.returncode == 0:
                for line in listing.stdout.splitlines():
                    parts = line.split("|", 3)
                    if len(parts) == 4:
                        containers.append({"name": parts[0], "image": parts[1], "status": parts[2], "state": parts[3]})
                containers.sort(key=lambda container: (container["state"] != "running", container["name"].lower()))
            worker_inspect = self._docker(["inspect", AI_WORKER], timeout=5)
            if worker_inspect.returncode == 0:
                details = json.loads(worker_inspect.stdout)[0]
                config = details.get("Config", {})
                image = {
                    "tag": str(config.get("Image", "Unknown")),
                    "id": str(details.get("Image", "Unknown")).removeprefix("sha256:")[:16],
                    "state": str(details.get("State", {}).get("Status", "unknown")),
                }
        except (ManagerError, json.JSONDecodeError, IndexError, TypeError) as exc:
            docker_status["error"] = str(exc)

        cyclo_version = "Not installed in this Python environment"
        for package in ("cyclo-manager", "cyclo_manager"):
            try:
                cyclo_version = importlib.metadata.version(package)
                break
            except importlib.metadata.PackageNotFoundError:
                continue

        if source["behind"] is not None:
            source_update = source["update_status"]
        else:
            source_update = "Local Git comparison unavailable"
        return {
            "host": host,
            "internet": self._internet_status(),
            "docker": docker_status,
            "containers": containers,
            "source": source,
            "versions": [
                {
                    "component": "AI Worker source",
                    "installed": f"{source['branch']} · {source['commit']}",
                    "update_status": source_update,
                },
                {
                    "component": "AI Worker image",
                    "installed": f"{image.get('tag', 'Not found')} · {image.get('id', 'Unknown')}",
                    "update_status": f"Container {image.get('state', 'not found')}; registry not checked",
                },
                {
                    "component": "Cyclo Manager",
                    "installed": cyclo_version,
                    "update_status": "Package index not checked",
                },
                {
                    "component": "Custom Robot Manager",
                    "installed": MANAGER_VERSION,
                    "update_status": f"{source['custom_changes']} custom file(s) modified" if source["custom_changes"] else "Custom source clean",
                },
            ],
        }

    def robot_model(self) -> dict[str, Any]:
        return self.agent.call("robot_model", timeout=10)

    def robot_mesh(self, uri: str) -> bytes:
        result = self.agent.call("mesh_asset", timeout=35, uri=uri)
        import base64

        try:
            return base64.b64decode(result["data"], validate=True)
        except (KeyError, TypeError, ValueError) as exc:
            raise ManagerError("The ROS bridge returned an invalid robot mesh.") from exc

    @staticmethod
    def _docker(args: list[str], timeout: float = 10.0) -> subprocess.CompletedProcess[str]:
        try:
            return subprocess.run(
                ["docker", *args],
                capture_output=True,
                text=True,
                timeout=timeout,
                check=False,
            )
        except FileNotFoundError as exc:
            raise ManagerError("Docker CLI was not found on the Robot PC.") from exc
        except subprocess.TimeoutExpired as exc:
            raise ManagerError("Docker did not respond in time.") from exc

    def container_state(self, name: str) -> dict[str, Any]:
        result = self._docker(["inspect", "--format", "{{.State.Running}}", name])
        if result.returncode != 0:
            error = result.stderr.strip()
            lowered_error = error.lower()
            if any(marker in lowered_error for marker in ("no such object", "no such container", "not found")):
                return {"exists": False, "running": False, "name": name}
            raise ManagerError(error or f"Could not inspect Docker container {name}.")
        running = result.stdout.strip().lower() == "true"
        return {"exists": True, "running": running, "name": name}

    def find_zenoh_container(self) -> str | None:
        result = self._docker(["ps", "-a", "--format", "{{.Names}}"])
        if result.returncode != 0:
            raise ManagerError(result.stderr.strip() or "Could not list Docker containers.")
        found = {line.strip() for line in result.stdout.splitlines() if line.strip()}
        return next((name for name in ZENOH_NAMES if name in found), None)

    def ensure_worker(self) -> None:
        state = self.container_state(AI_WORKER)
        if not state["exists"]:
            raise ManagerError("The ai_worker Docker container does not exist on this Robot PC.")
        if state["running"]:
            return
        result = self._docker(["start", AI_WORKER], timeout=30)
        if result.returncode != 0:
            raise ManagerError(result.stderr.strip() or "Could not start ai_worker.")
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            if self.container_state(AI_WORKER)["running"]:
                return
            time.sleep(0.25)
        raise ManagerError("ai_worker did not reach the running state.")

    def zenoh_state(self, container: str | None, ros_state: dict[str, Any] | None) -> dict[str, Any]:
        if container:
            state = self.container_state(container)
            return {**state, "managed_by": "docker", "required": True}
        if ros_state is not None:
            process = ros_state.get("processes", {}).get("zenoh", {})
            return {
                "exists": True,
                "running": bool(process.get("running")),
                "name": "zenohd in ai_worker",
                "managed_by": "manager",
                "required": True,
            }
        return {"exists": False, "running": False, "name": "Zenoh daemon", "required": True}

    def ensure_zenoh(self) -> dict[str, Any]:
        container = self.find_zenoh_container()
        if container:
            state = self.container_state(container)
            if not state["running"]:
                result = self._docker(["start", container], timeout=30)
                if result.returncode != 0:
                    raise ManagerError(result.stderr.strip() or "Could not start the Zenoh daemon container.")
            return {"running": True, "name": container, "managed_by": "docker"}
        self.ensure_worker()
        result = self.agent.call("start_zenoh", timeout=8)
        return {**result, "name": "zenohd in ai_worker", "managed_by": "manager"}

    def status(self) -> dict[str, Any]:
        worker = self.container_state(AI_WORKER)
        zenoh_container = self.find_zenoh_container()
        ros_state: dict[str, Any] | None = None
        agent_error: str | None = None
        if worker["running"]:
            try:
                ros_state = self.agent.call("state", timeout=8)
            except ManagerError as exc:
                agent_error = str(exc)
        return {
            "ai_worker": worker,
            "zenoh": self.zenoh_state(zenoh_container, ros_state),
            "zenoh_container": zenoh_container,
            "vr_publisher": self.vr_publisher.state(),
            "ros": ros_state,
            "ros_agent_running": self.agent.is_running(),
            "ros_agent_error": agent_error,
            "ros_agent_logs": self.agent.diagnostic_lines(),
        }

    def start_follower(self, values: dict[str, Any]) -> Any:
        self.ensure_zenoh()
        self.ensure_worker()
        return self.agent.call("start_follower", timeout=12, **values)

    def start_vr(self, model: str) -> dict[str, Any]:
        if self.vr_publisher.state()["running"]:
            raise ManagerError("VR is already running. Stop it before starting it again.")
        container = self.container_state(VR_CONTAINER)
        if not container["exists"]:
            raise ManagerError(f"The {VR_CONTAINER} container does not exist on this Robot PC.")
        if not container["running"]:
            result = self._docker(["start", VR_CONTAINER], timeout=30)
            if result.returncode != 0:
                raise ManagerError(result.stderr.strip() or f"Could not start {VR_CONTAINER}.")
        self.ensure_zenoh()
        self.ensure_worker()
        self.agent.call("start_vr_controller", timeout=12, model=model)
        try:
            self.vr_publisher.start(model)
        except (OSError, RuntimeError) as exc:
            self.agent.call("stop_vr_controller", timeout=20)
            raise ManagerError(str(exc)) from exc
        return {"running": True, "model": model}

    def stop_vr(self) -> dict[str, Any]:
        # Stop the motion controller first so arm commands end before the headset feed does.
        errors = []
        if self.agent.is_running() or self.container_state(AI_WORKER)["running"]:
            try:
                self.agent.call("stop_vr_controller", timeout=20)
            except ManagerError as exc:
                errors.append(str(exc))
        try:
            self.vr_publisher.stop()
        except RuntimeError as exc:
            errors.append(str(exc))
        if errors:
            raise ManagerError(" ".join(errors))
        return {"running": False}

    def stop_follower(self) -> dict[str, Any]:
        try:
            self.stop_vr()
        except ManagerError as exc:
            # A VR cleanup failure must never keep the follower running.
            print(f"[custom-manager] VR stop failed while stopping the follower: {exc}", flush=True)
        if not self.agent.is_running() and not self.container_state(AI_WORKER)["running"]:
            return {"stopped": True, "already_stopped": True}
        leader = self.agent.call("stop_leader", timeout=20)
        follower = self.agent.call("stop_follower", timeout=25)
        return {"leader": leader, "follower": follower}

    def start_moveit(self) -> dict[str, Any]:
        if not self.container_state(AI_WORKER)["running"]:
            raise ManagerError("Start the ai_worker container and follower before MoveIt.")
        return self.agent.call("start_moveit", timeout=8)

    def stop_moveit(self) -> dict[str, Any]:
        if not self.agent.is_running() and not self.container_state(AI_WORKER)["running"]:
            return {"running": False, "already_stopped": True}
        return self.agent.call("stop_moveit", timeout=15)

    def start_leader(self) -> Any:
        self.ensure_zenoh()
        self.ensure_worker()
        return self.agent.call("start_leader", timeout=12)

    def stop_leader(self) -> Any:
        if not self.agent.is_running() and not self.container_state(AI_WORKER)["running"]:
            return {"running": False, "role": "leader", "already_stopped": True}
        return self.agent.call("stop_leader", timeout=20)

    def start_zenoh(self) -> Any:
        return self.ensure_zenoh()

    def stop_zenoh(self) -> Any:
        worker_running = self.container_state(AI_WORKER)["running"]
        ros_state = self.agent.call("state", timeout=5) if self.agent.is_running() or worker_running else None
        if ros_state:
            processes = ros_state.get("processes", {})
            if any(processes.get(role, {}).get("running") for role in ("follower", "leader")):
                raise ManagerError("Stop the follower and LG2 leader before stopping Zenoh.")
        container = self.find_zenoh_container()
        if container:
            result = self._docker(["stop", container], timeout=25)
            if result.returncode != 0:
                raise ManagerError(result.stderr.strip() or "Could not stop the Zenoh daemon container.")
            return {"stopped": True, "name": container}
        if not self.agent.is_running() and not worker_running:
            return {"stopped": True, "already_stopped": True}
        result = self.agent.call("stop_zenoh", timeout=12)
        return {**result, "name": "zenohd in ai_worker"}

    def shutdown(self) -> None:
        self.agent.close()
        self.vr_publisher.stop()


def _safe_recording_path(relative: str) -> Path:
    candidate = (VIDEO_DIR / relative).resolve()
    root = VIDEO_DIR.resolve()
    if candidate != root and root not in candidate.parents:
        raise ManagerError("The recording path is outside the video library.")
    return candidate


class ManagerRequestHandler(http.server.BaseHTTPRequestHandler):
    server_version = "CustomRobotManager/0.1"

    @property
    def backend(self) -> ManagerBackend:
        return self.server.backend  # type: ignore[attr-defined]

    def handle(self) -> None:
        try:
            super().handle()
        except (BrokenPipeError, ConnectionResetError, ssl.SSLEOFError):
            self.close_connection = True

    def log_message(self, fmt: str, *args: Any) -> None:
        if self.path.startswith(("/api/camera-preview", "/api/health")):
            return
        print(f"[custom-manager] {self.address_string()} {fmt % args}", flush=True)

    def _json(self, status: int, data: Any) -> None:
        raw = json.dumps(data, separators=(",", ":"), allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def _error(self, status: int, message: str) -> None:
        self._json(status, {"error": message})

    def _body(self) -> dict[str, Any]:
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            raise ManagerError("Invalid request length.") from None
        if length < 0 or length > 65536:
            raise ManagerError("Request body is too large.")
        if length == 0:
            return {}
        try:
            value = json.loads(self.rfile.read(length))
        except json.JSONDecodeError:
            raise ManagerError("Request body must be JSON.") from None
        if not isinstance(value, dict):
            raise ManagerError("Request body must be a JSON object.")
        return value

    def _serve_gyro_stream(self) -> None:
        """Request live IIO gyro samples from the Ally running this browser."""
        client_ip = self.client_address[0]
        try:
            gyro_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            gyro_socket.bind(("0.0.0.0", 0))
            gyro_socket.settimeout(0.1)
        except OSError as exc:
            return self._json(503, {"error": f"Could not open the Ally gyro stream: {exc}"})

        session = secrets.token_hex(8)
        bridge = (client_ip, ALLY_GYRO_BRIDGE_PORT)

        def send_control(operation: str) -> None:
            packet = json.dumps(
                {"op": operation, "session": session, "rate": 50},
                separators=(",", ":"),
            ).encode("utf-8")
            gyro_socket.sendto(packet, bridge)

        def send_event(sample: dict[str, Any]) -> None:
            payload = json.dumps(sample, separators=(",", ":"), allow_nan=False)
            self.wfile.write(f"data: {payload}\n\n".encode("utf-8"))
            self.wfile.flush()

        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-store, no-transform")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        # Foxglove Desktop loads custom panels from its own origin. The gyro
        # stream only returns live samples from the requesting PC's Ally bridge;
        # it cannot issue robot commands and does not use cookies or credentials.
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET")
        self.end_headers()
        last_ping = 0.0
        last_sample = 0.0
        last_keepalive = time.monotonic()
        try:
            send_control("start")
            send_event({
                "connected": False,
                "message": f"Waiting for the Ally gyro bridge at {client_ip}:{ALLY_GYRO_BRIDGE_PORT}.",
            })
            while True:
                now = time.monotonic()
                if now - last_ping >= 0.2:
                    send_control("ping")
                    last_ping = now
                if now - last_sample > 1.0 and now - last_keepalive >= 1.0:
                    send_event({
                        "connected": False,
                        "message": f"No gyro samples from {client_ip}:{ALLY_GYRO_BRIDGE_PORT}. Start the Ally bridge and turn off HHD motion input.",
                    })
                    last_keepalive = now
                elif now - last_keepalive >= 15.0:
                    self.wfile.write(b": keep-alive\n\n")
                    self.wfile.flush()
                    last_keepalive = now
                try:
                    packet, address = gyro_socket.recvfrom(2048)
                except socket.timeout:
                    continue
                if address[0] != client_ip or len(packet) < 20 or packet[4:20].decode("ascii", errors="ignore") != session:
                    continue
                if packet[:4] == b"ERR1":
                    try:
                        error = json.loads(packet[20:].decode("utf-8"))
                    except (UnicodeDecodeError, json.JSONDecodeError):
                        error = {"message": "The Ally gyro bridge reported an unreadable error."}
                    send_event({"connected": False, "message": str(error.get("message", "Ally gyro sensor error."))})
                    last_keepalive = time.monotonic()
                elif packet[:4] == b"IMU1" and len(packet) == 40:
                    timestamp_us, gx, gy, gz = struct.unpack_from("<Qfff", packet, 20)
                    if not all(map(math.isfinite, (gx, gy, gz))):
                        continue
                    # The bridge exports HHD's Ally axis convention in rad/s.
                    gyro_dps = [math.degrees(gx), math.degrees(gy), math.degrees(gz)]
                    send_event({"connected": True, "timestamp_us": timestamp_us, "gyro_dps": gyro_dps})
                    last_sample = time.monotonic()
                    last_keepalive = last_sample
        except (BrokenPipeError, ConnectionResetError, OSError, ValueError):
            pass
        finally:
            try:
                send_control("stop")
            except OSError:
                pass
            gyro_socket.close()

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        if path == "/":
            return self._static("index.html", "text/html; charset=utf-8")
        if path == "/api/health":
            return self._json(200, {"service": "ai-worker-custom-manager", "version": MANAGER_VERSION})
        if path.startswith("/static/"):
            relative = path.removeprefix("/static/")
            if relative == "console.svg":
                return self._static(relative, "image/svg+xml")
            if relative not in {"app.js", "style.css", "robot_viewer.js", "layout.js", "mobile.css"}:
                return self._error(404, "File not found.")
            mime = "text/javascript; charset=utf-8" if relative.endswith(".js") else "text/css; charset=utf-8"
            return self._static(relative, mime)
        if path == "/api/gyro/stream":
            return self._serve_gyro_stream()
        try:
            if path == "/api/status":
                return self._json(200, self.backend.status())
            if path == "/api/joint-presets":
                return self._json(200, self.backend.joint_presets())
            if path == "/api/dashboard":
                return self._json(200, self.backend.dashboard())
            if path == "/api/robot/model":
                return self._json(200, self.backend.robot_model())
            if path == "/api/robot/mesh":
                query = urllib.parse.parse_qs(parsed.query)
                uri = query.get("uri", [""])[0]
                data = self.backend.robot_mesh(uri)
                self.send_response(200)
                self.send_header("Content-Type", "application/octet-stream")
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "private, max-age=3600")
                self.end_headers()
                self.wfile.write(data)
                return
            if path == "/api/topics":
                return self._json(200, self.backend.agent.call("topics", timeout=8))
            if path == "/api/topic-value":
                return self._json(200, self.backend.agent.call("topic_value", timeout=5))
            if path == "/api/camera-preview":
                query = urllib.parse.parse_qs(parsed.query)
                raw_since = query.get("since", ["{}"])[0]
                if len(raw_since) > 512:
                    return self._error(400, "Camera preview cursor is too large.")
                try:
                    since = json.loads(raw_since)
                except json.JSONDecodeError:
                    since = {}
                if not isinstance(since, dict):
                    since = {}
                camera = query.get("camera", [""])[0]
                if camera and camera not in {"left", "head", "right"}:
                    return self._error(400, "Unknown preview camera.")
                live = query.get("live") == ["1"]
                return self._json(200, self.backend.agent.call(
                    "camera_preview_frames", timeout=5, since=since, live=live, camera=camera or None
                ))
            if path == "/api/logs":
                query = urllib.parse.parse_qs(parsed.query)
                role = query.get("role", ["follower"])[0]
                if role == "vr_publisher":
                    return self._json(200, self.backend.vr_publisher.logs())
                if role not in {"follower", "leader", "moveit", "zenoh", "foxglove", "video_record", "vr_controller"}:
                    return self._error(400, "Unknown log stream.")
                return self._json(200, self.backend.agent.call("logs", timeout=5, role=role))
            if path == "/api/videos":
                return self._json(200, self._list_videos())
            if path.startswith("/api/videos/file/"):
                return self._serve_video(urllib.parse.unquote(path.removeprefix("/api/videos/file/")))
        except ManagerError as exc:
            return self._error(503, str(exc))
        return self._error(404, "Endpoint not found.")

    def do_POST(self) -> None:
        path = urllib.parse.urlparse(self.path).path
        origin = self.headers.get("Origin")
        host = self.headers.get("Host")
        request_origin = f"https://{host.lower()}".removesuffix(":443") if host else None
        if self.headers.get("Sec-Fetch-Site") in {"cross-site", "same-site"} or (
            origin is not None and origin.lower().removesuffix(":443") != request_origin
        ):
            return self._error(403, "Open the manager directly to submit commands.")
        try:
            values = self._body()
        except ManagerError as exc:
            return self._error(400, str(exc))
        try:
            result = self._dispatch_post(path, values)
            return self._json(200, {"ok": True, "result": result})
        except ManagerError as exc:
            return self._error(409, str(exc))
        except (KeyError, TypeError, ValueError) as exc:
            return self._error(400, str(exc))

    def _dispatch_post(self, path: str, values: dict[str, Any]) -> Any:
        if path == "/api/zenoh/start":
            return self.backend.start_zenoh()
        if path == "/api/zenoh/stop":
            return self.backend.stop_zenoh()
        if path == "/api/robot/start":
            profile = str(values.get("profile", ""))
            if profile not in {"sg2", "sh5", "sg2l_sh5r"}:
                raise ValueError("Choose SG2, SH5, or mixed SG2-left / SH5-right.")
            return self.backend.start_follower({
                "profile": profile,
                "cameras": bool(values.get("cameras", True)),
                "lidar": bool(values.get("lidar", True)),
                "init_position": bool(values.get("init_position", True)),
                "init_position_file": str(values.get("init_position_file", "")),
                "start_rviz": bool(values.get("start_rviz", False)),
            })
        if path == "/api/robot/stop":
            return self.backend.stop_follower()
        if path == "/api/moveit/start":
            return self.backend.start_moveit()
        if path == "/api/moveit/stop":
            return self.backend.stop_moveit()
        if path == "/api/vr/start":
            model = str(values.get("model", ""))
            if model not in VR_MODELS:
                raise ValueError("Choose SG2 or SH5 VR mode.")
            return self.backend.start_vr(model)
        if path == "/api/vr/stop":
            return self.backend.stop_vr()
        if path == "/api/leader/start":
            return self.backend.start_leader()
        if path == "/api/leader/stop":
            return self.backend.stop_leader()
        if path == "/api/control/enable":
            source = str(values.get("source", ""))
            if source not in {"browser", "gamepad"}:
                raise ValueError("Unknown control source.")
            return self.backend.agent.call("enable_control", timeout=5, source=source)
        if path == "/api/control/heartbeat":
            return self.backend.agent.call("heartbeat", timeout=3, source=str(values.get("source", "")))
        if path == "/api/control/stop":
            source = str(values.get("source", "")) or None
            return self.backend.agent.call("stop_control", timeout=5, source=source)
        if path == "/api/joints/jog":
            return self.backend.agent.call(
                "jog_joint",
                timeout=4,
                source=str(values.get("source", "")),
                joint=str(values.get("joint", "")),
                direction=int(values.get("direction", 0)),
                increment=float(values.get("increment", 0.03490658503988659)),
                duration=float(values.get("duration", 0.35)),
            )
        if path == "/api/joints/command":
            positions = values.get("positions")
            if not isinstance(positions, dict):
                raise ValueError("Joint positions must be a name-to-value object.")
            return self.backend.agent.call(
                "command_joints",
                timeout=5,
                source=str(values.get("source", "")),
                positions=positions,
                duration=float(values.get("duration", 0.8)),
            )
        if path == "/api/joint-presets/save":
            return self.backend.save_joint_preset(values)
        if path == "/api/joint-presets/delete":
            return self.backend.delete_joint_preset(values)
        if path == "/api/cartesian/sync":
            return self.backend.agent.call(
                "cartesian_sync",
                timeout=5,
                source=str(values.get("source", "")),
                arm=str(values.get("arm", "")),
            )
        if path == "/api/cartesian/jog":
            return self.backend.agent.call(
                "cartesian_jog",
                timeout=5,
                source=str(values.get("source", "")),
                arm=str(values.get("arm", "")),
                dx=float(values.get("dx", 0)),
                dy=float(values.get("dy", 0)),
                dz=float(values.get("dz", 0)),
                droll=float(values.get("droll", 0)),
                dpitch=float(values.get("dpitch", 0)),
                dyaw=float(values.get("dyaw", 0)),
            )
        if path == "/api/cartesian/release":
            return self.backend.agent.call(
                "cartesian_release",
                timeout=3,
                source=str(values.get("source", "")),
            )
        if path == "/api/gripper":
            return self.backend.agent.call(
                "gripper",
                timeout=5,
                source=str(values.get("source", "")),
                side=str(values.get("side", "")),
                percent=float(values.get("percent", -1)),
            )
        if path == "/api/base":
            return self.backend.agent.call(
                "base",
                timeout=3,
                source=str(values.get("source", "")),
                x=float(values.get("x", 0)),
                y=float(values.get("y", 0)),
                yaw=float(values.get("yaw", 0)),
                lift_axis=float(values.get("lift_axis", 0)),
                head_pitch_axis=float(values.get("head_pitch_axis", 0)),
                head_yaw_axis=float(values.get("head_yaw_axis", 0)),
            )
        if path == "/api/foxglove/start":
            return self.backend.agent.call("start_foxglove", timeout=240)
        if path == "/api/foxglove/stop":
            return self.backend.agent.call("stop_foxglove", timeout=12)
        if path == "/api/record/start":
            name = str(values.get("name", ""))
            cameras = values.get("cameras", ["head", "left", "right"])
            return self.backend.agent.call("start_video", timeout=5, name=name, cameras=cameras)
        if path == "/api/record/stop":
            return self.backend.agent.call("stop_video", timeout=36)
        if path == "/api/camera-preview/start":
            return self.backend.agent.call("camera_preview_start", timeout=5)
        if path == "/api/camera-preview/stop":
            return self.backend.agent.call("camera_preview_stop", timeout=5)
        if path == "/api/topics/select":
            return self.backend.agent.call("topic_subscribe", timeout=5, topic=str(values.get("topic", "")))
        raise ManagerError("Endpoint not found.")

    def _static(self, name: str, mime: str) -> None:
        target = STATIC_DIR / name
        try:
            raw = target.read_bytes()
        except OSError:
            return self._error(404, "Static file not found.")
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(raw)

    def _list_videos(self) -> list[dict[str, Any]]:
        if not VIDEO_DIR.exists():
            return []
        files: list[dict[str, Any]] = []
        for path in VIDEO_DIR.rglob("*.mp4"):
            try:
                resolved = _safe_recording_path(str(path.relative_to(VIDEO_DIR)))
                stat = resolved.stat()
            except (OSError, ManagerError):
                continue
            relative = resolved.relative_to(VIDEO_DIR).as_posix()
            files.append({
                "path": relative,
                "name": resolved.name,
                "recording": resolved.parent.name,
                "camera": resolved.stem,
                "size": stat.st_size,
                "modified": stat.st_mtime,
            })
        return sorted(files, key=lambda item: item["modified"], reverse=True)

    def _serve_video(self, relative: str) -> None:
        try:
            path = _safe_recording_path(relative)
            if not path.is_file() or path.suffix.lower() != ".mp4":
                return self._error(404, "Video file not found.")
            stream = path.open("rb")
        except (OSError, ValueError, ManagerError) as exc:
            return self._error(400, str(exc))
        with stream:
            size = os.fstat(stream.fileno()).st_size
            start, end = 0, size - 1
            range_header = self.headers.get("Range", "")
            partial = range_header.startswith("bytes=")
            if partial:
                match = re.fullmatch(r"bytes=([0-9]{0,20})-([0-9]{0,20})", range_header)
                if match and any(match.groups()):
                    first, last = match.groups()
                    if first:
                        start = int(first)
                        end = min(int(last), end) if last else end
                    else:
                        start = max(0, size - int(last))
                if match is None or not any(match.groups()) or start > end:
                    self.send_response(416)
                    self.send_header("Content-Range", f"bytes */{size}")
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
            length = end - start + 1
            self.send_response(206 if partial else 200)
            self.send_header("Content-Type", "video/mp4")
            self.send_header("Accept-Ranges", "bytes")
            self.send_header("Content-Length", str(length))
            if partial:
                self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
            self.send_header("Cache-Control", "private, max-age=0")
            self.end_headers()
            try:
                stream.seek(start)
                remaining = length
                while remaining:
                    chunk = stream.read(min(256 * 1024, remaining))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    remaining -= len(chunk)
            except OSError:
                self.close_connection = True


class ManagerHTTPServer(http.server.ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address: tuple[str, int]) -> None:
        super().__init__(address, ManagerRequestHandler)
        self.backend = ManagerBackend()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Custom AI Worker web manager")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address")
    parser.add_argument("--port", type=int, default=8443, help="HTTPS port")
    parser.add_argument("--cert", required=True, help="TLS certificate file")
    parser.add_argument("--key", required=True, help="TLS private key file")
    return parser.parse_args()


def _notify_systemd_ready() -> None:
    address = os.environ.get("NOTIFY_SOCKET")
    if address:
        if address.startswith("@"):
            address = "\0" + address[1:]
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as notifier:
            notifier.sendto(b"READY=1", address)


def main() -> int:
    args = parse_args()
    cert = Path(args.cert)
    key = Path(args.key)
    if not cert.is_file() or not key.is_file():
        raise SystemExit("TLS certificate and key are required; use custom/robot/scripts/run_custom_manager.sh.")
    server = ManagerHTTPServer((args.host, args.port))
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(certfile=str(cert), keyfile=str(key))
    server.socket = context.wrap_socket(server.socket, server_side=True)
    print(f"Custom manager listening at https://{args.host}:{args.port}", flush=True)
    print("No login is required. Use only on a trusted robot network.", flush=True)
    if not os.environ.get("NOTIFY_SOCKET"):
        print("Press Ctrl-C to stop the manager and its managed ROS processes.", flush=True)

    def stop_server(_signum: int, _frame: Any) -> None:
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, stop_server)
    try:
        _notify_systemd_ready()
        server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        server.backend.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
