#!/usr/bin/env python3
"""ROS 2 side of the custom manager.

This process runs inside the ai_worker container. The host web server talks to
it over newline-delimited JSON on stdin/stdout, so the ROS packages stay in
their supported container and the manager does not need Cyclo Manager's API.
"""

from __future__ import annotations

import base64
import importlib
import json
import math
import os
import queue
import re
import signal
import socket
import shutil
import subprocess
import sys
import threading
import time
import traceback
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass, field
from io import BytesIO
from pathlib import Path
from pathlib import PurePosixPath
from typing import Any
from urllib.parse import unquote, urlsplit

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, CompressedImage, JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
try:
    from PIL import Image as PILImage
except ImportError:
    PILImage = None


REPO_ROOT = Path(__file__).resolve().parents[3]
MIXED_BRINGUP = REPO_ROOT / "custom/robot/scripts/bringup_sg2l_sh5r_follower.sh"
VIDEO_RECORDER = REPO_ROOT / "custom/shared/record/record_cameras_headless.py"
FOXGLOVE_DEB_CACHE = REPO_ROOT / "custom/robot/manager/cache/foxglove_debs"
sys.path.insert(0, str(REPO_ROOT / "custom/pc/control"))
try:
    from cartesian_servo_teleop import CartesianServoTeleop
except ImportError as exc:
    CartesianServoTeleop = None
    CARTESIAN_IMPORT_ERROR = exc
else:
    CARTESIAN_IMPORT_ERROR = None

COMMAND_TOPICS = {
    "arm_l": "/leader/joint_trajectory_command_broadcaster_left/joint_trajectory",
    "arm_r": "/leader/joint_trajectory_command_broadcaster_right/joint_trajectory",
    "hand_l": "/leader/joint_trajectory_command_broadcaster_left_hand/joint_trajectory",
    "hand_r": "/leader/joint_trajectory_command_broadcaster_right_hand/joint_trajectory",
    "head": "/leader/joystick_controller_left/joint_trajectory",
    "lift": "/leader/joystick_controller_right/joint_trajectory",
}

CAMERA_TOPICS = {
    "head": "/zed/zed_node/left/image_rect_color/compressed",
    "left": "/camera_left/camera_left/color/image_rect_raw/compressed",
    "right": "/camera_right/camera_right/color/image_rect_raw/compressed",
}

CAMERA_LABELS = {
    "head": "Head camera",
    "left": "Left wrist camera",
    "right": "Right wrist camera",
}

LIDAR_TOPICS = {
    "left": "/scan_left",
    "right": "/scan_right",
    "merged": "/scan",
    "cloud": "/scan_cloud",
}

LIDAR_LABELS = {
    "left": "Left lidar",
    "right": "Right lidar",
    "merged": "Merged scan",
    "cloud": "Merged point cloud",
}

BATTERY_TOPICS = {
    "left": "/ai_worker/battery/left/state",
    "right": "/ai_worker/battery/right/state",
}

COMMAND_ROUTE_LABELS = {
    "arm_l": "Left arm controller",
    "arm_r": "Right arm controller",
    "hand_l": "Left gripper controller",
    "hand_r": "Right hand controller",
    "head": "Head controller",
    "lift": "Lift controller",
}

ALLOWED_PROFILES = {"sg2", "sh5", "sg2l_sh5r"}
ALLOWED_SOURCES = {"browser", "gamepad", "foxglove"}
CONTROL_LEASE_SECONDS = 1.5
FOXGLOVE_PORT = 8765
FOXGLOVE_OPERATOR_COMMAND = "/custom_robot_manager/operator_command"
FOXGLOVE_OPERATOR_STATE = "/custom_robot_manager/operator_state"
FOXGLOVE_OPERATOR_RESULT = "/custom_robot_manager/operator_result"
SENSOR_MESSAGE_TYPES = {
    "sensor_msgs/msg/Image",
    "sensor_msgs/msg/CompressedImage",
    "sensor_msgs/msg/LaserScan",
    "sensor_msgs/msg/PointCloud2",
}


@dataclass
class ManagedProcess:
    role: str
    process: subprocess.Popen[str]
    profile: str | None = None
    command: list[str] = field(default_factory=list)
    cameras: list[str] = field(default_factory=list)
    started_at: float = field(default_factory=time.time)
    log_lines: deque[str] = field(default_factory=lambda: deque(maxlen=400))
    log_lock: threading.Lock = field(default_factory=threading.Lock)
    reader_thread: threading.Thread | None = None

    def add_log(self, line: str) -> None:
        with self.log_lock:
            self.log_lines.append(line.rstrip("\r\n"))

    def logs(self, limit: int = 120) -> list[str]:
        with self.log_lock:
            return list(self.log_lines)[-limit:]


class ManagerRosNode(Node):
    def __init__(self) -> None:
        super().__init__("custom_robot_manager_bridge")
        self._lock = threading.RLock()
        self._shutting_down = False
        self._processes: dict[str, ManagedProcess] = {}
        self._completed_process_logs: dict[str, dict[str, Any]] = {}
        self._profile: str | None = None
        self._owner: str | None = None
        self._lease_until = 0.0
        self._base_command = (0.0, 0.0, 0.0)
        self._base_command_at = 0.0
        self._lift_axis = 0.0
        self._head_axes = (0.0, 0.0)
        self._joint_positions: dict[str, float] = {}
        self._joint_position_at: dict[str, float] = {}
        self._joint_velocities: dict[str, float] = {}
        self._joint_state_at = 0.0
        self._joint_limits: dict[str, dict[str, Any]] = {}
        self._robot_description = ""
        self._batteries: dict[str, dict[str, Any]] = {}
        self._battery_subscriptions: dict[str, Any] = {}
        self._camera_preview_lock = threading.RLock()
        self._camera_preview_subscriptions: dict[str, Any] = {}
        self._camera_preview_frames: dict[str, dict[str, Any]] = {}
        self._camera_preview_last_encoded: dict[str, float] = {}
        self._camera_preview_sequence = 0
        self._camera_preview_generation = 0
        self._camera_preview_last_request = 0.0
        self._description_client = self.create_client(
            GetParameters,
            "/robot_state_publisher/get_parameters",
        )
        self._description_request_pending = False
        self._last_topic_value: dict[str, Any] | None = None
        self._topic_value_at = 0.0
        self._topic_subscription = None
        self._topic_subscription_name: str | None = None
        self._topic_subscription_generation = 0
        self._last_commanded_joints: set[str] = set()
        self._joint_jog_targets: dict[str, tuple[str, float, float]] = {}
        self._joint_publishers: dict[str, Any] = {}
        self._base_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._operator_state_pub = self.create_publisher(String, FOXGLOVE_OPERATOR_STATE, 10)
        self._operator_result_pub = self.create_publisher(String, FOXGLOVE_OPERATOR_RESULT, 10)
        self._operator_command_queue: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=16)
        self._operator_services_lock = threading.Lock()
        self._operator_services = {
            "ai_worker_bringup": False,
            "avatar_bringup": False,
        }
        self.create_subscription(
            String,
            FOXGLOVE_OPERATOR_COMMAND,
            self._operator_command_cb,
            10,
        )
        self._operator_worker = threading.Thread(
            target=self._operator_command_worker,
            name="foxglove-operator-commands",
            daemon=True,
        )
        self._operator_worker.start()
        self._operator_service_worker = threading.Thread(
            target=self._refresh_operator_services,
            name="foxglove-operator-service-status",
            daemon=True,
        )
        self._operator_service_worker.start()
        self._cartesian = None
        self._cartesian_lock = threading.RLock()
        self._cartesian_active_arm: str | None = None
        self._cartesian_gripper_hold_position: float | None = None
        self._cartesian_generation = 0
        self._cartesian_command_generation: int | None = None
        self._cartesian_targets: dict[str, tuple[list[float], float]] = {}
        if CartesianServoTeleop is not None:
            self._cartesian = CartesianServoTeleop(
                node=self,
                arm_configs={
                    "arm_l": {"group_name": "arm_l", "ee_link": "end_effector_l_link"},
                    "arm_r": {"group_name": "arm_r", "ee_link": "end_effector_r_link"},
                },
                joint_names_callback=self._cartesian_joint_names,
                seed_positions_callback=self._cartesian_seed_positions,
                command_callback=self._publish_cartesian_arm,
                reference_frame="arm_base_link",
                refresh_current_on_jog=False,
            )

        self.create_subscription(JointState, "/joint_states", self._joint_state_cb, 10)
        description_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            String,
            "/robot_description",
            self._robot_description_cb,
            description_qos,
        )
        self.create_timer(0.05, self._base_timer_cb)
        # Match the official LG2 joystick controller's 100 Hz position jog
        # stream so the web gamepad lift feels like the physical leader.
        self.create_timer(0.01, self._lift_timer_cb)
        self.create_timer(0.01, self._head_timer_cb)
        self.create_timer(0.1, self._watchdog_cb)
        self.create_timer(1.0, self._description_parameter_cb)
        self.create_timer(1.0, self._expire_camera_preview)
        self.create_timer(0.5, self._publish_operator_state)
        for battery_topic in BATTERY_TOPICS.values():
            self._ensure_battery_subscription(battery_topic)

    def _publish_operator_result(self, request_id: Any, result: Any = None, error: str | None = None) -> None:
        message = String()
        message.data = json.dumps(
            {"request_id": request_id, "ok": error is None, "result": result, "error": error},
            separators=(",", ":"),
            allow_nan=False,
        )
        self._operator_result_pub.publish(message)

    def _operator_command_cb(self, message: String) -> None:
        if len(message.data) > 8192:
            self._publish_operator_result(None, error="Operator command is too large.")
            return
        try:
            request = json.loads(message.data)
        except json.JSONDecodeError:
            self._publish_operator_result(None, error="Operator command is not valid JSON.")
            return
        if not isinstance(request, dict):
            self._publish_operator_result(None, error="Operator command must be a JSON object.")
            return

        request_id = request.get("request_id")
        if request_id is not None and (not isinstance(request_id, str) or len(request_id) > 64):
            self._publish_operator_result(None, error="Operator request ID is invalid.")
            return
        operation = request.get("op")
        allowed = {
            "enable_control", "heartbeat", "stop_control", "start_moveit", "jog_joint",
            "command_joints", "gripper", "base", "cartesian_sync",
            "cartesian_jog", "cartesian_release",
        }
        if operation not in allowed:
            self._publish_operator_result(request_id, error="Operator command is not supported.")
            return

        # Foxglove clients cannot choose another manager source or reach general
        # ROS publishers: every request is forced through the foxglove lease.
        request["source"] = "foxglove"
        if operation in {"base", "heartbeat", "stop_control"}:
            try:
                result = self.dispatch_request(request)
                if request_id is not None:
                    self._publish_operator_result(request_id, result=result)
            except Exception as exc:
                if request_id is not None:
                    self._publish_operator_result(request_id, error=str(exc))
            return

        try:
            self._operator_command_queue.put_nowait(request)
        except queue.Full:
            if request_id is not None:
                self._publish_operator_result(
                    request_id,
                    error="Operator command queue is busy. Release the controls and try again.",
                )

    def _operator_command_worker(self) -> None:
        while True:
            request = self._operator_command_queue.get()
            request_id = request.get("request_id")
            try:
                result = self.dispatch_request(request)
                if request_id is not None:
                    self._publish_operator_result(request_id, result=result)
            except Exception as exc:
                if request_id is not None:
                    self._publish_operator_result(request_id, error=str(exc))
            finally:
                self._operator_command_queue.task_done()

    def _refresh_operator_services(self) -> None:
        while True:
            follower = self._s6_service_running("ai_worker_bringup")
            leader = self._s6_service_running("avatar_bringup")
            with self._operator_services_lock:
                self._operator_services = {
                    "ai_worker_bringup": follower,
                    "avatar_bringup": leader,
                }
            time.sleep(0.75)

    def _publish_operator_state(self) -> None:
        now = time.monotonic()
        with self._lock:
            positions = dict(self._joint_positions)
            limits = dict(self._joint_limits)
            joint_age = now - self._joint_state_at if self._joint_state_at else None
            batteries = dict(self._batteries)
            owner = self._owner if now <= self._lease_until else None
            lease_remaining = max(0.0, self._lease_until - now) if owner else 0.0
            profile = self._profile
            processes = dict(self._processes)

        managed_follower = processes.get("follower")
        managed_leader = processes.get("leader")
        follower_running = bool(managed_follower and managed_follower.process.poll() is None)
        leader_running = bool(managed_leader and managed_leader.process.poll() is None)
        with self._operator_services_lock:
            official_follower = self._operator_services["ai_worker_bringup"]
            official_leader = self._operator_services["avatar_bringup"]
        follower_running = follower_running or official_follower
        leader_running = leader_running or official_leader
        if official_follower and not profile:
            try:
                profile = Path("/run/robot_type").read_text().strip().lower()
            except OSError:
                profile = None

        route_health = {
            key: self.count_subscribers(topic) > 0
            for key, topic in COMMAND_TOPICS.items()
        }
        joints = []
        for name in sorted(limits):
            if not _is_managed_joint(name):
                continue
            route = self._route_for_joint(name)
            route_key = next((key for key, topic in COMMAND_TOPICS.items() if topic == route), None)
            joints.append({
                "name": name,
                "position": positions.get(name),
                "lower": limits[name]["lower"],
                "upper": limits[name]["upper"],
                "unit": limits[name]["unit"],
                "available": bool(route_key and route_health.get(route_key)),
            })

        cameras = {
            key: self.count_publishers(topic) > 0
            for key, topic in CAMERA_TOPICS.items()
        }
        lidars = {
            key: self.count_publishers(topic) > 0
            for key, topic in LIDAR_TOPICS.items()
        }
        battery_state = {}
        for side, topic in BATTERY_TOPICS.items():
            value = batteries.get(topic)
            battery_state[side] = {
                "percentage": value.get("percentage") if value else None,
                "charge_status": value.get("charge_status") if value else None,
                "fresh": bool(value and now - value["stamp"] < 3.0),
            }

        state = {
            "stamp": time.time(),
            "profile": profile,
            "follower_running": follower_running,
            "leader_running": leader_running,
            "joint_feedback_fresh": joint_age is not None and joint_age < 0.5,
            "joint_feedback_age": joint_age,
            "joint_count": len(joints),
            "control_owner": owner,
            "lease_remaining": lease_remaining,
            "cartesian_ready": self._cartesian_services_ready(),
            "cartesian_status": self._cartesian_status(),
            "joints": joints,
            "cameras": cameras,
            "lidars": lidars,
            "batteries": battery_state,
        }
        message = String()
        message.data = json.dumps(state, separators=(",", ":"), allow_nan=False)
        self._operator_state_pub.publish(message)

    def start_camera_preview(self) -> dict[str, Any]:
        with self._camera_preview_lock:
            self._camera_preview_last_request = time.monotonic()
            if self._camera_preview_subscriptions:
                return {"started": True, "cameras": list(CAMERA_TOPICS)}

            self._camera_preview_frames.clear()
            self._camera_preview_last_encoded.clear()
            self._camera_preview_generation += 1
            generation = self._camera_preview_generation
            qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            for camera, topic in CAMERA_TOPICS.items():
                callback = lambda message, selected=camera: self._camera_preview_cb(message, selected, generation)
                self._camera_preview_subscriptions[camera] = self.create_subscription(
                    CompressedImage, topic, callback, qos
                )
        return {"started": True, "cameras": list(CAMERA_TOPICS)}

    def _camera_preview_cb(self, message: CompressedImage, camera: str, generation: int) -> None:
        now = time.monotonic()
        with self._camera_preview_lock:
            if not self._camera_preview_subscriptions or generation != self._camera_preview_generation:
                return
            if now - self._camera_preview_last_encoded.get(camera, 0.0) < 0.38:
                return
            self._camera_preview_last_encoded[camera] = now
        try:
            payload = bytes(message.data)
        except (TypeError, ValueError):
            return
        if not payload:
            return
        try:
            if PILImage is None:
                raise RuntimeError("Pillow is unavailable")
            image = PILImage.open(BytesIO(payload)).convert("RGB")
            resampling = getattr(PILImage, "Resampling", PILImage).BILINEAR
            image.thumbnail((640, 480), resampling)
            preview = BytesIO()
            image.save(preview, format="JPEG", quality=68, optimize=False)
            payload = preview.getvalue()
            mime_type = "image/jpeg"
        except (OSError, ValueError, RuntimeError):
            image_format = str(message.format).lower()
            mime_type = "image/png" if "png" in image_format or payload.startswith(b"\x89PNG") else "image/jpeg"

        with self._camera_preview_lock:
            if not self._camera_preview_subscriptions or generation != self._camera_preview_generation:
                return
            self._camera_preview_sequence += 1
            self._camera_preview_frames[camera] = {
                "sequence": self._camera_preview_sequence,
                "updated_at": time.time(),
                "updated_monotonic": now,
                "mime_type": mime_type,
                "data": payload,
            }

    def camera_preview_frames(self, since: Any, live: bool = False, selected_camera: str | None = None) -> dict[str, Any]:
        if not isinstance(since, dict):
            since = {}
        with self._camera_preview_lock:
            if live and not self._camera_preview_subscriptions:
                self.start_camera_preview()
            if self._camera_preview_subscriptions:
                self._camera_preview_last_request = time.monotonic()
            frames = dict(self._camera_preview_frames)
            active = bool(self._camera_preview_subscriptions)

        now = time.monotonic()
        result: dict[str, Any] = {"active": active, "frames": {}}
        for camera in CAMERA_TOPICS:
            frame = frames.get(camera)
            if not frame:
                result["frames"][camera] = {"sequence": 0, "updated_at": None}
                continue
            latest = {
                "sequence": frame["sequence"],
                "updated_at": frame["updated_at"],
                "age_seconds": now - frame["updated_monotonic"],
                "mime_type": frame["mime_type"],
            }
            try:
                last_sequence = int(since.get(camera, 0))
            except (TypeError, ValueError):
                last_sequence = 0
            if (selected_camera is None or selected_camera == camera) and frame["sequence"] != last_sequence:
                latest["data"] = base64.b64encode(frame["data"]).decode("ascii")
            result["frames"][camera] = latest
        return result

    def stop_camera_preview(self, idle_only: bool = False) -> dict[str, Any]:
        with self._camera_preview_lock:
            if idle_only and time.monotonic() - self._camera_preview_last_request <= 2.0:
                return {"stopped": False}
            subscriptions = list(self._camera_preview_subscriptions.values())
            self._camera_preview_subscriptions.clear()
            self._camera_preview_frames.clear()
            self._camera_preview_last_encoded.clear()
            self._camera_preview_last_request = 0.0
        for subscription in subscriptions:
            self.destroy_subscription(subscription)
        return {"stopped": True}

    def _expire_camera_preview(self) -> None:
        self.stop_camera_preview(idle_only=True)

    def _joint_state_cb(self, message: JointState) -> None:
        received = time.monotonic()
        with self._lock:
            for index, name in enumerate(message.name):
                if index < len(message.position) and math.isfinite(message.position[index]):
                    self._joint_positions[name] = float(message.position[index])
                    self._joint_position_at[name] = received
                if index < len(message.velocity) and math.isfinite(message.velocity[index]):
                    self._joint_velocities[name] = float(message.velocity[index])
            self._joint_state_at = received

    def _robot_description_cb(self, message: String) -> None:
        self._store_robot_description(message.data)

    def _store_robot_description(self, description: str) -> None:
        try:
            root = ET.fromstring(description)
            limits: dict[str, dict[str, Any]] = {}
            for joint in root.findall("joint"):
                name = joint.attrib.get("name", "")
                joint_type = joint.attrib.get("type", "")
                if not name or joint_type == "fixed":
                    continue
                limit = joint.find("limit")
                if limit is None:
                    continue
                lower = float(limit.attrib.get("lower", "nan"))
                upper = float(limit.attrib.get("upper", "nan"))
                if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
                    continue
                limits[name] = {
                    "lower": lower,
                    "upper": upper,
                    "unit": "m" if joint_type == "prismatic" else "rad",
                    "type": joint_type,
                }
            with self._lock:
                self._robot_description = description
                self._joint_limits = limits
        except (ET.ParseError, ValueError):
            self.get_logger().warning("Could not parse /robot_description joint limits")

    def robot_model(self) -> dict[str, Any]:
        received: list[str] = []
        received_event = threading.Event()
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        def receive_description(message: String) -> None:
            if message.data:
                received.append(message.data)
                received_event.set()

        subscription = self.create_subscription(
            String, "/robot_description", receive_description, qos
        )
        try:
            received_event.wait(timeout=5.0)
        finally:
            self.destroy_subscription(subscription)

        if received:
            self._store_robot_description(received[-1])
        with self._lock:
            description = received[-1] if received else self._robot_description
            joint_count = len(self._joint_limits)
        if not description:
            return {
                "available": False,
                "message": "No retained /robot_description was received. Confirm that follower bringup and robot_state_publisher are running.",
            }
        try:
            root = ET.fromstring(description)
        except ET.ParseError as exc:
            raise RuntimeError(f"The active robot description is invalid: {exc}") from exc
        normalized_description = self._normalize_package_mesh_uris(root, description)
        return {
            "available": True,
            "name": root.attrib.get("name", "Robot"),
            "description": normalized_description,
            "joint_limit_count": joint_count,
            "description_source": "transient-local /robot_description",
        }

    @staticmethod
    def _normalize_package_mesh_uris(root: ET.Element, original: str) -> str:
        """Translate installed-package file URIs to package URIs for viewers.

        Some installed ROBOTIS descriptions use file:///.../share/<package>/...
        paths. Converting those to package:// keeps the active URDF compatible
        with viewers that only resolve ROS package URIs.
        """
        changed = False
        for mesh in root.iter("mesh"):
            filename = mesh.attrib.get("filename", "").strip()
            parsed = urlsplit(filename)
            if parsed.scheme != "file" or parsed.netloc not in {"", "localhost"}:
                continue
            path = PurePosixPath(unquote(parsed.path))
            parts = path.parts
            share_index = next(
                (index for index, part in enumerate(parts[:-1]) if part == "share"),
                None,
            )
            if share_index is None or share_index + 2 >= len(parts):
                continue
            package = parts[share_index + 1]
            relative = parts[share_index + 2 :]
            if (
                re.fullmatch(r"[a-z][a-z0-9_]*", package)
                and relative
                and all(part not in {"", ".", ".."} for part in relative)
            ):
                mesh.set("filename", f"package://{package}/{'/'.join(relative)}")
                changed = True
        return ET.tostring(root, encoding="unicode") if changed else original

    @staticmethod
    def mesh_asset(uri: str) -> dict[str, str]:
        source = str(uri).strip()
        parsed = urlsplit(source)
        absolute_path: Path | None = None
        if parsed.scheme == "package" and parsed.netloc:
            package = parsed.netloc
            relative = PurePosixPath(unquote(parsed.path).lstrip("/"))
            if not relative.parts or any(part in {"", ".", ".."} for part in relative.parts):
                raise ValueError("Robot mesh path is invalid.")
        elif parsed.scheme == "file" or (not parsed.scheme and Path(source).is_absolute()):
            if parsed.scheme == "file" and parsed.netloc not in {"", "localhost"}:
                raise ValueError("Robot mesh file URI must refer to this ROS container.")
            absolute_path = Path(unquote(parsed.path) if parsed.scheme == "file" else source)
            if not absolute_path.is_absolute() or ".." in absolute_path.parts:
                raise ValueError("Robot mesh file path is invalid.")
            parts = absolute_path.parts
            share_index = next(
                (index for index, part in enumerate(parts[:-1]) if part == "share"),
                None,
            )
            if share_index is None or share_index + 1 >= len(parts):
                raise ValueError("Robot mesh file must be inside an installed ROS package share directory.")
            package = parts[share_index + 1]
            if share_index + 2 >= len(parts):
                raise ValueError("Robot mesh file path is invalid.")
            relative = PurePosixPath(*parts[share_index + 2 :])
        else:
            raise ValueError("Robot mesh URI must use package:// or a file path under an installed ROS package share.")
        if not re.fullmatch(r"[a-z][a-z0-9_]*", package):
            raise ValueError("Robot mesh package name is invalid.")
        if not relative.parts or any(part in {"", ".", ".."} for part in relative.parts):
            raise ValueError("Robot mesh path is invalid.")
        if relative.suffix.lower() not in {".stl", ".obj", ".dae"}:
            raise ValueError(f"Offline viewer does not support {relative.suffix or 'this'} mesh files.")
        source_package = REPO_ROOT / package
        candidate_paths = []
        if absolute_path:
            candidate_paths.append(absolute_path)
        candidate_paths.append(source_package.joinpath(*relative.parts))
        share: Path | None = None
        try:
            from ament_index_python.packages import get_package_share_directory

            share = Path(get_package_share_directory(package)).resolve()
            candidate_paths.append(share.joinpath(*relative.parts))
        except (ImportError, LookupError, ValueError):
            pass

        allowed_roots = [REPO_ROOT.parents[1]]
        if source_package.exists():
            allowed_roots.append(source_package)
        if share:
            allowed_roots.append(share)
        allowed_roots.extend(
            Path(prefix)
            for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep)
            if prefix
        )
        resolved_roots = [root.resolve() for root in allowed_roots]
        candidate = None
        disallowed_target = False
        for path in candidate_paths:
            try:
                resolved = path.resolve(strict=True)
            except (OSError, RuntimeError):
                continue
            if not resolved.is_file():
                continue
            if not any(resolved == root or root in resolved.parents for root in resolved_roots):
                disallowed_target = True
                continue
            candidate = resolved
            break
        if candidate is None:
            if disallowed_target:
                raise ValueError("Robot mesh path resolves outside the ROS workspace and install prefixes.")
            raise RuntimeError(f"Robot mesh {relative.as_posix()} was not found in the source checkout or installed package share.")
        try:
            size = candidate.stat().st_size
            if size > 32 * 1024 * 1024:
                raise ValueError("Robot mesh exceeds the 32 MB viewer limit.")
            raw = candidate.read_bytes()
        except OSError as exc:
            raise RuntimeError(f"Could not read robot mesh {relative.name}: {exc}") from exc
        return {"data": base64.b64encode(raw).decode("ascii")}

    def _description_parameter_cb(self) -> None:
        with self._lock:
            if self._robot_description or self._description_request_pending:
                return
        if not self._description_client.service_is_ready():
            return
        request = GetParameters.Request()
        request.names = ["robot_description"]
        self._description_request_pending = True
        future = self._description_client.call_async(request)

        def on_result(result_future: Any) -> None:
            self._description_request_pending = False
            try:
                result = result_future.result()
                if result and result.values and result.values[0].string_value:
                    self._store_robot_description(result.values[0].string_value)
            except Exception as exc:
                self.get_logger().debug(f"Robot description parameter is not ready: {exc}")

        future.add_done_callback(on_result)

    @staticmethod
    def _s6_service_running(service: str) -> bool:
        path = f"/run/service/{service}"
        try:
            result = subprocess.run(
                ["/command/s6-svstat", path],
                capture_output=True,
                text=True,
                timeout=2,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired):
            return False
        return result.returncode == 0 and result.stdout.strip().lower().startswith("up")

    @staticmethod
    def _stop_s6_service(service: str) -> bool:
        if not ManagerRosNode._s6_service_running(service):
            return False
        try:
            result = subprocess.run(
                ["/command/s6-svc", "-d", f"/run/service/{service}"],
                capture_output=True,
                text=True,
                timeout=3,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise RuntimeError(f"Could not stop the official {service} service: {exc}") from exc
        if result.returncode != 0:
            raise RuntimeError(result.stderr.strip() or f"Could not stop the official {service} service.")
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            if not ManagerRosNode._s6_service_running(service):
                return True
            time.sleep(0.2)
        raise RuntimeError(f"The official {service} service did not stop in time.")

    def _battery_cb(self, message: BatteryState, topic: str) -> None:
        percentage = float(message.percentage) if math.isfinite(message.percentage) else None
        charge_status = {
            BatteryState.POWER_SUPPLY_STATUS_UNKNOWN: "Unknown",
            BatteryState.POWER_SUPPLY_STATUS_CHARGING: "Charging",
            BatteryState.POWER_SUPPLY_STATUS_DISCHARGING: "Discharging",
            BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING: "Not charging",
            BatteryState.POWER_SUPPLY_STATUS_FULL: "Full",
        }.get(int(message.power_supply_status), "Unknown")
        with self._lock:
            self._batteries[topic] = {
                "percentage": percentage,
                "charge_status": charge_status,
                "voltage": float(message.voltage) if math.isfinite(message.voltage) else None,
                "stamp": time.monotonic(),
            }

    def _base_timer_cb(self) -> None:
        message = Twist()
        with self._lock:
            now = time.monotonic()
            if self._owner not in ALLOWED_SOURCES or now > self._lease_until:
                return
            x, y, yaw = self._base_command
            if now - self._base_command_at <= 0.35:
                message.linear.x = x
                message.linear.y = y
                message.angular.z = yaw
            self._base_pub.publish(message)

    def _lift_timer_cb(self) -> None:
        with self._lock:
            now = time.monotonic()
            if self._owner not in {"gamepad", "foxglove"} or now > self._lease_until:
                return
            if now - self._base_command_at > 0.35:
                self._lift_axis = 0.0
                return
            axis = self._lift_axis
            position = self._joint_positions.get("lift_joint")
            limit = self._joint_limits.get("lift_joint")
            feedback_fresh = now - self._joint_state_at <= 0.35
            if not feedback_fresh:
                self._lift_axis = 0.0
                return
            if abs(axis) < 0.001 or position is None or limit is None:
                return

            # The official leader plugin streams joint feedback plus a small
            # joystick-scaled offset (0.01 m) at controller rate. This keeps
            # the target moving continuously with the stick instead of sending
            # a sequence of timed, discrete jog trajectories.
            target = max(limit["lower"], min(limit["upper"], position + axis * 0.01))
            message = JointTrajectory()
            message.joint_names = ["lift_joint"]
            point = JointTrajectoryPoint()
            point.positions = [target]
            point.velocities = [0.0]
            point.accelerations = [0.0]
            message.points = [point]
            self._publisher_for(COMMAND_TOPICS["lift"]).publish(message)
            self._last_commanded_joints.add("lift_joint")
            self._joint_jog_targets.pop("lift_joint", None)

    def _head_timer_cb(self) -> None:
        with self._lock:
            now = time.monotonic()
            if self._owner not in {"gamepad", "foxglove"} or now > self._lease_until:
                return
            if now - self._base_command_at > 0.35:
                self._head_axes = (0.0, 0.0)
                return
            pitch_axis, yaw_axis = self._head_axes
            if now - self._joint_state_at > 0.35:
                self._head_axes = (0.0, 0.0)
                return

            targets: dict[str, float] = {}
            for joint, axis in (("head_joint1", pitch_axis), ("head_joint2", yaw_axis)):
                if abs(axis) < 0.001:
                    continue
                position = self._joint_positions.get(joint)
                limit = self._joint_limits.get(joint)
                if position is None or limit is None:
                    continue
                # Stream small feedback-relative targets at 100 Hz, so holding
                # a D-pad direction moves the head continuously and releasing
                # it leaves the last trajectory target in place.
                targets[joint] = max(
                    limit["lower"],
                    min(limit["upper"], position + axis * 0.01),
                )
            if not targets:
                return

            message = JointTrajectory()
            message.joint_names = list(targets)
            point = JointTrajectoryPoint()
            point.positions = list(targets.values())
            point.velocities = [0.0] * len(targets)
            point.accelerations = [0.0] * len(targets)
            message.points = [point]
            self._publisher_for(COMMAND_TOPICS["head"]).publish(message)
            self._last_commanded_joints.update(targets)
            for joint in targets:
                self._joint_jog_targets.pop(joint, None)

    def _watchdog_cb(self) -> None:
        with self._lock:
            if self._owner is not None and time.monotonic() > self._lease_until:
                self.stop_control()

    def _process_reader(self, managed: ManagedProcess) -> None:
        stream = managed.process.stdout
        if stream is None:
            return
        try:
            for line in stream:
                managed.add_log(line)
        except (OSError, ValueError):
            pass

    def _start_process(
        self,
        role: str,
        command: list[str],
        profile: str | None = None,
        stdin_pipe: bool = False,
    ) -> dict[str, Any]:
        with self._lock:
            if self._shutting_down:
                raise RuntimeError("The manager is shutting down.")
            current = self._processes.get(role)
            if current and current.process.poll() is None:
                return {"running": True, "already_running": True, "role": role, "command": current.command}
            if current:
                self._cache_process_logs(current)
            process = subprocess.Popen(
                command,
                cwd=str(REPO_ROOT),
                stdin=subprocess.PIPE if stdin_pipe else subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
            managed = ManagedProcess(role=role, process=process, profile=profile, command=list(command))
            managed.reader_thread = threading.Thread(target=self._process_reader, args=(managed,), daemon=True)
            self._processes[role] = managed
            self._completed_process_logs.pop(role, None)
            if role == "follower":
                self._profile = profile
                self._robot_description = ""
                self._joint_limits = {}
        managed.reader_thread.start()
        return {"running": True, "already_running": False, "role": role, "pid": process.pid, "command": list(command)}

    def _cache_process_logs(self, managed: ManagedProcess) -> None:
        if managed.reader_thread and managed.reader_thread.is_alive():
            managed.reader_thread.join(timeout=1)
        record = {
            "role": managed.role,
            "running": False,
            "profile": managed.profile,
            "command": managed.command,
            "started_at": managed.started_at,
            "lines": managed.logs(400),
        }
        with self._lock:
            self._completed_process_logs[managed.role] = record

    def _stop_process(self, role: str, stop_official_service: bool = True) -> dict[str, Any]:
        with self._lock:
            managed = self._processes.get(role)
        service = {"follower": "ai_worker_bringup", "leader": "avatar_bringup"}.get(role)
        managed_running = bool(managed and managed.process.poll() is None)
        official_running = bool(service and stop_official_service and self._s6_service_running(service))
        if role in {"follower", "leader"} and (
            managed_running or official_running or (role == "follower" and managed is not None)
        ):
            self.stop_control()

        if not managed_running:
            stopped_external = bool(official_running and service and self._stop_s6_service(service))
            if managed is not None:
                self._cache_process_logs(managed)
            with self._lock:
                if managed is not None and self._processes.get(role) is managed:
                    self._processes.pop(role, None)
                if role == "follower" and (managed is not None or stopped_external):
                    self._profile = None
                    self._robot_description = ""
                    self._joint_limits = {}
                if role in {"follower", "leader"} and (managed is not None or stopped_external):
                    self._owner = None
                    self._cartesian_active_arm = None
                    self._cartesian_generation += 1
                    self._base_command = (0.0, 0.0, 0.0)
                    self._lease_until = 0.0
            if stopped_external:
                self._publish_zero_twist()
            return {
                "running": False,
                "role": role,
                "managed_by": "s6" if stopped_external else None,
            }

        if role == "video_record" and managed.process.stdin:
            try:
                managed.process.stdin.write("\n")
                managed.process.stdin.flush()
            except (BrokenPipeError, OSError, ValueError):
                pass
            try:
                managed.process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                pass

        if managed.process.poll() is None:
            try:
                os.killpg(managed.process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                managed.process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(managed.process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    managed.process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(managed.process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    managed.process.wait(timeout=2)

        self._cache_process_logs(managed)
        with self._lock:
            if self._processes.get(role) is managed:
                self._processes.pop(role, None)
            if role == "follower":
                self._profile = None
                self._robot_description = ""
                self._joint_limits = {}
            if role in {"follower", "leader"}:
                self._owner = None
                self._cartesian_active_arm = None
                self._cartesian_generation += 1
                self._base_command = (0.0, 0.0, 0.0)
                self._lease_until = 0.0
        if role in {"follower", "leader"}:
            service = "ai_worker_bringup" if role == "follower" else "avatar_bringup"
            if stop_official_service:
                self._stop_s6_service(service)
            self._publish_zero_twist()
        return {"running": False, "role": role, "returncode": managed.process.returncode}

    def _publish_zero_twist(self) -> None:
        self._base_pub.publish(Twist())

    def start_follower(self, request: dict[str, Any]) -> dict[str, Any]:
        profile = str(request.get("profile", ""))
        if profile not in ALLOWED_PROFILES:
            raise ValueError("Choose SG2, SH5, or SG2 left / SH5 right.")
        if self._s6_service_running("ai_worker_bringup"):
            raise RuntimeError("The official ai_worker_bringup service is already active. Stop it before starting this manager's follower.")
        with self._lock:
            leader = self._processes.get("leader")
            managed_leader_running = bool(leader and leader.process.poll() is None)
            current = self._processes.get("follower")
            if current and current.process.poll() is None:
                raise RuntimeError("Stop the current follower before selecting another profile.")
        if managed_leader_running or self._s6_service_running("avatar_bringup"):
            raise RuntimeError("Stop the LG2 leader before starting the follower.")
        with self._lock:
            moveit = self._processes.get("moveit")
            moveit_running = bool(moveit and moveit.process.poll() is None)
        if moveit_running:
            self._stop_process("moveit")
        args = [
            f"launch_cameras:={'true' if request.get('cameras', True) else 'false'}",
            f"launch_lidar:={'true' if request.get('lidar', True) else 'false'}",
            f"init_position:={'true' if request.get('init_position', True) else 'false'}",
        ]
        init_file = str(request.get("init_position_file", "")).strip()
        if init_file:
            if not re.fullmatch(r"[A-Za-z0-9_.-]+\.yaml", init_file):
                raise ValueError("Initial-position file must be a YAML filename.")
            args.append(f"init_position_file:={init_file}")
        if request.get("start_rviz", False):
            args.append("start_rviz:=true")

        if profile == "sg2l_sh5r":
            command = [str(MIXED_BRINGUP), *args]
        else:
            launch_file = {
                "sg2": "ffw_sg2_follower_ai.launch.py",
                "sh5": "ffw_sh5_follower_ai.launch.py",
            }[profile]
            command = ["ros2", "launch", "ffw_bringup", launch_file, *args]
        return self._start_process("follower", command, profile=profile)

    def start_leader(self) -> dict[str, Any]:
        if self._s6_service_running("avatar_bringup"):
            raise RuntimeError("The official avatar_bringup service is already active. Stop it before starting this manager's LG2 leader.")
        with self._lock:
            current = self._processes.get("follower")
            managed_follower_running = bool(current and current.process.poll() is None)
            official_follower_running = self._s6_service_running("ai_worker_bringup")
            if not managed_follower_running and not official_follower_running:
                raise RuntimeError("Start the follower robot before starting the LG2 leader.")
            if self._owner and time.monotonic() < self._lease_until:
                raise RuntimeError("Stop manual motion controls before starting the LG2 leader.")
            if self._vr_running():
                raise RuntimeError("Stop VR teleop before starting the LG2 leader.")
            leader = self._processes.get("leader")
            if leader and leader.process.poll() is None:
                return {"running": True, "already_running": True, "role": "leader"}
        command = ["ros2", "launch", "ffw_bringup", "ffw_lg2_leader_ai.launch.py"]
        return self._start_process("leader", command)

    def _vr_running(self) -> bool:
        managed = self._processes.get("vr_controller")
        return bool(managed and managed.process.poll() is None)

    def start_vr_controller(self) -> dict[str, Any]:
        """Start the motion controller and return the matching VR publisher model."""
        official_follower = self._s6_service_running("ai_worker_bringup")
        with self._lock:
            follower = self._processes.get("follower")
            if not official_follower and not (follower and follower.process.poll() is None):
                raise RuntimeError("Start the follower robot before starting VR teleop.")
            profile = self._profile
        if not profile and official_follower:
            try:
                profile = Path("/run/robot_type").read_text().strip().lower()
            except OSError:
                profile = ""
        if profile not in ALLOWED_PROFILES:
            raise RuntimeError("The follower profile is unknown, so the VR mode cannot be chosen.")
        # The SG2 publisher reads Quest controllers; the SH5 publisher tracks bare hands.
        hands = profile != "sg2"
        model = "sh5" if hands else "sg2"
        leader_service = self._s6_service_running("avatar_bringup")
        with self._lock:
            leader = self._processes.get("leader")
            if leader_service or (leader and leader.process.poll() is None):
                raise RuntimeError("Stop the LG2 leader before starting VR teleop.")
            if self._owner and time.monotonic() < self._lease_until:
                raise RuntimeError("Stop manual motion controls before starting VR teleop.")
            if time.monotonic() - self._joint_state_at > 0.5 or not self._joint_positions:
                raise RuntimeError("Fresh /joint_states feedback is not available yet.")
            if not self._vr_running() and "vr_controller" in self.get_node_names():
                raise RuntimeError("A VR motion controller is already running outside the console. Stop it first.")
            command = [
                "ros2", "launch", "cyclo_motion_controller_ros", "ai_worker_controller.launch.py",
                "controller_type:=vr", *(["hand:=true"] if hands else []),
            ]
            result = self._start_process("vr_controller", command, profile=profile)
        return {**result, "model": model}

    def start_zenoh(self) -> dict[str, Any]:
        return self._start_process("zenoh", ["ros2", "run", "rmw_zenoh_cpp", "rmw_zenohd"])

    @staticmethod
    def _foxglove_port_open() -> bool:
        try:
            with socket.create_connection(("127.0.0.1", FOXGLOVE_PORT), timeout=0.25):
                return True
        except OSError:
            return False

    @staticmethod
    def _install_cached_foxglove_bridge() -> tuple[bool, list[str]]:
        packages = sorted(FOXGLOVE_DEB_CACHE.glob("*.deb")) if FOXGLOVE_DEB_CACHE.is_dir() else []
        if not packages:
            return False, []

        needed: list[Path] = []
        logs: list[str] = []
        for package_file in packages:
            metadata = subprocess.run(
                ["dpkg-deb", "--field", str(package_file), "Package", "Version"],
                capture_output=True,
                text=True,
                check=False,
            )
            fields = (metadata.stdout or "").splitlines()
            if metadata.returncode != 0 or len(fields) < 2:
                logs.extend((metadata.stderr or "").splitlines()[-8:])
                return False, logs
            package_name, cached_version = fields[0].strip(), fields[1].strip()
            installed = subprocess.run(
                ["dpkg-query", "-W", "-f=${Version}", package_name],
                capture_output=True,
                text=True,
                check=False,
            )
            installed_version = (installed.stdout or "").strip()
            if installed.returncode == 0 and installed_version:
                comparison = subprocess.run(
                    ["dpkg", "--compare-versions", installed_version, "ge", cached_version],
                    check=False,
                )
                if comparison.returncode == 0:
                    continue
            needed.append(package_file)

        if not needed:
            return False, ["The saved Foxglove package cache has no packages missing from this container."]
        unpacked = subprocess.run(
            ["dpkg", "--unpack", *map(str, needed)],
            capture_output=True,
            text=True,
            check=False,
            timeout=100,
        )
        logs.extend((unpacked.stdout or "").splitlines()[-12:])
        logs.extend((unpacked.stderr or "").splitlines()[-12:])
        if unpacked.returncode != 0:
            return False, logs[-20:]
        configured = subprocess.run(
            ["dpkg", "--configure", "-a"],
            capture_output=True,
            text=True,
            check=False,
            timeout=100,
        )
        logs.extend((configured.stdout or "").splitlines()[-12:])
        logs.extend((configured.stderr or "").splitlines()[-12:])
        return configured.returncode == 0, logs[-20:]

    @staticmethod
    def _install_online_and_cache_foxglove_bridge(environment: dict[str, str]) -> list[str]:
        cache_directory = FOXGLOVE_DEB_CACHE
        staging_directory = cache_directory.with_name("foxglove_debs_staging")
        backup_directory = cache_directory.with_name("foxglove_debs_previous")
        staging_directory.parent.mkdir(parents=True, exist_ok=True)
        if staging_directory.exists():
            shutil.rmtree(staging_directory)
        staging_directory.mkdir(parents=True)
        (staging_directory / "partial").mkdir()

        logs: list[str] = []
        commands = [
            ["apt-get", "update"],
            [
                "apt-get",
                "-o", f"Dir::Cache::archives={staging_directory}",
                "--download-only", "install", "-y", "--no-install-recommends",
                "ros-jazzy-foxglove-bridge",
            ],
        ]
        for command in commands:
            try:
                result = subprocess.run(
                    command,
                    check=False,
                    capture_output=True,
                    text=True,
                    timeout=100,
                    env=environment,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                raise RuntimeError(
                    "Could not download the Foxglove bridge package and dependencies. "
                    "The ai_worker container needs internet access for the initial cache. "
                    f"Installer error: {exc}"
                ) from exc
            logs.extend((result.stdout or "").splitlines()[-12:])
            logs.extend((result.stderr or "").splitlines()[-12:])
            if result.returncode != 0:
                raise RuntimeError(
                    "Could not download the Foxglove bridge package and dependencies. "
                    "The ai_worker container needs internet access for the initial cache.\n"
                    + "\n".join(logs[-20:])
                )

        if not list(staging_directory.glob("*.deb")):
            raise RuntimeError("APT completed without saving the Foxglove bridge package files.")
        if backup_directory.exists():
            shutil.rmtree(backup_directory)
        if cache_directory.exists():
            cache_directory.rename(backup_directory)
        try:
            staging_directory.rename(cache_directory)
        except OSError:
            if backup_directory.exists() and not cache_directory.exists():
                backup_directory.rename(cache_directory)
            raise
        if backup_directory.exists():
            shutil.rmtree(backup_directory)

        install_command = [
            "apt-get",
            "-o", f"Dir::Cache::archives={cache_directory}",
            "--no-download", "install", "-y", "--no-install-recommends",
            "ros-jazzy-foxglove-bridge",
        ]
        try:
            result = subprocess.run(
                install_command,
                check=False,
                capture_output=True,
                text=True,
                timeout=100,
                env=environment,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise RuntimeError(f"Could not install the downloaded Foxglove bridge package: {exc}") from exc
        logs.extend((result.stdout or "").splitlines()[-12:])
        logs.extend((result.stderr or "").splitlines()[-12:])
        if result.returncode != 0:
            raise RuntimeError(
                "APT downloaded the Foxglove packages but could not install them.\n"
                + "\n".join(logs[-20:])
            )
        return logs[-20:]

    def start_foxglove(self) -> dict[str, Any]:
        with self._lock:
            current = self._processes.get("foxglove")
        if current and current.process.poll() is None:
            if self._foxglove_port_open():
                return {
                    "running": True,
                    "already_running": True,
                    "role": "foxglove",
                    "command": current.command,
                }
            raise RuntimeError(
                "The Foxglove process exists but port 8765 is not listening. "
                "Select Foxglove in the System tab's Bringup terminal to inspect its output."
            )
        if self._foxglove_port_open():
            return {
                "running": True,
                "already_running": True,
                "managed_by": "external",
                "role": "foxglove",
                "port": FOXGLOVE_PORT,
            }
        installed_now = False
        try:
            from ament_index_python.packages import get_package_prefix

            get_package_prefix("foxglove_bridge")
        except (ImportError, LookupError):
            install_environment = dict(os.environ)
            install_environment["DEBIAN_FRONTEND"] = "noninteractive"
            install_logs: list[str] = []
            for command in (
                ["apt-get", "update"],
                ["apt-get", "install", "-y", "ros-jazzy-foxglove-bridge"],
            ):
                try:
                    completed = subprocess.run(
                        command,
                        check=False,
                        capture_output=True,
                        text=True,
                        timeout=100,
                        env=install_environment,
                    )
                except (OSError, subprocess.TimeoutExpired) as exc:
                    raise RuntimeError(
                        "Could not install foxglove_bridge inside ai_worker. "
                        "Check the container's internet access and try Start Foxglove again. "
                        f"Installer error: {exc}"
                    ) from exc
                install_logs.extend((completed.stdout or "").splitlines()[-12:])
                install_logs.extend((completed.stderr or "").splitlines()[-12:])
                if completed.returncode != 0:
                    details = "\n".join(install_logs[-20:])
                    raise RuntimeError(
                        "Could not install ros-jazzy-foxglove-bridge inside ai_worker. "
                        "Check the container's internet access and apt sources."
                        + (f"\n{details}" if details else "")
                    )
            installed_now = True

        result = self._start_process(
            "foxglove",
            [
                "ros2", "run", "foxglove_bridge", "foxglove_bridge",
                "--ros-args", "-p", f"port:={FOXGLOVE_PORT}",
                "-p", "topic_whitelist:=['^/tf$','^/tf_static$','^/joint_states$','^/robot_description$','^/scan_cloud$','^/camera_left/camera_left/color/image_rect_raw/compressed$','^/zed/zed_node/left/image_rect_color/compressed$','^/camera_right/camera_right/color/image_rect_raw/compressed$','^/custom_robot_manager/operator_state$','^/custom_robot_manager/operator_result$']",
                "-p", "client_topic_whitelist:=['^/custom_robot_manager/operator_command$']",
                "-p", "capabilities:=['clientPublish','connectionGraph','assets']",
                "-p", "max_qos_depth:=1",
            ],
        )
        with self._lock:
            managed = self._processes.get("foxglove")
        if managed is None:
            raise RuntimeError("Could not track the Foxglove bridge process.")

        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            if self._foxglove_port_open():
                return {**result, "port": FOXGLOVE_PORT, "installed_now": installed_now}
            exit_code = managed.process.poll()
            if exit_code is not None:
                self._cache_process_logs(managed)
                details = "\n".join(managed.logs(30))
                message = f"Foxglove bridge exited during startup (code {exit_code})."
                if details:
                    message += f"\n{details}"
                raise RuntimeError(message)
            time.sleep(0.1)

        details = "\n".join(managed.logs(30))
        self._stop_process("foxglove")
        message = f"Foxglove bridge did not open port {FOXGLOVE_PORT} within 8 seconds."
        if details:
            message += f"\n{details}"
        raise RuntimeError(message)

    def start_video_recording(self, request: dict[str, Any]) -> dict[str, Any]:
        name = str(request.get("name", "")).strip().replace(" ", "_")
        if not name:
            name = time.strftime("recording_%Y%m%d_%H%M%S")
        if not re.fullmatch(r"[A-Za-z0-9_.-]{1,60}", name) or name in {".", ".."}:
            raise ValueError("Recording name may contain letters, numbers, dots, underscores, and dashes.")
        cameras = request.get("cameras", ["head", "left", "right"])
        if not isinstance(cameras, list) or not cameras or any(camera not in CAMERA_TOPICS for camera in cameras):
            raise ValueError("Select at least one available camera.")
        command = ["python3", str(VIDEO_RECORDER), name, "--cameras", *cameras]
        result = self._start_process("video_record", command, stdin_pipe=True)
        with self._lock:
            managed = self._processes.get("video_record")
            if managed and not result.get("already_running"):
                managed.cameras = list(cameras)
            selected_cameras = list(managed.cameras) if managed else list(cameras)
        result["name"] = name
        result["cameras"] = selected_cameras
        return result

    def enable_control(self, source: str) -> dict[str, Any]:
        if source not in ALLOWED_SOURCES:
            raise ValueError("Unknown control source.")
        with self._lock:
            if self._shutting_down:
                raise RuntimeError("The manager is shutting down.")
            follower = self._processes.get("follower")
            leader = self._processes.get("leader")
            managed_follower_running = bool(follower and follower.process.poll() is None)
            official_follower_running = self._s6_service_running("ai_worker_bringup")
            if not managed_follower_running and not official_follower_running:
                raise RuntimeError("Bring up a follower before enabling motion controls.")
            if official_follower_running and not self._profile:
                try:
                    profile = Path("/run/robot_type").read_text().strip().lower()
                except OSError:
                    profile = ""
                if profile in ALLOWED_PROFILES:
                    self._profile = profile
            if leader and leader.process.poll() is None:
                raise RuntimeError("Stop the LG2 leader before using manual motion controls.")
            if self._vr_running():
                raise RuntimeError("Stop VR teleop before using manual motion controls.")
            if self._s6_service_running("avatar_bringup"):
                raise RuntimeError("Stop the official LG2 leader service before enabling manual motion controls.")
            if time.monotonic() - self._joint_state_at > 0.5 or not self._joint_positions:
                raise RuntimeError("Fresh /joint_states feedback is not available yet.")
            if self._owner is not None and time.monotonic() > self._lease_until:
                self.stop_control()
            if self._owner and self._owner != source:
                raise RuntimeError(f"Motion control is already held by {self._owner}.")
            self._owner = source
            self._joint_jog_targets.clear()
            self._lift_axis = 0.0
            self._head_axes = (0.0, 0.0)
            self._lease_until = time.monotonic() + CONTROL_LEASE_SECONDS
            self._base_command_at = time.monotonic()
        return {"enabled": True, "source": source}

    def heartbeat(self, source: str) -> dict[str, Any]:
        with self._lock:
            self._require_owner(source)
            self._lease_until = time.monotonic() + CONTROL_LEASE_SECONDS
        return {"enabled": True, "source": source}

    def _require_owner(self, source: str) -> None:
        if self._owner != source or time.monotonic() > self._lease_until:
            raise RuntimeError("Motion control is not enabled for this input source.")

    def stop_control(self, source: str | None = None) -> dict[str, Any]:
        with self._lock:
            if source and self._owner and source != self._owner:
                return {"stopped": False, "owner": self._owner}
            base_was_owned = self._owner in {"browser", "gamepad", "foxglove"}
            self._owner = None
            self._cartesian_active_arm = None
            self._cartesian_gripper_hold_position = None
            self._cartesian_generation += 1
            self._lease_until = 0.0
            self._base_command = (0.0, 0.0, 0.0)
            self._base_command_at = 0.0
            self._lift_axis = 0.0
            self._head_axes = (0.0, 0.0)
            moving = set(self._last_commanded_joints)
            self._last_commanded_joints.clear()
            self._joint_jog_targets.clear()
            # Order the stop output after any already-publishing command and
            # before another enable or motion command can acquire the lock.
            try:
                if base_was_owned:
                    self._publish_zero_twist()
            finally:
                unheld = self._hold_joints(moving)
            return {"stopped": True, "unheld_joints": unheld}

    def _route_for_joint(self, name: str) -> str | None:
        if name.startswith("arm_l_joint") or name == "gripper_l_joint1":
            return COMMAND_TOPICS["arm_l"]
        if name.startswith("arm_r_joint") or name == "gripper_r_joint1":
            return COMMAND_TOPICS["arm_r"]
        if name.startswith("finger_l_joint"):
            return COMMAND_TOPICS["hand_l"]
        if name.startswith("finger_r_joint"):
            return COMMAND_TOPICS["hand_r"]
        if name.startswith("head_joint"):
            return COMMAND_TOPICS["head"]
        if name == "lift_joint":
            return COMMAND_TOPICS["lift"]
        return None

    def _publisher_for(self, topic: str) -> Any:
        if topic not in self._joint_publishers:
            self._joint_publishers[topic] = self.create_publisher(JointTrajectory, topic, 10)
        return self._joint_publishers[topic]

    def _publish_joint_positions(
        self,
        positions: dict[str, float],
        duration: float = 0.35,
        velocities: dict[str, float] | None = None,
    ) -> None:
        """Publish under the control lock so a stop orders after this command."""
        grouped: dict[str, list[tuple[str, float]]] = {}
        for name, position in positions.items():
            route = self._route_for_joint(name)
            limit = self._joint_limits.get(name)
            if route is None or limit is None:
                raise ValueError(f"Joint {name} is not supported by the active robot model.")
            if not math.isfinite(position) or position < limit["lower"] or position > limit["upper"]:
                raise ValueError(f"Target for {name} is outside its robot-description limits.")
            if route not in grouped and self.count_subscribers(route) < 1:
                raise RuntimeError(f"No active controller is listening for {name} commands.")
            grouped.setdefault(route, []).append((name, float(position)))
        for topic, items in grouped.items():
            message = JointTrajectory()
            message.header.stamp = self.get_clock().now().to_msg()
            message.joint_names = [item[0] for item in items]
            point = JointTrajectoryPoint()
            point.positions = [item[1] for item in items]
            if velocities is not None:
                point.velocities = [float(velocities.get(item[0], 0.0)) for item in items]
            seconds = max(0.05, duration)
            point.time_from_start.sec = int(seconds)
            point.time_from_start.nanosec = int((seconds % 1.0) * 1_000_000_000)
            message.points = [point]
            self._publisher_for(topic).publish(message)
            if self._owner is not None:
                self._last_commanded_joints.update(message.joint_names)

    def _hold_joints(self, joints: set[str]) -> list[str]:
        now = time.monotonic()
        by_route: dict[str, dict[str, float]] = {}
        unheld = []
        for name in sorted(joints):
            route = self._route_for_joint(name)
            position = self._joint_positions.get(name)
            limit = self._joint_limits.get(name)
            if (
                route is None or position is None or limit is None
                or now - self._joint_position_at.get(name, -math.inf) > 0.5
                or not limit["lower"] <= position <= limit["upper"]
            ):
                unheld.append(name)
                continue
            by_route.setdefault(route, {})[name] = position
        for positions in by_route.values():
            try:
                self._publish_joint_positions(positions, duration=0.2, velocities=dict.fromkeys(positions, 0.0))
            except (RuntimeError, ValueError):
                unheld.extend(positions)
        unheld.sort()
        if unheld:
            self.get_logger().warning(f"Could not send hold targets for {', '.join(unheld)}")
        return unheld

    def jog_joint(self, request: dict[str, Any]) -> dict[str, Any]:
        source = str(request.get("source", ""))
        name = str(request.get("joint", ""))
        direction = int(request.get("direction", 0))
        if direction not in {-1, 1}:
            raise ValueError("Joint direction must be -1 or 1.")
        increment = float(request.get("increment", 0.03490658503988659))
        if not math.isfinite(increment) or increment <= 0:
            raise ValueError("Joint increment must be positive.")
        duration = float(request.get("duration", 0.35))
        if not math.isfinite(duration) or not 0.05 <= duration <= 2.0:
            raise ValueError("Joint jog duration must be between 0.05 and 2 seconds.")
        with self._lock:
            self._require_owner(source)
            now = time.monotonic()
            if now - self._joint_state_at > 0.5:
                raise RuntimeError("Joint feedback is stale; motion was not sent.")
            actual = self._joint_positions.get(name)
            limit = self._joint_limits.get(name)
            previous = self._joint_jog_targets.get(name)
            if actual is None or limit is None:
                raise RuntimeError(f"No current position or limits are available for {name}.")
            maximum_increment = 0.02 if limit["unit"] == "m" else 0.17453292519943295
            step = min(increment, maximum_increment)
            start = previous[1] if previous and previous[0] == source and now - previous[2] <= 0.65 else actual
            target = min(limit["upper"], max(limit["lower"], start + direction * step))
            self._publish_joint_positions({name: target}, duration=duration)
            self._joint_jog_targets[name] = (source, target, now)
        return {
            "joint": name,
            "position": actual,
            "target": target,
            "unit": limit["unit"],
            "limited": math.isclose(target, start, rel_tol=0.0, abs_tol=1e-9),
        }

    def command_joints(self, request: dict[str, Any]) -> dict[str, Any]:
        source = str(request.get("source", ""))
        raw_positions = request.get("positions")
        if source not in ALLOWED_SOURCES:
            raise ValueError("Unknown control source.")
        if not isinstance(raw_positions, dict) or not raw_positions or len(raw_positions) > 80:
            raise ValueError("Provide one to 80 joint targets.")
        try:
            duration = float(request.get("duration", 0.8))
        except (TypeError, ValueError):
            raise ValueError("Trajectory duration must be numeric.") from None
        if not math.isfinite(duration) or not 0.2 <= duration <= 30.0:
            raise ValueError("Trajectory duration must be between 0.2 and 30 seconds.")
        positions: dict[str, float] = {}
        for name, value in raw_positions.items():
            if not isinstance(name, str) or not _is_managed_joint(name):
                raise ValueError(f"Joint {name!r} is not supported by the manager.")
            if isinstance(value, bool):
                raise ValueError(f"Target for {name} must be numeric.")
            try:
                position = float(value)
            except (TypeError, ValueError):
                raise ValueError(f"Target for {name} must be numeric.") from None
            if not math.isfinite(position):
                raise ValueError(f"Target for {name} must be finite.")
            positions[name] = position
        with self._lock:
            self._require_owner(source)
            if time.monotonic() - self._joint_state_at > 0.5:
                raise RuntimeError("Joint feedback is stale; motion was not sent.")
            for name in positions:
                self._joint_jog_targets.pop(name, None)
            self._publish_joint_positions(positions, duration=duration)
        return {"joints": list(positions), "duration": duration}

    def gripper_percent(self, request: dict[str, Any]) -> dict[str, Any]:
        source = str(request.get("source", ""))
        side = str(request.get("side", ""))
        percent = float(request.get("percent", -1))
        if side not in {"left", "right"} or not math.isfinite(percent) or not 0 <= percent <= 100:
            raise ValueError("Gripper side and 0–100 percent value are required.")
        with self._lock:
            self._require_owner(source)
            if source in {"gamepad", "foxglove"} and self._cartesian_active_arm is not None:
                return {
                    "side": side,
                    "ignored": True,
                    "reason": "Release LB/RB before controlling a gripper.",
                }
            if not self._profile:
                raise RuntimeError("No active follower profile is selected.")
            limits = self._joint_limits

            gripper_joint = f"gripper_{'l' if side == 'left' else 'r'}_joint1"
            if gripper_joint in limits:
                limit = limits[gripper_joint]
                opened = min(limit["upper"], max(limit["lower"], 0.0))
                closed = limit["upper"]
                target = opened + (closed - opened) * percent / 100.0
                self._joint_jog_targets.pop(gripper_joint, None)
                self._publish_joint_positions({gripper_joint: target}, duration=0.6)
                return {"side": side, "percent": percent, "joints": [gripper_joint], "targets": [target]}

            prefix = "l" if side == "left" else "r"
            names = [f"finger_{prefix}_joint{index}" for index in range(1, 21)]
            if not all(name in limits for name in names):
                raise RuntimeError(f"The active profile has no {side} hand controller.")
            closed_targets: dict[str, float] = {}
            for index, name in enumerate(names, start=1):
                limit = limits[name]
                lower, upper = limit["lower"], limit["upper"]
                if index in {5, 9, 13, 17}:
                    closed_targets[name] = 0.0
                elif index == 1:
                    closed_targets[name] = upper if side == "left" else lower
                elif index == 2:
                    closed_targets[name] = upper if side == "left" else lower
                elif index in {3, 4}:
                    closed_targets[name] = lower if side == "left" else upper
                elif lower >= 0:
                    closed_targets[name] = upper
                elif upper <= 0:
                    closed_targets[name] = lower
                else:
                    closed_targets[name] = 0.0
            targets = {name: value * percent / 100.0 for name, value in closed_targets.items()}
            for name in targets:
                self._joint_jog_targets.pop(name, None)
            self._publish_joint_positions(targets, duration=0.8)
        return {"side": side, "percent": percent, "joints": names, "targets": list(targets.values())}

    def base_command(self, request: dict[str, Any]) -> dict[str, Any]:
        source = str(request.get("source", ""))
        if source not in {"browser", "gamepad", "foxglove"}:
            raise ValueError("An enabled Browser + Keyboard, Gamepad, or Foxglove lease is required for base motion.")
        limits = {"x": 0.3, "y": 0.3, "yaw": 0.6, "lift_axis": 1.0, "head_pitch_axis": 1.0, "head_yaw_axis": 1.0}
        try:
            axes = [float(request.get(name, 0)) for name in limits]
        except (TypeError, ValueError, OverflowError):
            raise ValueError("Base command values must be numbers.") from None
        if not all(map(math.isfinite, axes)):
            raise ValueError("Base command values must be finite.")
        x, y, yaw, lift_axis, head_pitch_axis, head_yaw_axis = (
            max(-limit, min(limit, axis)) for axis, limit in zip(axes, limits.values())
        )
        linear_speed = math.hypot(x, y)
        if linear_speed > 0.3:
            scale = 0.3 / linear_speed
            x *= scale
            y *= scale
        with self._lock:
            self._require_owner(source)
            self._base_command = (x, y, yaw)
            self._lift_axis = lift_axis if source in {"gamepad", "foxglove"} else 0.0
            self._head_axes = (
                head_pitch_axis if source in {"gamepad", "foxglove"} else 0.0,
                head_yaw_axis if source in {"gamepad", "foxglove"} else 0.0,
            )
            accepted_lift_axis = self._lift_axis
            accepted_head_axes = self._head_axes
            self._base_command_at = time.monotonic()
            self._lease_until = time.monotonic() + CONTROL_LEASE_SECONDS
        return {
            "x": x,
            "y": y,
            "yaw": yaw,
            "lift_axis": accepted_lift_axis,
            "head_pitch_axis": accepted_head_axes[0],
            "head_yaw_axis": accepted_head_axes[1],
        }

    def topic_list(self) -> list[dict[str, Any]]:
        topics: list[dict[str, Any]] = []
        for name, types in self.get_topic_names_and_types():
            if name.startswith("/rosout") or not types:
                continue
            topics.append({
                "name": name,
                "type": types[0],
                "publishers": self.count_publishers(name),
                "subscribers": self.count_subscribers(name),
            })
        return sorted(topics, key=lambda item: item["name"])

    def subscribe_topic(self, name: str) -> dict[str, Any]:
        topic = str(name)
        if not topic.startswith("/") or len(topic) > 200:
            raise ValueError("Choose a valid ROS topic.")
        topics = {entry["name"]: entry["type"] for entry in self.topic_list()}
        msg_type = topics.get(topic)
        if not msg_type:
            raise ValueError("That topic is not currently available.")
        if msg_type in SENSOR_MESSAGE_TYPES:
            raise ValueError("Large image and point-cloud topics are viewed in Foxglove.")
        parts = msg_type.split("/")
        if len(parts) != 3 or parts[1] != "msg":
            raise ValueError("Only ROS message topics can be inspected here.")
        module = importlib.import_module(f"{parts[0]}.msg")
        message_class = getattr(module, parts[2])
        with self._lock:
            generation = self._topic_subscription_generation + 1

            def callback(message: Any) -> None:
                value = _safe_message(message)
                with self._lock:
                    if generation == self._topic_subscription_generation:
                        self._last_topic_value = value
                        self._topic_value_at = time.time()

            previous = self._topic_subscription
            self._topic_subscription = self.create_subscription(message_class, topic, callback, 10)
            self._topic_subscription_generation = generation
            self._last_topic_value = None
            self._topic_value_at = 0.0
            self._topic_subscription_name = topic
        if previous is not None:
            self.destroy_subscription(previous)
        return {"topic": topic, "type": msg_type}

    def topic_value(self) -> dict[str, Any]:
        with self._lock:
            return {
                "topic": self._topic_subscription_name,
                "value": self._last_topic_value,
                "updated_at": self._topic_value_at or None,
            }

    def state(self) -> dict[str, Any]:
        now = time.monotonic()
        topics = self.topic_list()
        topic_by_name = {item["name"]: item for item in topics}
        with self._lock:
            positions = dict(self._joint_positions)
            velocities = dict(self._joint_velocities)
            limits = dict(self._joint_limits)
            joint_age = now - self._joint_state_at if self._joint_state_at else None
            battery_cache = dict(self._batteries)
            processes = dict(self._processes)
            owner = self._owner if now <= self._lease_until else None
            profile = self._profile

        batteries = {}
        for side, topic in BATTERY_TOPICS.items():
            value = battery_cache.get(topic)
            topic_info = topic_by_name.get(topic)
            batteries[topic] = {
                "side": side,
                "percentage": value["percentage"] if value else None,
                "charge_status": value["charge_status"] if value else None,
                "voltage": value["voltage"] if value else None,
                "fresh": bool(value and now - value["stamp"] < 3.0),
                "present": bool(topic_info and topic_info["publishers"] > 0),
            }

        def publisher_health(label: str, topic: str) -> dict[str, Any]:
            info = topic_by_name.get(topic)
            publishers = int(info["publishers"]) if info else 0
            return {
                "label": label,
                "topic": topic,
                "present": info is not None,
                "publishers": publishers,
                "healthy": publishers > 0,
                "detail": f"{publishers} {'publisher' if publishers == 1 else 'publishers'}" if publishers else "No active publisher",
            }

        camera_health = [
            publisher_health(CAMERA_LABELS[key], topic)
            for key, topic in CAMERA_TOPICS.items()
        ]
        lidar_health = [
            publisher_health(LIDAR_LABELS[key], topic)
            for key, topic in LIDAR_TOPICS.items()
        ]

        battery_topics = [item for item in topics if item["type"] == "sensor_msgs/msg/BatteryState"]
        for topic in battery_topics:
            if topic["name"] not in self._batteries:
                self._ensure_battery_subscription(topic["name"])

        camera_topics = [
            item for item in topics
            if item["type"] in {"sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"}
            and item["publishers"] > 0
        ]
        lidar_topics = [
            item for item in topics
            if item["type"] in {"sensor_msgs/msg/LaserScan", "sensor_msgs/msg/PointCloud2"}
            and item["publishers"] > 0
        ]
        joints = []
        for name, position in positions.items():
            if not _is_managed_joint(name) or name not in limits:
                continue
            route = self._route_for_joint(name)
            joints.append({
                "name": name,
                "position": position,
                "velocity": velocities.get(name),
                "unit": limits[name]["unit"],
                "lower": limits[name]["lower"],
                "upper": limits[name]["upper"],
                "available": bool(route and self.count_subscribers(route) > 0),
            })
        command_routes = {}
        for key, topic in COMMAND_TOPICS.items():
            routed_joints = [
                name for name in limits
                if _is_managed_joint(name) and self._route_for_joint(name) == topic
            ]
            if not routed_joints:
                continue
            subscribers = self.count_subscribers(topic)
            label = COMMAND_ROUTE_LABELS[key]
            if key == "arm_l" and "gripper_l_joint1" in routed_joints:
                label = "Left arm and gripper controller"
            command_routes[key] = {
                "label": label,
                "topic": topic,
                "subscribers": subscribers,
                "healthy": subscribers > 0,
            }
        process_state: dict[str, Any] = {}
        node_names = self.get_node_names()
        moveit_services_ready = self._cartesian_services_ready()
        moveit_running = moveit_services_ready or "move_group" in node_names
        foxglove_external_running = self._foxglove_port_open()
        for role in ("follower", "leader", "zenoh", "foxglove", "video_record", "moveit", "vr_controller"):
            managed = processes.get(role)
            managed_running = bool(managed and managed.process.poll() is None)
            service_name = {"follower": "ai_worker_bringup", "leader": "avatar_bringup"}.get(role)
            external_running = bool(
                (service_name and self._s6_service_running(service_name))
                or (role == "moveit" and moveit_running and not managed_running)
                or (role == "foxglove" and foxglove_external_running and not managed_running)
            )
            running = managed_running or external_running
            profile_name = managed.profile if managed else None
            if role == "leader" and external_running and not profile_name:
                profile_name = "lg2"
            if role == "follower" and external_running and not profile_name:
                try:
                    profile_name = Path("/run/robot_type").read_text().strip().lower()
                except OSError:
                    profile_name = "official"
            log_lines = managed.logs(80) if managed else []
            if external_running and not managed and service_name:
                log_path = "/var/log/ai_worker_bringup/current" if role == "follower" else "/var/log/avatar_bringup/current"
                log_lines = self._tail_log(log_path, 80)
            process_state[role] = {
                "running": running,
                "profile": profile_name,
                "cameras": list(managed.cameras) if role == "video_record" and managed_running and managed else [],
                "managed_by": "manager" if managed_running else ("s6" if service_name and external_running else ("external" if role in {"moveit", "foxglove"} and external_running else None)),
                "pid": managed.process.pid if managed_running and managed else None,
                "started_at": managed.started_at if managed_running and managed else None,
                "logs": [line.rstrip("\r\n") for line in log_lines],
            }
        ros_topics = len(topics)
        return {
            "ros_connected": len(node_names) > 1,
            "nodes": sorted(node_names),
            "topic_count": ros_topics,
            "follower_profile": profile,
            "processes": process_state,
            "joint_feedback": {
                "available": joint_age is not None and joint_age < 0.5,
                "age_seconds": joint_age,
                "count": len(joints),
                "topic": "/joint_states",
                "present": "/joint_states" in topic_by_name,
                "publishers": int(topic_by_name.get("/joint_states", {}).get("publishers", 0)),
            },
            "joints": sorted(joints, key=lambda item: item["name"]),
            "batteries": batteries,
            "camera_topics": camera_topics,
            "lidar_topics": lidar_topics,
            "camera_health": camera_health,
            "lidar_health": lidar_health,
            "command_routes": command_routes,
            "control_owner": owner,
            "cartesian_ready": self._cartesian_services_ready(),
            "cartesian_status": self._cartesian_status(),
            "selected_topic": self.topic_value(),
        }

    def _cartesian_status(self) -> str:
        if self._cartesian is None:
            return f"Cartesian control unavailable: {CARTESIAN_IMPORT_ERROR or 'MoveIt Python interfaces are unavailable.'}"
        if not self._cartesian.available:
            return self._cartesian.get_status_message()
        if not self._cartesian_services_ready():
            return "Waiting for MoveIt /compute_fk and /compute_ik services."
        return "MoveIt forward and inverse kinematics services are ready."

    def _cartesian_services_ready(self) -> bool:
        return bool(self._cartesian and self._cartesian.services_ready())

    @staticmethod
    def _cartesian_joint_names(arm: str) -> list[str]:
        if arm not in {"arm_l", "arm_r"}:
            raise ValueError("Choose the left or right arm.")
        return [f"{arm}_joint{index}" for index in range(1, 8)]

    def _cartesian_seed_positions(self, arm: str) -> list[float]:
        names = self._cartesian_joint_names(arm)
        with self._lock:
            if time.monotonic() - self._joint_state_at > 0.5:
                raise RuntimeError("Fresh joint feedback is required for Cartesian control.")
            if self._cartesian_active_arm == arm and arm in self._cartesian_targets:
                return list(self._cartesian_targets[arm][0])
            positions = dict(self._joint_positions)
        if any(name not in positions for name in names):
            raise RuntimeError(f"Current joint feedback is incomplete for {arm}.")
        return [positions[name] for name in names]

    def _publish_cartesian_arm(self, arm: str, positions: list[float]) -> None:
        names = self._cartesian_joint_names(arm)
        if len(positions) != len(names):
            raise ValueError("MoveIt returned an unexpected number of arm joints.")
        with self._lock:
            if self._owner not in {"gamepad", "foxglove"}:
                raise RuntimeError("Cartesian arm control is not enabled for this input source.")
            self._require_owner(self._owner)
            if self._cartesian_active_arm != arm:
                raise RuntimeError("LB or RB was released; Cartesian arm command was canceled.")
            if self._cartesian_command_generation != self._cartesian_generation:
                raise RuntimeError("Cartesian control changed before IK completed; command was canceled.")
            now = time.monotonic()
            previous = self._cartesian_targets.get(arm)
            if previous:
                reference_positions, previous_at = previous
                elapsed = max(0.04, min(0.5, now - previous_at))
            else:
                reference_positions = self._cartesian_seed_positions(arm)
                elapsed = 0.16
            velocities = {
                name: max(-0.7, min(0.7, (target - reference) / elapsed))
                for name, target, reference in zip(names, positions, reference_positions)
            }
            command_positions = dict(zip(names, positions))
            if arm == "arm_l":
                # The left 2F gripper shares arm_l_controller with the arm.
                # Explicitly hold it in every partial Cartesian trajectory so
                # replacing an arm trajectory cannot continue an older gripper
                # trajectory on that controller.
                gripper_position = self._cartesian_gripper_hold_position
                if gripper_position is not None:
                    command_positions["gripper_l_joint1"] = gripper_position
                    velocities["gripper_l_joint1"] = 0.0
            self._publish_joint_positions(
                command_positions,
                duration=0.16,
                velocities=velocities,
            )
            self._cartesian_targets[arm] = (list(positions), now)

    def start_moveit(self) -> dict[str, Any]:
        with self._lock:
            follower = self._processes.get("follower")
            leader = self._processes.get("leader")
            follower_running = bool(follower and follower.process.poll() is None)
            leader_running = bool(leader and leader.process.poll() is None)
            profile = self._profile
        official_follower = self._s6_service_running("ai_worker_bringup")
        if not follower_running and not official_follower:
            raise RuntimeError("Start the follower before MoveIt.")
        if leader_running or self._s6_service_running("avatar_bringup"):
            raise RuntimeError("Stop the LG2 leader before starting MoveIt arm controls.")
        if not profile and official_follower:
            try:
                profile = Path("/run/robot_type").read_text().strip().lower()
            except OSError:
                profile = ""
        if profile not in {"sg2", "sg2l_sh5r"}:
            raise RuntimeError("Cartesian arm control currently supports SG2 and SG2-left / SH5-right profiles.")
        if not self._cartesian or not self._cartesian.available:
            raise RuntimeError(self._cartesian_status())
        if self._cartesian_services_ready() or "move_group" in self.get_node_names():
            return {"running": True, "already_running": True, "role": "moveit", "managed_by": "external"}
        command = [
            "ros2", "launch", "ffw_moveit_config", "moveit.launch.py",
            "model:=sg2", "start_rviz:=false", "use_sim:=false",
        ]
        return self._start_process("moveit", command, profile=profile)

    def cartesian_sync(self, request: dict[str, Any]) -> dict[str, Any]:
        source = str(request.get("source", ""))
        arm = str(request.get("arm", ""))
        if source not in {"gamepad", "foxglove"}:
            raise ValueError("Cartesian arm control is available in Gamepad or Foxglove control mode.")
        if arm not in {"arm_l", "arm_r"}:
            raise ValueError("Choose the left or right arm.")
        with self._lock:
            self._require_owner(source)
            if time.monotonic() - self._joint_state_at > 0.5:
                raise RuntimeError("Fresh joint feedback is required for Cartesian control.")
            self._cartesian_generation += 1
            generation = self._cartesian_generation
        if not self._cartesian_services_ready():
            raise RuntimeError(self._cartesian_status())
        with self._cartesian_lock:
            if not self._cartesian.sync_to_current_pose(arm):
                raise RuntimeError(self._cartesian.get_status_message())
            with self._lock:
                if self._cartesian_generation != generation or self._owner != source:
                    raise RuntimeError("LB or RB was released while syncing; Cartesian mode was not enabled.")
                self._require_owner(source)
                self._cartesian_targets.pop(arm, None)
                initial_positions = self._cartesian_seed_positions(arm)
                gripper_hold_position = None
                if arm == "arm_l":
                    gripper_hold_position = self._joint_positions.get("gripper_l_joint1")
                    if gripper_hold_position is None:
                        raise RuntimeError("Current joint feedback is incomplete for the left gripper.")
                    self._publish_joint_positions(
                        {"gripper_l_joint1": gripper_hold_position},
                        duration=0.2,
                        velocities={"gripper_l_joint1": 0.0},
                    )
                self._cartesian_active_arm = arm
                self._cartesian_targets[arm] = (initial_positions, time.monotonic())
                self._cartesian_gripper_hold_position = gripper_hold_position
        return {"arm": arm, "synced": True}

    def cartesian_release(self, request: dict[str, Any]) -> dict[str, Any]:
        source = str(request.get("source", ""))
        with self._lock:
            if self._owner == source:
                active_arm = self._cartesian_active_arm
                self._cartesian_active_arm = None
                self._cartesian_gripper_hold_position = None
                self._cartesian_generation += 1
                if active_arm:
                    self._hold_joints(set(self._cartesian_joint_names(active_arm)))
        return {"released": True}

    def cartesian_jog(self, request: dict[str, Any]) -> dict[str, Any]:
        source = str(request.get("source", ""))
        arm = str(request.get("arm", ""))
        if source not in {"gamepad", "foxglove"}:
            raise ValueError("Cartesian arm control is available in Gamepad or Foxglove control mode.")
        if arm not in {"arm_l", "arm_r"}:
            raise ValueError("Choose the left or right arm.")
        deltas = {}
        for key, maximum in (("dx", 0.016), ("dy", 0.016), ("dz", 0.016),
                             ("droll", 0.08), ("dpitch", 0.08), ("dyaw", 0.08)):
            try:
                value = float(request.get(key, 0.0))
            except (TypeError, ValueError):
                raise ValueError(f"Cartesian delta {key} must be numeric.") from None
            if not math.isfinite(value) or abs(value) > maximum:
                raise ValueError(f"Cartesian delta {key} exceeds the per-command limit.")
            deltas[key] = value
        with self._lock:
            self._require_owner(source)
            if self._cartesian_active_arm != arm:
                raise RuntimeError("Hold LB or RB to select the arm before sending Cartesian motion.")
            generation = self._cartesian_generation
            if time.monotonic() - self._joint_state_at > 0.5:
                raise RuntimeError("Fresh joint feedback is required for Cartesian control.")
        if not self._cartesian_services_ready():
            raise RuntimeError(self._cartesian_status())
        with self._cartesian_lock:
            with self._lock:
                if generation != self._cartesian_generation or self._cartesian_active_arm != arm:
                    raise RuntimeError("LB or RB was released; Cartesian arm motion was canceled.")
                self._cartesian_command_generation = generation
            try:
                if not self._cartesian.jog(arm, **deltas):
                    raise RuntimeError(self._cartesian.get_status_message())
            finally:
                with self._lock:
                    self._cartesian_command_generation = None
        return {"arm": arm, "commanded": True}

    def _ensure_battery_subscription(self, topic: str) -> None:
        if topic in self._battery_subscriptions:
            return
        callback = lambda message, selected=topic: self._battery_cb(message, selected)
        self._battery_subscriptions[topic] = self.create_subscription(BatteryState, topic, callback, 10)

    @staticmethod
    def _tail_log(path: str, limit: int) -> list[str]:
        try:
            with open(path, "rb") as stream:
                stream.seek(0, os.SEEK_END)
                size = stream.tell()
                stream.seek(max(0, size - 262144), os.SEEK_SET)
                data = stream.read().decode("utf-8", errors="replace")
        except OSError:
            return []
        return data.splitlines()[-limit:]

    def process_logs(self, role: str) -> dict[str, Any]:
        managed = self._processes.get(role)
        if not managed:
            service = {"follower": "ai_worker_bringup", "leader": "avatar_bringup"}.get(role)
            if service and self._s6_service_running(service):
                log_path = f"/var/log/{service}/current"
                lines = self._tail_log(log_path, 300)
                return {"role": role, "running": True, "managed_by": "s6", "lines": lines}
            completed = self._completed_process_logs.get(role)
            if completed:
                return dict(completed)
            return {"role": role, "running": False, "lines": []}
        return {
            "role": role,
            "running": managed.process.poll() is None,
            "profile": managed.profile,
            "command": managed.command,
            "started_at": managed.started_at,
            "lines": managed.logs(300),
        }

    def dispatch_request(self, request: dict[str, Any]) -> Any:
        operation = request.get("op")
        if operation == "state":
            return self.state()
        if operation == "robot_model":
            return self.robot_model()
        if operation == "mesh_asset":
            return self.mesh_asset(str(request.get("uri", "")))
        if operation == "start_follower":
            return self.start_follower(request)
        if operation == "stop_follower":
            self.stop_control()
            self._stop_process("vr_controller")
            moveit = self._stop_process("moveit")
            follower = self._stop_process("follower")
            return {"moveit": moveit, "follower": follower}
        if operation == "start_moveit":
            return self.start_moveit()
        if operation == "stop_moveit":
            return self._stop_process("moveit")
        if operation == "start_vr_controller":
            return self.start_vr_controller()
        if operation == "stop_vr_controller":
            return self._stop_process("vr_controller")
        if operation == "start_leader":
            return self.start_leader()
        if operation == "stop_leader":
            return self._stop_process("leader")
        if operation == "start_zenoh":
            return self.start_zenoh()
        if operation == "stop_zenoh":
            return self._stop_process("zenoh")
        if operation == "start_foxglove":
            return self.start_foxglove()
        if operation == "stop_foxglove":
            return self._stop_process("foxglove")
        if operation == "start_video":
            return self.start_video_recording(request)
        if operation == "stop_video":
            return self._stop_process("video_record")
        if operation == "enable_control":
            return self.enable_control(str(request.get("source", "")))
        if operation == "heartbeat":
            return self.heartbeat(str(request.get("source", "")))
        if operation == "stop_control":
            return self.stop_control(request.get("source"))
        if operation == "jog_joint":
            return self.jog_joint(request)
        if operation == "command_joints":
            return self.command_joints(request)
        if operation == "cartesian_sync":
            return self.cartesian_sync(request)
        if operation == "cartesian_jog":
            return self.cartesian_jog(request)
        if operation == "cartesian_release":
            return self.cartesian_release(request)
        if operation == "gripper":
            return self.gripper_percent(request)
        if operation == "base":
            return self.base_command(request)
        if operation == "topics":
            return self.topic_list()
        if operation == "topic_subscribe":
            return self.subscribe_topic(str(request.get("topic", "")))
        if operation == "topic_value":
            return self.topic_value()
        if operation == "camera_preview_start":
            return self.start_camera_preview()
        if operation == "camera_preview_frames":
            return self.camera_preview_frames(
                request.get("since", {}), live=request.get("live") is True, selected_camera=request.get("camera")
            )
        if operation == "camera_preview_stop":
            return self.stop_camera_preview()
        if operation == "logs":
            return self.process_logs(str(request.get("role", "follower")))
        if operation == "shutdown":
            with self._lock:
                self._shutting_down = True
            self.stop_control()
            self.stop_camera_preview()
            for role in ("video_record", "foxglove", "vr_controller", "leader", "moveit", "follower", "zenoh"):
                with self._lock:
                    managed = self._processes.get(role)
                if managed:
                    self._stop_process(role, stop_official_service=False)
            return {"shutdown": True}
        raise ValueError(f"Unsupported manager operation: {operation}")


def _is_managed_joint(name: str) -> bool:
    return (
        name.startswith("arm_l_joint")
        or name.startswith("arm_r_joint")
        or name.startswith("head_joint")
        or name == "lift_joint"
        or name.startswith("finger_l_joint")
        or name.startswith("finger_r_joint")
        or name in {"gripper_l_joint1", "gripper_r_joint1"}
    )


def _safe_message(message: Any, depth: int = 0) -> Any:
    if depth > 5:
        return "…"
    if isinstance(message, float):
        return message if math.isfinite(message) else None
    if isinstance(message, str):
        return message if len(message) <= 4096 else message[:4096] + "…"
    if isinstance(message, (int, bool)) or message is None:
        return message
    if isinstance(message, bytes):
        return f"<{len(message)} bytes>"
    if isinstance(message, (list, tuple)):
        return [_safe_message(item, depth + 1) for item in message[:100]]
    if hasattr(message, "get_fields_and_field_types"):
        result: dict[str, Any] = {}
        for key in message.get_fields_and_field_types():
            result[key] = _safe_message(getattr(message, key), depth + 1)
        return result
    if hasattr(message, "tolist"):
        return _safe_message(message.tolist(), depth + 1)
    if hasattr(message, "__iter__"):
        try:
            return [_safe_message(item, depth + 1) for item in list(message)[:100]]
        except TypeError:
            pass
    return str(message)


def main() -> int:
    rclpy.init()
    node = ManagerRosNode()
    executor_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    executor_thread.start()
    stopping = False

    def stop_signal(_signum: int, _frame: Any) -> None:
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop_signal)
    signal.signal(signal.SIGINT, stop_signal)
    output_lock = threading.Lock()
    workers_lock = threading.Lock()
    request_workers: set[threading.Thread] = set()

    def answer_request(request: Any) -> None:
        try:
            request_id = request.get("id") if isinstance(request, dict) else None
            result = node.dispatch_request(request)
            response = {"id": request_id, "ok": True, "result": result}
        except Exception as exc:
            response = {
                "id": request.get("id") if isinstance(request, dict) else None,
                "ok": False,
                "error": str(exc),
            }
            node.get_logger().warning(f"Manager request failed: {exc}")
        try:
            payload = json.dumps(response, separators=(",", ":"), allow_nan=False) + "\n"
            with output_lock:
                sys.stdout.write(payload)
                sys.stdout.flush()
        except (BrokenPipeError, OSError):
            pass
        finally:
            with workers_lock:
                request_workers.discard(threading.current_thread())

    try:
        for line in sys.stdin:
            if stopping:
                break
            try:
                request = json.loads(line)
            except Exception as exc:
                request = {"id": None, "op": "invalid"}
                node.get_logger().warning(f"Could not decode manager request: {exc}")
            if isinstance(request, dict) and request.get("op") in {
                "state", "cartesian_sync", "cartesian_jog", "camera_preview_frames", "start_foxglove", "robot_model"
            }:
                worker = threading.Thread(target=answer_request, args=(request,), daemon=True)
                with workers_lock:
                    request_workers.add(worker)
                worker.start()
            else:
                answer_request(request)
    except (BrokenPipeError, OSError):
        pass
    finally:
        with workers_lock:
            active_workers = list(request_workers)
        for worker in active_workers:
            worker.join(timeout=2.0)
        try:
            node.dispatch_request({"op": "shutdown"})
        except Exception:
            traceback.print_exc(file=sys.stderr)
        rclpy.shutdown()
        executor_thread.join(timeout=2.0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
