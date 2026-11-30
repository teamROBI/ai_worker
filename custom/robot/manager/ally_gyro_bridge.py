#!/usr/bin/env python3
"""Serve the Ally X IIO gyro to a manager session on the trusted robot LAN.

The sensor is sampled only after the manager requests it and stops on an
explicit stop packet or a missed heartbeat. HHD's motion input should be off
while this helper is reading the same IIO sensor.
"""

from __future__ import annotations

import argparse
import json
import math
import select
import socket
import struct
import time
from pathlib import Path
from typing import Any


DEFAULT_IIO_ROOT = Path("/sys/bus/iio/devices")
DEFAULT_PORT = 26761
DEFAULT_RATE = 50
HEARTBEAT_TIMEOUT = 1.0
AXES = ("x", "y", "z")


def _find_gyro_device(root: Path) -> Path:
    devices = sorted(root.glob("iio:device*"))
    for device in devices:
        try:
            name = (device / "name").read_text().strip().lower()
        except OSError:
            continue
        if "bmi323" not in name:
            continue
        if all((device / f"in_anglvel_{axis}_raw").is_file() for axis in AXES):
            return device
    raise RuntimeError(f"No BMI323 IIO gyro with X/Y/Z channels was found under {root}.")


def _gyro_scale(device: Path) -> float:
    candidates = (
        device / "in_anglvel_scale",
        *(device / f"in_anglvel_{axis}_scale" for axis in AXES),
    )
    for candidate in candidates:
        try:
            scale = float(candidate.read_text().strip())
        except (OSError, ValueError):
            continue
        if math.isfinite(scale) and scale > 0:
            return scale
    # HHD's Ally configuration uses this BMI323 angular-velocity scale.
    return 0.000266


def _read_gyro(device: Path, scale: float) -> tuple[float, float, float]:
    raw = []
    for axis in AXES:
        try:
            raw.append(float((device / f"in_anglvel_{axis}_raw").read_text().strip()))
        except OSError as exc:
            raise RuntimeError(
                f"Could not read BMI323 {axis.upper()} channel ({exc}). Turn off HHD motion input; it may own the IIO buffer."
            ) from exc
        except ValueError as exc:
            raise RuntimeError(f"BMI323 {axis.upper()} channel returned a non-numeric value.") from exc

    if not all(math.isfinite(value) for value in raw):
        raise RuntimeError("BMI323 returned a non-finite gyro value.")

    # Match HHD's ROG Ally axis mapping: X, Z, -Y.
    gx, gy, gz = raw[0] * scale, raw[2] * scale, -raw[1] * scale
    return gx, gy, gz


def _send_error(sock: socket.socket, address: tuple[str, int], session: str, message: str) -> None:
    payload = json.dumps({"message": message}, separators=(",", ":")).encode("utf-8")
    sock.sendto(b"ERR1" + session.encode("ascii") + payload, address)


def _read_control(packet: bytes) -> dict[str, Any] | None:
    try:
        value = json.loads(packet.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError):
        return None
    return value if isinstance(value, dict) else None


def run(port: int, default_rate: int, iio_root: Path) -> None:
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(("0.0.0.0", port))
    udp.setblocking(False)
    print(f"Ally IIO gyro bridge listening on UDP {port}; waiting for manager requests.", flush=True)

    session: str | None = None
    manager_address: tuple[str, int] | None = None
    sensor: Path | None = None
    scale = 0.000266
    sample_period = 1.0 / default_rate
    next_sample = 0.0
    last_heartbeat = 0.0
    last_error = ""
    last_error_sent = 0.0
    next_sensor_search = 0.0

    try:
        while True:
            now = time.monotonic()
            timeout = 0.1
            if session and manager_address:
                timeout = max(0.0, min(timeout, next_sample - now))
            readable, _, _ = select.select([udp], [], [], timeout)
            if readable:
                try:
                    packet, address = udp.recvfrom(2048)
                except OSError:
                    continue
                request = _read_control(packet)
                if request is None:
                    continue
                operation = request.get("op")
                request_session = request.get("session")
                if not isinstance(request_session, str) or len(request_session) != 16:
                    continue
                if operation == "start":
                    session = request_session
                    manager_address = address
                    try:
                        rate = int(request.get("rate", default_rate))
                    except (TypeError, ValueError):
                        rate = default_rate
                    rate = max(10, min(100, rate))
                    sample_period = 1.0 / rate
                    last_heartbeat = time.monotonic()
                    next_sample = last_heartbeat
                    last_error = ""
                    try:
                        sensor = _find_gyro_device(iio_root)
                        scale = _gyro_scale(sensor)
                        _read_gyro(sensor, scale)
                        print(f"Gyro session active from {address[0]} at {rate} Hz using {sensor}.", flush=True)
                    except (OSError, RuntimeError) as exc:
                        sensor = None
                        last_error = str(exc)
                        _send_error(udp, address, session, last_error)
                        last_error_sent = time.monotonic()
                        next_sensor_search = last_error_sent + 1.0
                        print(f"Gyro sensor not ready: {last_error}", flush=True)
                elif request_session == session and manager_address == address:
                    if operation == "ping":
                        last_heartbeat = time.monotonic()
                    elif operation == "stop":
                        print("Gyro session stopped by manager.", flush=True)
                        session = None
                        manager_address = None
                        sensor = None
                        last_error = ""

            now = time.monotonic()
            if session and manager_address:
                if now - last_heartbeat > HEARTBEAT_TIMEOUT:
                    print("Gyro session expired after missed manager heartbeat.", flush=True)
                    session = None
                    manager_address = None
                    sensor = None
                    last_error = ""
                    continue
                if now < next_sample:
                    continue
                next_sample = now + sample_period
                if sensor is None and now >= next_sensor_search:
                    try:
                        sensor = _find_gyro_device(iio_root)
                        scale = _gyro_scale(sensor)
                        last_error = ""
                        print(f"Gyro sensor found: {sensor}.", flush=True)
                    except (OSError, RuntimeError) as exc:
                        last_error = str(exc)
                        next_sensor_search = now + 1.0
                if sensor is None:
                    if last_error and now - last_error_sent >= 1.0:
                        _send_error(udp, manager_address, session, last_error)
                        last_error_sent = now
                    continue
                try:
                    gx, gy, gz = _read_gyro(sensor, scale)
                except RuntimeError as exc:
                    last_error = str(exc)
                    sensor = None
                    next_sensor_search = now + 1.0
                    if now - last_error_sent >= 1.0:
                        _send_error(udp, manager_address, session, last_error)
                        last_error_sent = now
                    continue
                last_error = ""
                timestamp_us = time.monotonic_ns() // 1000
                payload = b"IMU1" + session.encode("ascii") + struct.pack("<Qfff", timestamp_us, gx, gy, gz)
                try:
                    udp.sendto(payload, manager_address)
                except OSError:
                    pass
    finally:
        udp.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--rate", type=int, default=DEFAULT_RATE)
    parser.add_argument("--iio-root", type=Path, default=DEFAULT_IIO_ROOT)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if not 10 <= args.rate <= 100:
        parser.error("--rate must be between 10 and 100")
    run(args.port, args.rate, args.iio_root)


if __name__ == "__main__":
    main()
