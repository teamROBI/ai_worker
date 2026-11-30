#!/usr/bin/env bash
set -eo pipefail

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
COLCON_WS="${COLCON_WS:-/root/ros2_ws}"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"
WORKSPACE_SETUP="${COLCON_WS}/install/setup.bash"
PACKAGE_SOURCE="${COLCON_WS}/src/ai_worker/custom/robot/bringup/ffw_custom_robot"
CUSTOM_PACKAGE="${PACKAGE_SOURCE}/package.xml"
BUILD_MARKER="${COLCON_WS}/build/ffw_custom_robot/.sg2l_sh5r_build_complete"

if [[ ! -r "${ROS_SETUP}" ]]; then
  echo "ROS setup not found: ${ROS_SETUP}" >&2
  echo "Run this script inside the ai_worker ROS container." >&2
  exit 1
fi

if [[ ! -f "${WORKSPACE_SETUP}" ]]; then
  echo "Workspace setup not found: ${WORKSPACE_SETUP}" >&2
  exit 1
fi

if [[ ! -f "${CUSTOM_PACKAGE}" ]]; then
  echo "Custom package not found: ${CUSTOM_PACKAGE}" >&2
  echo "Check that the repository is mounted at ${COLCON_WS}/src/ai_worker." >&2
  exit 1
fi

source "${ROS_SETUP}"
source "${WORKSPACE_SETUP}"

cd "${COLCON_WS}"
NEEDS_BUILD=0
if ! ros2 pkg prefix ffw_custom_robot >/dev/null 2>&1; then
  NEEDS_BUILD=1
elif [[ ! -f "${BUILD_MARKER}" ]]; then
  NEEDS_BUILD=1
elif [[ -n "$(find "${PACKAGE_SOURCE}" -type f ! -name README.md \
    -newer "${BUILD_MARKER}" -print -quit)" ]]; then
  NEEDS_BUILD=1
fi

if (( NEEDS_BUILD )); then
  echo "Building ffw_custom_robot..."
  colcon build --packages-select ffw_custom_robot
  mkdir -p "${COLCON_WS}/build/ffw_custom_robot"
  touch "${BUILD_MARKER}"
  source "${WORKSPACE_SETUP}"
else
  echo "ffw_custom_robot is current; skipping build."
fi

exec python3 - ros2 launch ffw_custom_robot \
  ffw_sg2l_sh5r_follower_ai.launch.py "$@" <<'PY'
import os
import signal
import subprocess
import sys
import time


def process_group_exists(process_group_id):
    try:
        os.killpg(process_group_id, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def wait_for_process_group_exit(process_group_id, timeout_seconds):
    deadline = time.monotonic() + timeout_seconds
    while process_group_exists(process_group_id):
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.1)
    return True


def signal_process_group(process_group_id, signal_number):
    try:
        os.killpg(process_group_id, signal_number)
    except ProcessLookupError:
        pass


def terminate_process_group(process_group_id):
    if not process_group_exists(process_group_id):
        return

    print(
        "ROS launch left child processes running; sending SIGTERM to its process group.",
        file=sys.stderr,
        flush=True,
    )
    signal_process_group(process_group_id, signal.SIGTERM)
    if not wait_for_process_group_exit(process_group_id, 3.0):
        print(
            "ROS launch children did not stop after SIGTERM; sending SIGKILL.",
            file=sys.stderr,
            flush=True,
        )
        signal_process_group(process_group_id, signal.SIGKILL)
        wait_for_process_group_exit(process_group_id, 1.0)


def main():
    process = subprocess.Popen(sys.argv[1:], start_new_session=True)
    received_signal = None
    signal_time = None

    def forward_signal(signal_number, _frame):
        nonlocal received_signal, signal_time
        if received_signal is None:
            received_signal = signal_number
            signal_time = time.monotonic()
            try:
                process.send_signal(signal_number)
            except ProcessLookupError:
                pass
        else:
            signal_process_group(process.pid, signal.SIGTERM)

    signal.signal(signal.SIGINT, forward_signal)
    signal.signal(signal.SIGTERM, forward_signal)

    while True:
        try:
            return_code = process.wait(timeout=0.25)
            break
        except subprocess.TimeoutExpired:
            if signal_time is not None and time.monotonic() - signal_time >= 20.0:
                print(
                    "ROS launch did not exit after the interrupt; stopping its process group.",
                    file=sys.stderr,
                    flush=True,
                )
                terminate_process_group(process.pid)
                return_code = process.wait()
                break

    grace_period = 5.0 if received_signal is not None else 1.0
    if not wait_for_process_group_exit(process.pid, grace_period):
        terminate_process_group(process.pid)

    if return_code < 0:
        return 128 + -return_code
    return return_code


raise SystemExit(main())
PY
