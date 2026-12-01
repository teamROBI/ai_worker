#!/usr/bin/env bash
# Start the robot's custom manager over SSH, then open its web UI on this PC.

set -euo pipefail

ROBOT_SSH_ALIAS="${ROBOT_SSH_ALIAS:-ai_worker}"
MANAGER_URL="${CUSTOM_MANAGER_URL:-https://192.168.6.2:8443}"
START_TIMEOUT="${CUSTOM_MANAGER_START_TIMEOUT:-45}"

for command in ssh gnome-terminal curl xdg-open; do
    if ! command -v "$command" >/dev/null 2>&1; then
        echo "ERROR: required command '$command' was not found." >&2
        exit 1
    fi
done

# Reuse an already-running manager instead of trying to bind port 8443 twice.
if curl --insecure --fail --silent --show-error --connect-timeout 1 --max-time 2 \
    "$MANAGER_URL" >/dev/null 2>&1; then
    xdg-open "$MANAGER_URL" >/dev/null 2>&1 &
    exit 0
fi

# Keep the SSH session visible for output. The Stop Robot Custom Manager icon
# sends the manager's graceful shutdown signal, so a keyboard is not required.
gnome-terminal --wait --title="Robot Custom Manager" -- \
    ssh -tt "$ROBOT_SSH_ALIAS" \
    'bash ~/ai_worker/custom/robot/scripts/run_custom_manager.sh' &
terminal_pid=$!

for ((elapsed = 0; elapsed < START_TIMEOUT; elapsed++)); do
    if curl --insecure --fail --silent --show-error --connect-timeout 1 --max-time 2 \
        "$MANAGER_URL" >/dev/null 2>&1; then
        xdg-open "$MANAGER_URL" >/dev/null 2>&1 &
        wait "$terminal_pid" || true
        exit 0
    fi

    if ! kill -0 "$terminal_pid" 2>/dev/null; then
        echo "ERROR: the SSH terminal exited before the manager became available." >&2
        exit 1
    fi

    sleep 1
done

echo "ERROR: the manager did not respond at $MANAGER_URL within ${START_TIMEOUT}s." >&2
echo "Check the SSH terminal for errors and confirm the Ally is on the robot network." >&2
exit 1
