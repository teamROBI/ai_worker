#!/usr/bin/env bash
# Gracefully stop the robot manager from a touch-launched Ubuntu app.

set -euo pipefail

ROBOT_SSH_ALIAS="${ROBOT_SSH_ALIAS:-ai_worker}"

for command in ssh gnome-terminal; do
    if ! command -v "$command" >/dev/null 2>&1; then
        echo "ERROR: required command '$command' was not found." >&2
        exit 1
    fi
done

REMOTE_STOP_COMMAND='
set -eu
port=8443
manager_server="$HOME/ai_worker/custom/robot/manager/server.py"
pids="$(lsof -t -nP -iTCP:"$port" -sTCP:LISTEN 2>/dev/null || true)"

if [ -z "$pids" ]; then
    echo "Robot Custom Manager is not running on port $port."
    exit 0
fi

stopped_pids=""
for pid in $pids; do
    command_line="$(ps -p "$pid" -o args= 2>/dev/null || true)"
    case "$command_line" in
        *"$manager_server"*"--port $port"*)
            kill -TERM "$pid"
            stopped_pids="$stopped_pids $pid"
            echo "Sent graceful stop to Robot Custom Manager (PID $pid)."
            ;;
        *)
            echo "Port $port is occupied by another process; leaving it alone." >&2
            exit 1
            ;;
    esac
done

for pid in $stopped_pids; do
    elapsed=0
    while [ "$elapsed" -lt 120 ]; do
        command_line="$(ps -p "$pid" -o args= 2>/dev/null || true)"
        case "$command_line" in
            *"$manager_server"*"--port $port"*) sleep 1; elapsed=$((elapsed + 1));;
            *) echo "Robot Custom Manager stopped; its shutdown cleanup finished."; break;;
        esac
    done
    if [ "$elapsed" -ge 120 ]; then
        echo "Manager is still shutting down after 120 seconds; no force kill was sent." >&2
        exit 1
    fi
done
'

gnome-terminal --wait --title="Stop Robot Custom Manager" -- \
    ssh -tt "$ROBOT_SSH_ALIAS" "$REMOTE_STOP_COMMAND"
