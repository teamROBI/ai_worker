#!/usr/bin/env bash
# Install the manager launcher in the Ubuntu app grid and on the desktop.

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SOURCE_LAUNCHER="$SCRIPT_DIR/open_robot_custom_manager.sh"
SOURCE_STOPPER="$SCRIPT_DIR/stop_robot_custom_manager.sh"
USER_BIN="$HOME/.local/bin"
APPLICATIONS_DIR="$HOME/.local/share/applications"
ICON_DIR="$HOME/.local/share/icons/ai-worker"
INSTALLED_LAUNCHER="$USER_BIN/open-robot-custom-manager"
INSTALLED_STOPPER="$USER_BIN/stop-robot-custom-manager"
INSTALLED_START_ICON="$ICON_DIR/robot-manager-start.svg"
INSTALLED_STOP_ICON="$ICON_DIR/robot-manager-stop.svg"
APP_ENTRY="$APPLICATIONS_DIR/robot-custom-manager.desktop"
STOP_APP_ENTRY="$APPLICATIONS_DIR/stop-robot-custom-manager.desktop"
DESKTOP_DIR="${XDG_DESKTOP_DIR:-$HOME/Desktop}"
DESKTOP_ENTRY="$DESKTOP_DIR/Robot Custom Manager.desktop"
STOP_DESKTOP_ENTRY="$DESKTOP_DIR/Stop Robot Custom Manager.desktop"

if [[ ! -f "$SOURCE_LAUNCHER" || ! -f "$SOURCE_STOPPER" ]]; then
    echo "ERROR: manager launcher or stop script is missing from $SCRIPT_DIR." >&2
    exit 1
fi
if [[ ! -f "$SCRIPT_DIR/icons/robot-manager-start.svg" || ! -f "$SCRIPT_DIR/icons/robot-manager-stop.svg" ]]; then
    echo "ERROR: manager start/stop SVG icons are missing from $SCRIPT_DIR/icons." >&2
    exit 1
fi

install -d "$USER_BIN" "$APPLICATIONS_DIR" "$ICON_DIR" "$DESKTOP_DIR"
install -m 0755 "$SOURCE_LAUNCHER" "$INSTALLED_LAUNCHER"
install -m 0755 "$SOURCE_STOPPER" "$INSTALLED_STOPPER"
install -m 0644 "$SCRIPT_DIR/icons/robot-manager-start.svg" "$INSTALLED_START_ICON"
install -m 0644 "$SCRIPT_DIR/icons/robot-manager-stop.svg" "$INSTALLED_STOP_ICON"

write_desktop_entry() {
    local destination="$1"
    local name="$2"
    local comment="$3"
    local executable="$4"
    local icon="$5"
    cat > "$destination" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=$name
Comment=$comment
Exec=$executable
Icon=$icon
Terminal=false
Categories=Utility;
StartupNotify=false
EOF
    chmod 0755 "$destination"
}

write_desktop_entry "$APP_ENTRY" "Start Robot Manager" "Start the manager and open its web interface" "$INSTALLED_LAUNCHER" "$INSTALLED_START_ICON"
write_desktop_entry "$DESKTOP_ENTRY" "Start Robot Manager" "Start the manager and open its web interface" "$INSTALLED_LAUNCHER" "$INSTALLED_START_ICON"
write_desktop_entry "$STOP_APP_ENTRY" "Stop Robot Manager" "Gracefully stop the manager and its ROS processes" "$INSTALLED_STOPPER" "$INSTALLED_STOP_ICON"
write_desktop_entry "$STOP_DESKTOP_ENTRY" "Stop Robot Manager" "Gracefully stop the manager and its ROS processes" "$INSTALLED_STOPPER" "$INSTALLED_STOP_ICON"

if command -v gio >/dev/null 2>&1; then
    gio set "$DESKTOP_ENTRY" metadata::trusted true 2>/dev/null || true
    gio set "$STOP_DESKTOP_ENTRY" metadata::trusted true 2>/dev/null || true
fi

echo "Installed Start Robot Manager and Stop Robot Manager in the app grid and on the desktop."
