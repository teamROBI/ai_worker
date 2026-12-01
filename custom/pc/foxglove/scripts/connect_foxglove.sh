#!/usr/bin/env bash
set -euo pipefail

readonly NODE_VERSION="24.23.0"
readonly NODE_RELEASE_URL="https://nodejs.org/dist/v${NODE_VERSION}"

die() {
  printf 'Foxglove setup: %s\n' "$*" >&2
  exit 1
}

foxglove_desktop_installed() {
  command -v foxglove-studio >/dev/null 2>&1 && return 0

  if command -v dpkg-query >/dev/null 2>&1; then
    local package_status
    package_status="$(dpkg-query -W -f='${Status}' foxglove-studio 2>/dev/null || true)"
    [[ "$package_status" == "install ok installed" ]] && return 0
  fi

  if command -v snap >/dev/null 2>&1 && snap list foxglove-studio >/dev/null 2>&1; then
    return 0
  fi

  local app_dir app_entry
  for app_dir in "$HOME/.local/share/applications" /usr/local/share/applications \
    /usr/share/applications /var/lib/snapd/desktop/applications; do
    [[ -d "$app_dir" ]] || continue
    app_entry="$(find "$app_dir" -maxdepth 1 -type f -iname '*foxglove*.desktop' -print -quit 2>/dev/null || true)"
    [[ -n "$app_entry" ]] && return 0
  done
  return 1
}

install_foxglove_desktop() {
  [[ -r /etc/os-release ]] || die "Foxglove Desktop is missing, and this PC's Linux distribution could not be identified. Install Foxglove Desktop from https://foxglove.dev/download, then retry."
  # shellcheck disable=SC1091
  . /etc/os-release
  case "${ID:-} ${ID_LIKE:-}" in
    *ubuntu*|*debian*) ;;
    *) die "Foxglove Desktop is missing. Automatic installation supports Ubuntu and Debian; install it from https://foxglove.dev/download, then retry." ;;
  esac

  command -v apt >/dev/null 2>&1 || die "Foxglove Desktop is missing, and apt is unavailable. Install it from https://foxglove.dev/download, then retry."
  command -v dpkg >/dev/null 2>&1 || die "Foxglove Desktop is missing, and dpkg is unavailable."
  command -v sudo >/dev/null 2>&1 || die "Foxglove Desktop is missing. Install sudo, then rerun this launcher to install the official package."
  command -v curl >/dev/null 2>&1 || die "Foxglove Desktop is missing. Install curl, then rerun this launcher to download its official package."

  case "$(dpkg --print-architecture)" in
    amd64) foxglove_deb_arch="amd64" ;;
    arm64) foxglove_deb_arch="arm64" ;;
    *) die "Foxglove Desktop's automatic installer supports amd64 and arm64 Debian systems." ;;
  esac

  printf 'Foxglove Desktop is missing; installing the official Linux package. sudo may ask for your password.\n'
  foxglove_temp_dir="$(mktemp -d)"
  foxglove_deb="$foxglove_temp_dir/foxglove-studio-latest-linux-${foxglove_deb_arch}.deb"
  if ! curl --fail --location --retry 3 --silent --show-error \
    "https://get.foxglove.dev/desktop/latest/foxglove-studio-latest-linux-${foxglove_deb_arch}.deb" \
    --output "$foxglove_deb"; then
    rm -rf "$foxglove_temp_dir"
    die "Could not download Foxglove Desktop from the official download server. Check this PC's internet connection, then retry."
  fi
  if ! sudo apt install -y "$foxglove_deb"; then
    rm -rf "$foxglove_temp_dir"
    die "Foxglove Desktop installation failed. Review the apt output above, then retry."
  fi
  rm -rf "$foxglove_temp_dir"
  foxglove_desktop_installed || die "The Foxglove package installed, but its desktop executable was not detected."
}

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
script_repo_root="$(cd -- "${script_dir}/../../../.." && pwd -P)"
repo_root=""

for candidate in "${AI_WORKER_ROOT:-}" "$script_repo_root" "$HOME/projects/ai_worker" "$HOME/ai_worker"; do
  [[ -n "$candidate" && -d "$candidate" ]] || continue
  candidate_root="$(cd -- "$candidate" && pwd -P)"
  if [[ -f "$candidate_root/custom/pc/foxglove/custom_robot_operator/package.json" ]]; then
    repo_root="$candidate_root"
    break
  fi
done

[[ -n "$repo_root" ]] || die "Could not find the ai_worker checkout. Expected ~/projects/ai_worker or ~/ai_worker, or set AI_WORKER_ROOT."

robot_host="${1:-${ROBOT_IP:-}}"
[[ -n "$robot_host" ]] || die "Pass the robot host/IP, for example: $0 192.168.6.2"
robot_host="${robot_host#ws://}"
robot_host="${robot_host#http://}"
robot_host="${robot_host#https://}"
robot_host="${robot_host%/}"
[[ "$robot_host" =~ ^[A-Za-z0-9.-]+$ ]] || die "Pass only the robot hostname or IPv4 address, without a scheme or port."

if ! foxglove_desktop_installed; then
  install_foxglove_desktop
fi

extension_dir="$repo_root/custom/pc/foxglove/custom_robot_operator"
node_bin_dir=""

system_node_version="$(node --version 2>/dev/null || true)"
system_node_major="${system_node_version#v}"
system_node_major="${system_node_major%%.*}"
if [[ "$system_node_major" =~ ^[0-9]+$ ]] && (( system_node_major >= 22 )) && command -v npm >/dev/null 2>&1; then
  node_bin_dir="$(dirname -- "$(command -v node)")"
else
  machine_arch="$(uname -m)"
  case "$machine_arch" in
    x86_64|amd64)
      node_arch="x64"
      node_sha256="2fc22187ff0f84142061112bb34fa8e1f5161172f0735b8aa98ba45917fa2369"
      ;;
    aarch64|arm64)
      node_arch="arm64"
      node_sha256="2887a787e600588c0bac69748f8544b5627aff1e6957634225e6f59940297d7b"
      ;;
    *)
      die "Automatic Node.js setup supports Linux x86_64 and aarch64; this PC reports $machine_arch."
      ;;
  esac

  for utility in curl tar xz sha256sum; do
    command -v "$utility" >/dev/null 2>&1 || die "Missing $utility. Install it on the PC, then run this launcher again."
  done

  node_root="$HOME/.local/share/ai_worker/foxglove"
  node_dir="$node_root/node-v${NODE_VERSION}-linux-${node_arch}"
  if [[ ! -x "$node_dir/bin/node" || ! -x "$node_dir/bin/npm" ]]; then
    printf 'Installing Node.js %s into %s\n' "$NODE_VERSION" "$node_root"
    mkdir -p "$node_root"
    temp_dir="$(mktemp -d "$node_root/.node-install.XXXXXX")"
    archive_name="node-v${NODE_VERSION}-linux-${node_arch}.tar.xz"
    archive_path="$temp_dir/$archive_name"
    if ! curl --fail --location --retry 3 --silent --show-error \
      "$NODE_RELEASE_URL/$archive_name" --output "$archive_path"; then
      rm -rf "$temp_dir"
      die "Could not download Node.js. Check the PC's internet connection, then retry."
    fi
    if ! printf '%s  %s\n' "$node_sha256" "$archive_path" | sha256sum --check --status; then
      rm -rf "$temp_dir"
      die "The Node.js archive checksum did not match the official release checksum."
    fi
    if ! tar -xJf "$archive_path" -C "$temp_dir"; then
      rm -rf "$temp_dir"
      die "Could not unpack the Node.js archive."
    fi
    rm -rf "$node_dir"
    if ! mv "$temp_dir/node-v${NODE_VERSION}-linux-${node_arch}" "$node_dir"; then
      rm -rf "$temp_dir"
      die "Could not install Node.js into $node_dir."
    fi
    rm -rf "$temp_dir"
  fi
  node_bin_dir="$node_dir/bin"
fi

export PATH="$node_bin_dir:$PATH"

extension_install_root="$HOME/.foxglove-studio/extensions"
install_state_dir="$HOME/.local/state/ai_worker/foxglove"
source_stamp="$install_state_dir/operator-source.sha256"
source_hash="$(cd -- "$extension_dir" && find package.json package-lock.json tsconfig.json README.md CHANGELOG.md src -type f -print0 | sort -z | xargs -0 sha256sum | sha256sum | awk '{print $1}')"
installed_extension="$(find "$extension_install_root" -mindepth 1 -maxdepth 1 -type d \
  \( -iname '*custom-robot-operator*' -o -iname '*custom robot operator*' \) \
  -print -quit 2>/dev/null || true)"
stored_hash="$(cat "$source_stamp" 2>/dev/null || true)"

if [[ -z "$installed_extension" || "$stored_hash" != "$source_hash" ]]; then
  lock_hash="$(sha256sum "$extension_dir/package-lock.json" | awk '{print $1}')"
  dependency_stamp="$extension_dir/node_modules/.custom-robot-operator-lock.sha256"
  dependency_hash="$(cat "$dependency_stamp" 2>/dev/null || true)"

  if [[ ! -x "$extension_dir/node_modules/.bin/foxglove-extension" || "$dependency_hash" != "$lock_hash" ]]; then
    printf 'Installing the Foxglove extension dependencies from package-lock.json.\n'
    (cd -- "$extension_dir" && npm ci)
    printf '%s\n' "$lock_hash" > "$dependency_stamp"
  fi

  foxglove_was_running=0
  if ps -eo comm= | awk 'tolower($1) == "foxglove" || tolower($1) == "foxglove-studio" { found = 1 } END { exit !found }'; then
    foxglove_was_running=1
  fi

  printf 'Building and installing Custom Robot Operator in Foxglove.\n'
  if ! (cd -- "$extension_dir" && npm run local-install); then
    die "Extension build/install failed; review the build output above. If it reports a Foxglove local-extension permission error, sign in to Foxglove Desktop with a developer seat and retry."
  fi

  mkdir -p "$install_state_dir"
  printf '%s\n' "$source_hash" > "$source_stamp"
  if (( foxglove_was_running )); then
    printf 'The extension was updated while Foxglove was open. Restart Foxglove, then rerun this command to connect.\n'
    exit 0
  fi
fi

if command -v python3 >/dev/null 2>&1; then
  if ! python3 - "$robot_host" <<'PY'
import socket
import sys

with socket.create_connection((sys.argv[1], 8765), timeout=2):
    pass
PY
  then
    die "Cannot reach ${robot_host}:8765 from this PC. Check that the PC is connected to the robot network and the Foxglove bridge is running in the Custom Robot Manager."
  fi
fi

foxglove_url="foxglove://open?ds=foxglove-websocket&ds.url=ws%3A%2F%2F${robot_host}%3A8765"
printf 'Custom Robot Operator is installed and up to date. Opening Foxglove at ws://%s:8765\n' "$robot_host"
if command -v foxglove-studio >/dev/null 2>&1; then
  foxglove-studio "$foxglove_url" &
elif command -v xdg-open >/dev/null 2>&1; then
  xdg-open "$foxglove_url" >/dev/null 2>&1 &
elif command -v gio >/dev/null 2>&1; then
  gio open "$foxglove_url" >/dev/null 2>&1 &
else
  printf 'In Foxglove Desktop, choose Open connection → Foxglove WebSocket and enter ws://%s:8765\n' "$robot_host"
fi
