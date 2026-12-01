#!/usr/bin/env bash
set -euo pipefail

if (( EUID == 0 )); then
  echo "Run this installer as the Robot PC account that uses Docker and accepts your SSH connection." >&2
  exit 1
fi

manager_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
runner="${manager_dir}/../scripts/run_custom_manager.sh"
config_home="${XDG_CONFIG_HOME:-${HOME}/.config}"
service_config="${config_home}/ai-worker-robot-manager"
unit="ai-worker-robot-manager.service"

if [[ "$(loginctl show-user "$(id -u)" --property=Linger --value)" != "yes" ]]; then
  if ! loginctl enable-linger; then
    printf 'Enable lingering for this account with sudo loginctl enable-linger %q, then rerun this installer.\n' "$(id -un)" >&2
    exit 1
  fi
fi

systemctl --user show-environment >/dev/null
install -d -- "${service_config}" "${config_home}/systemd/user"
wrapper="$(mktemp "${service_config}/run-manager.XXXXXX")"
trap 'rm -f -- "$wrapper"' EXIT
printf 'exec /usr/bin/bash %q "$@"\n' "$runner" > "$wrapper"
chmod 0644 -- "$wrapper"
mv -f -- "$wrapper" "${service_config}/run-manager"
install -m 0644 -- "${manager_dir}/${unit}" "${config_home}/systemd/user/${unit}"
systemctl --user daemon-reload

echo "Installed ${unit} for $(id -un)."
echo "Start it from the desktop app or run systemctl --user start ${unit}"
