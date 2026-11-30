#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
exec python3 "${repo_root}/custom/robot/manager/ally_gyro_bridge.py" "$@"
