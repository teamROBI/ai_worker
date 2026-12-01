#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../../.." && pwd)"
MANAGER_SERVER="${REPO_ROOT}/custom/robot/manager/server.py"
MANAGER_HOST="${CUSTOM_MANAGER_HOST:-0.0.0.0}"
MANAGER_PORT="${CUSTOM_MANAGER_PORT:-8443}"

if ! command -v python3 >/dev/null 2>&1; then
  echo "python3 is required on the Robot PC." >&2
  exit 1
fi
if ! command -v docker >/dev/null 2>&1; then
  echo "Docker CLI is required on the Robot PC." >&2
  exit 1
fi
if ! command -v openssl >/dev/null 2>&1; then
  echo "openssl is required to create the local HTTPS certificate." >&2
  exit 1
fi
if [[ ! -f "${MANAGER_SERVER}" ]]; then
  echo "Manager server not found: ${MANAGER_SERVER}" >&2
  exit 1
fi

STATE_ROOT="${XDG_STATE_HOME:-${HOME}/.local/state}"
CERT_DIR="${STATE_ROOT}/ai_worker_custom_manager"
CERT_FILE="${CERT_DIR}/manager.crt"
KEY_FILE="${CERT_DIR}/manager.key"
mkdir -p "${CERT_DIR}"
chmod 700 "${CERT_DIR}"

HOST_IPS=()
while read -r address; do
  if [[ "${address}" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]]; then
    HOST_IPS+=("${address}")
  fi
done < <(hostname -I 2>/dev/null | tr ' ' '\n')

if [[ "${MANAGER_HOST}" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]]; then
  HOST_IPS+=("${MANAGER_HOST}")
fi

CERT_CURRENT=1
if [[ ! -s "${CERT_FILE}" || ! -s "${KEY_FILE}" ]]; then
  CERT_CURRENT=0
else
  openssl x509 -in "${CERT_FILE}" -noout -checkend 86400 >/dev/null 2>&1 || CERT_CURRENT=0
  openssl x509 -in "${CERT_FILE}" -noout -checkhost localhost >/dev/null 2>&1 || CERT_CURRENT=0
  for address in "${HOST_IPS[@]}"; do
    openssl x509 -in "${CERT_FILE}" -noout -checkip "${address}" >/dev/null 2>&1 || CERT_CURRENT=0
  done
  if [[ "${MANAGER_HOST}" != "0.0.0.0" && ! "${MANAGER_HOST}" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]]; then
    openssl x509 -in "${CERT_FILE}" -noout -checkhost "${MANAGER_HOST}" >/dev/null 2>&1 || CERT_CURRENT=0
  fi
fi

if (( CERT_CURRENT == 0 )); then
  SUBJECT_ALT_NAMES="DNS:localhost,IP:127.0.0.1"
  for address in "${HOST_IPS[@]}"; do
    SUBJECT_ALT_NAMES+=",IP:${address}"
  done
  if [[ "${MANAGER_HOST}" != "0.0.0.0" && "${MANAGER_HOST}" != "::" ]]; then
    if [[ "${MANAGER_HOST}" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]]; then
      SUBJECT_ALT_NAMES+=",IP:${MANAGER_HOST}"
    elif [[ "${MANAGER_HOST}" != "localhost" ]]; then
      SUBJECT_ALT_NAMES+=",DNS:${MANAGER_HOST}"
    fi
  fi
  umask 077
  openssl req -x509 -newkey rsa:2048 -nodes -days 825 \
    -keyout "${KEY_FILE}" -out "${CERT_FILE}" \
    -subj "/CN=AI Worker Custom Manager" \
    -addext "subjectAltName=${SUBJECT_ALT_NAMES}" >/dev/null 2>&1
  chmod 600 "${KEY_FILE}" "${CERT_FILE}"
fi

# Publish only the public certificate into the user service's runtime directory.
if [[ -n "${CUSTOM_MANAGER_SERVICE_CERT:-}" ]]; then
  ln -sfn -- "$CERT_FILE" "$CUSTOM_MANAGER_SERVICE_CERT"
fi

printf 'Custom Robot Manager will listen on port %s.\n' "${MANAGER_PORT}"
if [[ "${MANAGER_HOST}" != "0.0.0.0" && "${MANAGER_HOST}" != "::" ]]; then
  printf 'Open https://%s:%s in a browser.\n' "${MANAGER_HOST}" "${MANAGER_PORT}"
elif ((${#HOST_IPS[@]})); then
  for address in "${HOST_IPS[@]}"; do
    printf 'Open https://%s:%s in a browser on the robot network.\n' "${address}" "${MANAGER_PORT}"
  done
else
  printf 'Open https://localhost:%s from this computer.\n' "${MANAGER_PORT}"
fi
echo "The browser will ask you to trust this locally generated HTTPS certificate on first use."

exec python3 "${MANAGER_SERVER}" \
  --host "${MANAGER_HOST}" \
  --port "${MANAGER_PORT}" \
  --cert "${CERT_FILE}" \
  --key "${KEY_FILE}" \
  "$@"
