#!/usr/bin/env bash
set -euo pipefail

PACKAGE="${H1_2_DEX5_PACKAGE:-${HOME}/dex5_anemone_package_x86_64}"
INTERFACE="${H1_2_NETWORK_INTERFACE:-eth0}"
SYSFS_ROOT="${H1_2_DEX5_SYSFS_ROOT:-/sys/bus/usb/devices}"
DEV_ROOT="${H1_2_DEX5_DEV_ROOT:-/dev/bus/usb}"
WAIT="${H1_2_DEX5_WAIT:-1}"
CHECK_ONLY=0

usage() {
  cat <<'USAGE'
Usage: pc4_start_dex5_anemone.sh [--check]
Wait until both Dex5 USB devices are present and writable, then start
dex5_anemone -i <iface> --urdf. --check only reports readiness.
USAGE
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --check) CHECK_ONLY=1; WAIT=0; shift ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done

log() { printf '%s\n' "$*" >&2; }

usb_node_for_pid() {
  local want_pid="$1"
  local dev vid pid busnum devnum node
  shopt -s nullglob
  for dev in "${SYSFS_ROOT}"/*; do
    [[ -f "${dev}/idVendor" && -f "${dev}/idProduct" ]] || continue
    vid="$(tr '[:upper:]' '[:lower:]' < "${dev}/idVendor")"
    pid="$(tr '[:upper:]' '[:lower:]' < "${dev}/idProduct")"
    [[ "${vid}" == "27db" && "${pid}" == "${want_pid}" ]] || continue
    busnum="$(<"${dev}/busnum")"
    devnum="$(<"${dev}/devnum")"
    node="$(printf '%s/%03d/%03d' "${DEV_ROOT}" "${busnum}" "${devnum}")"
    printf '%s\n' "${node}"
    return 0
  done
  return 1
}

hands_ready() {
  local left right
  left="$(usb_node_for_pid 1010 || true)"
  right="$(usb_node_for_pid 1011 || true)"
  if [[ -z "${left}" || -z "${right}" ]]; then
    log "Dex5 USB not ready: left=${left:-missing} right=${right:-missing}"
    return 1
  fi
  if [[ ! -e "${left}" || ! -e "${right}" ]]; then
    log "Dex5 USB node missing: left=${left} right=${right}"
    return 1
  fi
  if [[ ! -r "${left}" || ! -w "${left}" || ! -r "${right}" || ! -w "${right}" ]]; then
    log "Dex5 USB not writable by $(id -un): ${left} ${right}"
    return 1
  fi
  return 0
}

if pgrep -x dex5_anemone >/dev/null 2>&1; then
  if [[ "${CHECK_ONLY}" -eq 1 ]]; then
    log "dex5_anemone is already running"
    exit 0
  fi
  log "dex5_anemone is already running; refusing to start a second instance"
  exit 1
fi

if [[ ! -x "${PACKAGE}/bin/dex5_anemone" ]]; then
  log "missing executable: ${PACKAGE}/bin/dex5_anemone"
  exit 1
fi

while ! hands_ready; do
  if [[ "${WAIT}" != "1" ]]; then
    exit 1
  fi
  sleep 1
done

if [[ "${CHECK_ONLY}" -eq 1 ]]; then
  log "Dex5 USB ready; would start ${PACKAGE}/bin/dex5_anemone -i ${INTERFACE} --urdf"
  exit 0
fi

export LD_LIBRARY_PATH="${PACKAGE}/lib:${PACKAGE}/3rd/casadi-3.7.2/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
cd "${PACKAGE}/bin"
exec ./dex5_anemone -i "${INTERFACE}" --urdf
