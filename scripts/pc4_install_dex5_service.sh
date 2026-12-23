#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
TARGET_USER="${USER}"
TARGET_HOME="$(getent passwd "${TARGET_USER}" | cut -d: -f6)"
PACKAGE="${H1_2_DEX5_PACKAGE:-${TARGET_HOME}/dex5_anemone_package_x86_64}"
INTERFACE="${H1_2_NETWORK_INTERFACE:-eth0}"
RULE_TEMPLATE="${WORKSPACE_DIR}/config/udev/70-h1-2-dex5.rules.in"
SERVICE_TEMPLATE="${WORKSPACE_DIR}/config/systemd/h1-2-dex5.service.in"
USER_UNIT_DIR="${TARGET_HOME}/.config/systemd/user"
UNIT_FILE="h1-2-dex5.service"
RULE_PATH="/etc/udev/rules.d/70-h1-2-dex5.rules"
INSTALL_UDEV=1
START_SERVICE=0

usage() {
  cat <<'USAGE'
Usage: pc4_install_dex5_service.sh [--user-only] [--start]
Install the Dex5 udev rule and user service. --user-only skips udev.
--start starts the service after USB access is ready. Does not send hand commands.
USAGE
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --user-only) INSTALL_UDEV=0; shift ;;
    --start) START_SERVICE=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done

if [[ ! -x "${PACKAGE}/bin/dex5_anemone" ]]; then
  echo "missing executable: ${PACKAGE}/bin/dex5_anemone" >&2
  exit 1
fi
if [[ ! -f "${RULE_TEMPLATE}" || ! -f "${SERVICE_TEMPLATE}" ]]; then
  echo "missing Dex5 autostart templates in ${WORKSPACE_DIR}" >&2
  exit 1
fi

install -d -m 0755 "${USER_UNIT_DIR}"
sed -e "s#@WORKSPACE@#${WORKSPACE_DIR}#g" \
    -e "s#@DEX5_PACKAGE@#${PACKAGE}#g" \
    -e "s#@NETWORK_INTERFACE@#${INTERFACE}#g" \
    "${SERVICE_TEMPLATE}" > "${USER_UNIT_DIR}/${UNIT_FILE}"
systemctl --user daemon-reload
systemctl --user enable "${UNIT_FILE}"

if [[ "${INSTALL_UDEV}" -eq 1 ]]; then
  tmp_rule="$(mktemp)"
  sed -e "s#@USER@#${TARGET_USER}#g" "${RULE_TEMPLATE}" > "${tmp_rule}"
  admin=()
  if (( EUID != 0 )); then
    admin=(sudo)
  fi
  if [[ -e "${RULE_PATH}" ]] && ! cmp -s "${tmp_rule}" "${RULE_PATH}"; then
    echo "Refusing to overwrite a different rule at ${RULE_PATH}." >&2
    rm -f "${tmp_rule}"
    exit 1
  fi
  if [[ ! -e "${RULE_PATH}" ]]; then
    "${admin[@]}" install -m 0644 "${tmp_rule}" "${RULE_PATH}"
  fi
  rm -f "${tmp_rule}"
  "${admin[@]}" udevadm control --reload-rules
  "${admin[@]}" udevadm trigger --subsystem-match=usb --attr-match=idVendor=27db
  "${admin[@]}" udevadm trigger --subsystem-match=tty
fi

if [[ "$(loginctl show-user "${TARGET_USER}" -p Linger --value 2>/dev/null || true)" != "yes" ]]; then
  echo "User service is enabled for this session; reboot autostart requires loginctl enable-linger ${TARGET_USER}." >&2
fi

if [[ "${START_SERVICE}" -eq 1 ]]; then
  if ! bash "${WORKSPACE_DIR}/scripts/pc4_start_dex5_anemone.sh" --check; then
    echo "USB is not ready; service is enabled but not started." >&2
    exit 1
  fi
  systemctl --user restart "${UNIT_FILE}"
fi

echo "Installed ${UNIT_FILE} for ${TARGET_USER}."
