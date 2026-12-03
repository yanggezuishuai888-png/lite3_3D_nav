#!/usr/bin/env bash
set -euo pipefail

mode_file=/etc/lite3/time-mode
wire_mode_marker=/etc/lite3/wired-ptp.enabled
mode_guard_name=30-lite3-time-mode.conf

require_root() {
  if (( EUID != 0 )); then
    echo "Run with sudo." >&2
    exit 1
  fi
}

write_mode() {
  install -d -m 0755 /etc/lite3
  printf '%s\n' "$1" > "${mode_file}"
  if [[ "$1" == "wired-ptp" ]]; then
    touch "${wire_mode_marker}"
  else
    rm -f -- "${wire_mode_marker}"
  fi
}

install_mode_guards() {
  local unit dropin
  for unit in lite3-ptp4l-pc.service lite3-phc2sys-pc.service; do
    dropin="/etc/systemd/system/${unit}.d/${mode_guard_name}"
    install -d -m 0755 "$(dirname "${dropin}")"
    printf '%s\n' '[Unit]' \
      'ConditionPathExists=/etc/lite3/wired-ptp.enabled' > "${dropin}"
  done
  systemctl daemon-reload
}

show_status() {
  printf 'configured_mode=%s\n' "$(cat "${mode_file}" 2>/dev/null || echo legacy-wired-ptp)"
  for unit in chrony.service lite3-ptp4l-pc.service lite3-phc2sys-pc.service; do
    printf '%-32s enabled=%-9s active=%s\n' "${unit}" \
      "$(systemctl is-enabled "${unit}" 2>/dev/null || true)" \
      "$(systemctl is-active "${unit}" 2>/dev/null || true)"
  done
}

case "${1:-status}" in
  status)
    show_status
    ;;
  wired-ptp)
    require_root
    systemctl unmask chrony.service lite3-ptp4l-pc.service lite3-phc2sys-pc.service
    write_mode wired-ptp
    install_mode_guards
    systemctl enable --now chrony.service
    systemctl enable --now lite3-ptp4l-pc.service
    systemctl enable --now lite3-phc2sys-pc.service
    show_status
    ;;
  wireless-source)
    require_root
    # Publish the new mode before stopping units so asynchronous network
    # dispatcher jobs cannot race the transition and start PTP again.
    write_mode wireless-source
    install_mode_guards
    systemctl disable --now lite3-phc2sys-pc.service lite3-ptp4l-pc.service
    systemctl enable --now chrony.service
    systemctl reset-failed lite3-phc2sys-pc.service lite3-ptp4l-pc.service \
      2>/dev/null || true
    show_status
    ;;
  *)
    echo "Usage: $0 {status|wired-ptp|wireless-source}" >&2
    exit 2
    ;;
esac
