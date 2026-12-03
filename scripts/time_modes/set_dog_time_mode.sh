#!/usr/bin/env bash
set -euo pipefail

mode_file=/etc/lite3/time-mode
wire_mode_marker=/etc/lite3/wired-ptp.enabled
transfer_dropin=/etc/systemd/system/transfer_ros2.service.d/10-lite3-time-bootstrap.conf
realsense_dropin=/etc/systemd/system/realsense_ros2.service.d/10-lite3-time-bootstrap.conf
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

install_wired_dropins() {
  install -d -m 0755 "$(dirname "${transfer_dropin}")" "$(dirname "${realsense_dropin}")"
  printf '%s\n' '[Unit]' 'Requires=lite3-time-bootstrap.service' \
    'After=lite3-time-bootstrap.service' > "${transfer_dropin}"
  printf '%s\n' '[Unit]' 'Requires=lite3-time-bootstrap.service' \
    'After=lite3-time-bootstrap.service' > "${realsense_dropin}"
}

remove_wired_dropins() {
  rm -f -- "${transfer_dropin}" "${realsense_dropin}"
}

install_mode_guards() {
  local unit dropin
  for unit in lite3-ptp4l.service lite3-time-bootstrap.service \
              lite3-phc2sys.service lite3-ptp-monitor.service; do
    dropin="/etc/systemd/system/${unit}.d/${mode_guard_name}"
    install -d -m 0755 "$(dirname "${dropin}")"
    printf '%s\n' '[Unit]' \
      'ConditionPathExists=/etc/lite3/wired-ptp.enabled' > "${dropin}"
  done
  systemctl daemon-reload
}

sensor_processes_active() {
  systemctl is-active --quiet transfer_ros2.service ||
    systemctl is-active --quiet realsense_ros2.service ||
    pgrep -f '/lite3_sensor_gateway/lib/lite3_sensor_gateway/(sender|command_receiver)' >/dev/null
}

current_mode() {
  cat "${mode_file}" 2>/dev/null || echo legacy-wired-ptp
}

verify_wireless_isolation() {
  local unit

  # This used to be the entry point that ordered PTP qualification before the
  # topic services.  Starting it now must be skipped by the mode guards and
  # must not resurrect any member of the old wired-time chain.
  systemctl start lite3-time-bootstrap.service || true
  for unit in lite3-ptp4l.service lite3-time-bootstrap.service \
              lite3-phc2sys.service lite3-ptp-monitor.service; do
    if systemctl is-active --quiet "${unit}"; then
      echo "Wireless isolation failed: ${unit} became active." >&2
      return 1
    fi
  done
  if [[ -e "${transfer_dropin}" || -e "${realsense_dropin}" ]]; then
    echo "Wireless isolation failed: a sensor PTP dependency drop-in remains." >&2
    return 1
  fi
}

show_status() {
  printf 'configured_mode=%s\n' "$(cat "${mode_file}" 2>/dev/null || echo legacy-wired-ptp)"
  for unit in chrony.service lite3-ptp4l.service lite3-time-bootstrap.service \
              lite3-phc2sys.service lite3-ptp-monitor.service \
              transfer_ros2.service realsense_ros2.service; do
    printf '%-32s enabled=%-9s active=%s\n' "${unit}" \
      "$(systemctl is-enabled "${unit}" 2>/dev/null || true)" \
      "$(systemctl is-active "${unit}" 2>/dev/null || true)"
  done
  printf 'transfer_ptp_dropin=%s\n' "$([[ -f "${transfer_dropin}" ]] && echo present || echo absent)"
  printf 'realsense_ptp_dropin=%s\n' "$([[ -f "${realsense_dropin}" ]] && echo present || echo absent)"
}

case "${1:-status}" in
  status)
    show_status
    ;;
  wired-ptp)
    require_root
    if sensor_processes_active; then
      echo "Stop the sensor gateway, transfer_ros2 and realsense_ros2 before changing mode." >&2
      exit 1
    fi
    systemctl unmask lite3-ptp4l.service lite3-time-bootstrap.service \
      lite3-phc2sys.service lite3-ptp-monitor.service
    write_mode wired-ptp
    install_mode_guards
    systemctl mask chrony.service
    install_wired_dropins
    systemctl daemon-reload
    systemctl enable --now lite3-ptp4l.service
    systemctl enable --now lite3-time-bootstrap.service
    systemctl enable --now lite3-phc2sys.service lite3-ptp-monitor.service
    systemctl enable --now transfer_ros2.service realsense_ros2.service
    show_status
    ;;
  wireless-source)
    require_root
    # Reapplying an already selected wireless mode is safe while the sensor
    # services run: only inactive wired-time units and stale dependency
    # drop-ins are removed.  A real transition still requires a quiet system.
    if [[ "$(current_mode)" != "wireless-source" ]] && sensor_processes_active; then
      echo "Stop the sensor gateway, transfer_ros2 and realsense_ros2 before changing mode." >&2
      exit 1
    fi
    write_mode wireless-source
    install_mode_guards
    systemctl disable --now lite3-ptp-monitor.service lite3-phc2sys.service \
      lite3-time-bootstrap.service lite3-ptp4l.service
    remove_wired_dropins
    systemctl daemon-reload
    systemctl enable --now transfer_ros2.service realsense_ros2.service
    systemctl reset-failed lite3-ptp-monitor.service lite3-phc2sys.service \
      lite3-time-bootstrap.service lite3-ptp4l.service 2>/dev/null || true
    verify_wireless_isolation
    show_status
    ;;
  *)
    echo "Usage: $0 {status|wired-ptp|wireless-source}" >&2
    exit 2
    ;;
esac
