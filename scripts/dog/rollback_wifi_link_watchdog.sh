#!/usr/bin/env bash
set -Eeuo pipefail

backup_dir="${1:-}"
installed_watchdog=/usr/local/sbin/lite3-wifi-link-watchdog
installed_unit=/etc/systemd/system/lite3-wifi-link-watchdog.service

if (( EUID != 0 )); then
  echo "Run with sudo: sudo bash $0 /var/backups/lite3-wifi-watchdog/..." >&2
  exit 1
fi
if [[ -z "$backup_dir" || ! -d "$backup_dir" ]]; then
  echo "Provide the exact watchdog backup directory." >&2
  exit 2
fi

systemctl disable --now lite3-wifi-link-watchdog.service 2>/dev/null || true
if [[ -e "$backup_dir/had-watchdog" ]]; then
  install -m 0755 "$backup_dir/lite3-wifi-link-watchdog" "$installed_watchdog"
else
  rm -f -- "$installed_watchdog"
fi
if [[ -e "$backup_dir/had-unit" ]]; then
  install -m 0644 "$backup_dir/lite3-wifi-link-watchdog.service" "$installed_unit"
else
  rm -f -- "$installed_unit"
fi
systemctl daemon-reload

if [[ -e "$installed_unit" ]]; then
  systemctl enable --now lite3-wifi-link-watchdog.service
fi
echo "Rolled back Lite3 Wi-Fi watchdog from: $backup_dir"
