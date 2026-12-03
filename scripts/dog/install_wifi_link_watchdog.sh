#!/usr/bin/env bash
set -Eeuo pipefail

source_dir=/home/ysc/workspace/lite3_ws/scripts
source_watchdog="${source_dir}/lite3_wifi_link_watchdog.sh"
source_unit="${source_dir}/lite3-wifi-link-watchdog.service"
installed_watchdog=/usr/local/sbin/lite3-wifi-link-watchdog
installed_unit=/etc/systemd/system/lite3-wifi-link-watchdog.service
backup_dir="/var/backups/lite3-wifi-watchdog/$(date +%Y%m%d-%H%M%S)"
connection_name=lite3-pc-hotspot
wifi_if=wlan0
expected_ssid=LITE3-ROBOT
pc_address=192.168.50.1

if (( EUID != 0 )); then
  echo "Run with sudo: sudo bash $0" >&2
  exit 1
fi
for file in "$source_watchdog" "$source_unit"; do
  [[ -r "$file" ]] || {
    echo "Missing deployment source: $file" >&2
    exit 1
  }
done

install -d -m 0700 "$backup_dir"
if [[ -e "$installed_watchdog" ]]; then
  cp -a -- "$installed_watchdog" "$backup_dir/"
  touch "$backup_dir/had-watchdog"
fi
if [[ -e "$installed_unit" ]]; then
  cp -a -- "$installed_unit" "$backup_dir/"
  touch "$backup_dir/had-unit"
fi

install -m 0755 "$source_watchdog" "$installed_watchdog"
install -m 0644 "$source_unit" "$installed_unit"
systemctl daemon-reload

# Recover the currently stale NetworkManager connection before starting the
# continuous monitor. The wired rescue interface is deliberately untouched.
nmcli connection down "$connection_name" >/dev/null 2>&1 || true
nmcli device disconnect "$wifi_if" >/dev/null 2>&1 || true
sleep 1
nmcli --wait 20 connection up "$connection_name" ifname "$wifi_if"

systemctl enable --now lite3-wifi-link-watchdog.service

for _ in $(seq 1 30); do
  link="$(iw dev "$wifi_if" link 2>/dev/null || true)"
  if grep -q '^Connected to ' <<<"$link" && \
     grep -Fqx $'\tSSID: '"$expected_ssid" <<<"$link" && \
     ping -I "$wifi_if" -c 1 -W 1 "$pc_address" >/dev/null 2>&1; then
    break
  fi
  sleep 1
done

failed=0
systemctl is-active --quiet lite3-wifi-link-watchdog.service || {
  echo "ERROR: lite3-wifi-link-watchdog.service is not active" >&2
  failed=1
}
link="$(iw dev "$wifi_if" link 2>/dev/null || true)"
grep -q '^Connected to ' <<<"$link" || {
  echo "ERROR: $wifi_if is not associated at the driver level" >&2
  failed=1
}
grep -Fqx $'\tSSID: '"$expected_ssid" <<<"$link" || {
  echo "ERROR: $wifi_if is not associated with $expected_ssid" >&2
  failed=1
}
ping -I "$wifi_if" -c 5 -W 2 "$pc_address" >/dev/null || {
  echo "ERROR: $pc_address is not reachable through $wifi_if" >&2
  failed=1
}
if ip -4 route show default dev "$wifi_if" | grep -q '^default '; then
  echo "ERROR: $wifi_if unexpectedly owns a default route" >&2
  failed=1
fi
ip -4 route show default | grep -q 'dev eth0' || {
  echo "ERROR: the rescue/default route is not on eth0" >&2
  failed=1
}

echo
echo "Lite3 Wi-Fi watchdog status:"
systemctl --no-pager --full status lite3-wifi-link-watchdog.service | sed -n '1,35p'
echo
nmcli -f DEVICE,TYPE,STATE,CONNECTION device status
ip -br -4 address show "$wifi_if"
ip -br -4 address show eth0
iw dev "$wifi_if" link
ip -4 route show default
ping -I "$wifi_if" -c 5 -W 2 "$pc_address" || true
echo "Backup directory: $backup_dir"

exit "$failed"
