#!/usr/bin/env bash
set -Eeuo pipefail

wifi_if="${LITE3_WIFI_IF:-wlan0}"
connection_name="${LITE3_WIFI_CONNECTION:-lite3-pc-hotspot}"
expected_ssid="${LITE3_WIFI_SSID:-LITE3-ROBOT}"
pc_address="${LITE3_PC_ADDRESS:-192.168.50.1}"
check_interval="${LITE3_WIFI_CHECK_INTERVAL:-2}"
failure_threshold="${LITE3_WIFI_FAILURE_THRESHOLD:-3}"
reconnect_cooldown="${LITE3_WIFI_RECONNECT_COOLDOWN:-10}"

failures=0

log() {
  printf 'lite3-wifi-watchdog: %s\n' "$*"
}

driver_link_valid() {
  local link
  link="$(iw dev "$wifi_if" link 2>/dev/null || true)"
  grep -q '^Connected to ' <<<"$link" &&
    grep -Fqx $'\tSSID: '"$expected_ssid" <<<"$link"
}

pc_reachable() {
  ping -I "$wifi_if" -c 1 -W 1 "$pc_address" >/dev/null 2>&1
}

link_valid() {
  driver_link_valid && pc_reachable
}

reconnect() {
  log "rebuilding $connection_name on $wifi_if after $failures consecutive failures"
  nmcli connection down "$connection_name" >/dev/null 2>&1 || true
  nmcli device disconnect "$wifi_if" >/dev/null 2>&1 || true
  sleep 1

  if nmcli --wait 20 connection up "$connection_name" ifname "$wifi_if" >/dev/null; then
    log "NetworkManager activation completed"
  else
    log "NetworkManager activation failed; retrying after cooldown"
    return 1
  fi

  for _ in $(seq 1 10); do
    if link_valid; then
      log "$expected_ssid is healthy and $pc_address is reachable"
      return 0
    fi
    sleep 1
  done
  log "activation completed but end-to-end validation did not pass"
  return 1
}

command -v nmcli >/dev/null
command -v iw >/dev/null
command -v ping >/dev/null
[[ -e "/sys/class/net/$wifi_if" ]] || {
  log "missing interface $wifi_if"
  exit 1
}

log "monitoring $connection_name on $wifi_if for $expected_ssid -> $pc_address"
while :; do
  if link_valid; then
    if (( failures > 0 )); then
      log "link recovered before reconnect threshold"
    fi
    failures=0
    sleep "$check_interval"
    continue
  fi

  ((failures += 1))
  if (( failures < failure_threshold )); then
    sleep "$check_interval"
    continue
  fi

  reconnect || true
  failures=0
  sleep "$reconnect_cooldown"
done
