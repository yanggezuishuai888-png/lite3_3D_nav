#!/usr/bin/env bash
set -euo pipefail

if (( EUID != 0 )); then
  echo "Run this installer with sudo on the Lite3." >&2
  exit 1
fi

here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
install -d -m 0755 /etc/lite3 /usr/local/libexec/lite3
install -m 0644 "$here/realsense-stereo-ir.yaml" /etc/lite3/realsense-stereo-ir.yaml
install -m 0644 "$here/lite3_camera_probe.py" /usr/local/libexec/lite3/camera_probe.py
install -m 0755 "$here/lite3_camera_mode.sh" /usr/local/sbin/lite3-camera-mode
install -m 0644 "$here/lite3-realsense-stereo.service" /etc/systemd/system/lite3-realsense-stereo.service
systemctl daemon-reload
echo "Stereo camera service installed. Switch with sudo lite3-camera-mode stereo-ir."
