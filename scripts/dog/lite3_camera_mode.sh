#!/usr/bin/env bash
set -eo pipefail

stereo_unit=lite3-realsense-stereo.service
rgbd_unit=realsense_ros2.service
camera_ws=/home/ysc/lite_cog_ros2/driver/realsense_ws
stereo_config=/etc/lite3/realsense-stereo-ir.yaml
check=/usr/local/libexec/lite3/camera_probe.py
entry=/usr/local/sbin/lite3-camera-mode

load_ros() {
  source /opt/ros/foxy/setup.bash
  source "$camera_ws/install/local_setup.bash"
  export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
}

restore_rgbd() {
  systemctl stop "$stereo_unit" || return 1
  sleep 10
  python3 "$check" owners || return 1
  systemctl start "$rgbd_unit" && runuser -u ysc -- "$entry" probe rgbd
}

switch_camera() {
  local mode="$1" target
  if (( EUID != 0 )); then
    echo "Run the camera switch with sudo." >&2
    return 1
  fi
  if [[ "$mode" == stereo-ir ]]; then target="$stereo_unit"; else target="$rgbd_unit"; fi
  [[ "$(systemctl show -p LoadState --value "$target")" == loaded ]] || return 1
  [[ "$(systemctl show -p LoadState --value "$rgbd_unit")" == loaded ]] || return 1
  exec 9>/run/lock/lite3-camera-mode.lock
  flock -n 9 || { echo "A camera mode switch is running." >&2; return 1; }

  python3 "$check" unmanaged || return 1
  if systemctl is-active --quiet "$target" && runuser -u ysc -- "$entry" probe "$mode"; then
    return 0
  fi

  if [[ "$mode" == stereo-ir ]]; then
    (
      rollback() {
        local status=$?
        trap - EXIT
        trap '' INT TERM HUP
        echo "Stereo startup did not complete. Restoring RGB-D." >&2
        if ! restore_rgbd; then
          echo "RGB-D recovery needs attention. Check journalctl -u $rgbd_unit." >&2
        fi
        exit "$status"
      }
      trap rollback EXIT
      trap 'exit 130' INT
      trap 'exit 143' TERM HUP
      systemctl stop "$rgbd_unit" "$stereo_unit"
      # The unit waits for release and checks real stereo images before start returns.
      systemctl start "$stereo_unit"
      trap - EXIT
    )
  else
    systemctl stop "$rgbd_unit"
    restore_rgbd
  fi
}

case "${1:-}" in
  stereo-ir|rgbd)
    [[ $# == 1 ]]
    switch_camera "$1"
    ;;
  probe)
    [[ $# == 2 && ( "$2" == stereo-ir || "$2" == rgbd ) ]]
    load_ros
    exec python3 "$check" "$2"
    ;;
  wait-release)
    sleep 10
    exec python3 "$check" owners
    ;;
  run-stereo)
    load_ros
    exec ros2 launch realsense2_camera dr_camera_launch.py "config_file:=$stereo_config"
    ;;
  *)
    echo "Usage: sudo lite3-camera-mode {stereo-ir|rgbd}" >&2
    exit 2
    ;;
esac
