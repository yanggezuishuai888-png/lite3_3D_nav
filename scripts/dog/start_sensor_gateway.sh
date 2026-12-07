#!/usr/bin/env bash

# Keep shell options, traps, and exit calls out of the caller when sourced.
# This child remains in the terminal foreground, so Ctrl+C still stops it.
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  bash "${BASH_SOURCE[0]}" "$@"
  return $?
fi

set -euo pipefail

workspace=/home/ysc/workspace/lite3_ws
runtime_dir="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
if [[ ! -d "${runtime_dir}" || ! -w "${runtime_dir}" ]]; then
  runtime_dir="${workspace}/scripts"
fi
pid_file="${runtime_dir}/lite3-sensor-gateway.pid"
lock_file="${runtime_dir}/lite3-sensor-gateway.lock"
launch_pid=""

read_pid() {
  [[ -f "${pid_file}" ]] || return 1
  read -r pid < "${pid_file}"
  [[ "${pid}" =~ ^[1-9][0-9]*$ ]]
}

is_our_launch() {
  local pid="$1" pgid cmdline
  [[ -r "/proc/${pid}/cmdline" ]] || return 1
  pgid="$(ps -o pgid= -p "${pid}" | tr -d ' ')"
  [[ "${pgid}" == "${pid}" ]] || return 1
  cmdline="$(tr '\0' ' ' < "/proc/${pid}/cmdline")"
  [[ "${cmdline}" == *"ros2 launch lite3_sensor_gateway sender.launch.py"* ]]
}

stop_group() {
  local pgid="$1" i
  kill -INT -- "-${pgid}" 2>/dev/null || return 0
  for ((i = 0; i < 50; ++i)); do
    kill -0 -- "-${pgid}" 2>/dev/null || return 0
    sleep 0.2
  done
  kill -TERM -- "-${pgid}" 2>/dev/null || true
  for ((i = 0; i < 10; ++i)); do
    kill -0 -- "-${pgid}" 2>/dev/null || return 0
    sleep 0.2
  done
  kill -KILL -- "-${pgid}" 2>/dev/null || true
}

cleanup() {
  trap - EXIT INT TERM
  if [[ -n "${launch_pid}" ]]; then
    stop_group "${launch_pid}"
    wait "${launch_pid}" 2>/dev/null || true
    if read_pid && [[ "${pid}" == "${launch_pid}" ]]; then
      rm -f "${pid_file}"
    fi
  fi
}

case "${1:-start}" in
  start)
    if [[ "${1:-}" == start ]]; then
      shift
    fi
    ;;
  stop)
    if read_pid && is_our_launch "${pid}"; then
      stop_group "${pid}"
      echo "Stopped Lite3 sensor gateway process group ${pid}"
    else
      echo "Lite3 sensor gateway is not running"
    fi
    rm -f "${pid_file}"
    exit 0
    ;;
  status)
    if read_pid && is_our_launch "${pid}"; then
      echo "Lite3 sensor gateway running: PID/PGID ${pid}"
      exit 0
    fi
    echo "Lite3 sensor gateway is not running"
    exit 1
    ;;
  *)
    echo "Usage: $0 {start|stop|status} [--camera rgbd|stereo-ir] [launch arguments...]" >&2
    exit 2
    ;;
esac

camera_mode=rgbd
if [[ "${1:-}" == --camera ]]; then
  camera_mode="${2:-}"
  shift 2 || exit 2
fi
case "${camera_mode}" in
  rgbd|stereo-ir) ;;
  *) echo "Unknown camera mode: ${camera_mode}" >&2; exit 2 ;;
esac

exec {lock_fd}>"${lock_file}"
if ! flock -n "${lock_fd}"; then
  echo "Another Lite3 sensor gateway start script is already running" >&2
  exit 1
fi
if read_pid && is_our_launch "${pid}"; then
  echo "Lite3 sensor gateway is already running: PID ${pid}" >&2
  exit 1
fi
rm -f "${pid_file}"

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# wired-ptp keeps the original production bootstrap and runtime peer-clock
# qualification. wireless-source keeps the dog source timeline and must not
# make sensor availability depend on Ethernet PTP.
time_mode="$(cat /etc/lite3/time-mode 2>/dev/null || echo wired-ptp)"
case "${time_mode}" in
  wired-ptp|wireless-source) ;;
  *)
    echo "Unknown Lite3 time mode: ${time_mode}" >&2
    exit 1
    ;;
esac
if [[ "${time_mode}" == wired-ptp ]]; then
  if ! systemctl is-active --quiet lite3-ptp-monitor.service 2>/dev/null; then
    echo "wired-ptp mode requires active lite3-ptp-monitor.service" >&2
    exit 1
  fi
  ptp_ready_timeout="${LITE3_PTP_READY_TIMEOUT:-60}"
  echo "Waiting for PTP qualification (/run/lite3-ptp-ready)..."
  for ((i = 0; i < ptp_ready_timeout; ++i)); do
    [[ -f /run/lite3-ptp-ready ]] && break
    sleep 1
  done
  if [[ ! -f /run/lite3-ptp-ready ]]; then
    echo "PTP is not qualified; gateway launch refused." >&2
    [[ -r /run/lite3-ptp-status ]] && cat /run/lite3-ptp-status >&2
    exit 1
  fi
  cat /run/lite3-ptp-ready
else
  echo "Using wireless-source time mode; Ethernet PTP gate is disabled."
fi

profile_root="${LITE3_GATEWAY_PROFILE_ROOT:-${workspace}/src/lite3_sensor_gateway/config/profiles}"
sender_config="${profile_root}/${time_mode}/sender.yaml"
command_config="${profile_root}/${time_mode}/command_receiver.yaml"
stereo_setup=""
if [[ "${camera_mode}" == stereo-ir ]]; then
  if [[ "${time_mode}" != wireless-source ]]; then
    echo "Stereo IR currently has a wireless-source gateway profile." >&2
    exit 2
  fi
  stereo_install="${LITE3_STEREO_INSTALL:-${workspace}/build/stereo-ir-current}"
  stereo_setup="${stereo_install}/local_setup.bash"
  package_dir="${stereo_install}/lite3_sensor_gateway"
  sender_config="${package_dir}/share/lite3_sensor_gateway/config/profiles/wireless-source-stereo-ir/sender.yaml"
  if [[ ! -r "${stereo_setup}" || ! -x "${package_dir}/lib/lite3_sensor_gateway/sender" ]]; then
    echo "Stereo gateway build is missing: ${stereo_install}" >&2
    exit 1
  fi
fi
if [[ ! -r "${sender_config}" || ! -r "${command_config}" ]]; then
  echo "Gateway configuration missing: ${sender_config} or ${command_config}" >&2
  exit 1
fi

launch_args=("$@")
has_sender_config=false
has_command_config=false
has_imu_topic=false
for arg in "${launch_args[@]}"; do
  case "${arg}" in
    config:=*)
      if [[ "${camera_mode}" == stereo-ir ]]; then
        echo "Use the matching stereo Sender profile with --camera stereo-ir." >&2
        exit 2
      fi
      has_sender_config=true
      ;;
    command_config:=*) has_command_config=true ;;
    imu_topic:=*) has_imu_topic=true ;;
  esac
done
if [[ "${has_sender_config}" == false ]]; then
  launch_args+=("config:=${sender_config}")
fi
if [[ "${has_command_config}" == false ]]; then
  launch_args+=("command_config:=${command_config}")
fi
if [[ "${camera_mode}" == stereo-ir && -z "${LITE3_STEREO_INSTALL:-}" &&
      "${has_imu_topic}" == false ]]; then
  clock_override=/run/systemd/system/transfer_ros2.service.d/92-lite3-board-imu-clock.conf
  if ! grep -Fxq 'Environment=LITE3_IMU_BOARD_CLOCK=1' "${clock_override}" 2>/dev/null ||
     ! systemctl is-active --quiet transfer_ros2.service; then
    echo 'Corrected IMU is required. Enable it with switch_transfer.sh before starting stereo-ir.' >&2
    exit 1
  fi
  launch_args+=("imu_topic:=/imu/data_corrected")
fi
if [[ "${camera_mode}" == stereo-ir && -z "${LITE3_IMAGE_AUDIT_FILE:-}" &&
      "${LITE3_IMAGE_AUDIT:-1}" != 0 ]]; then
  audit_dir="${workspace}/log/image-audit"
  mkdir -p -- "${audit_dir}"
  audit_dir="$(mktemp -d "${audit_dir}/sender.XXXXXX")"
  export LITE3_IMAGE_AUDIT_FILE="${audit_dir}/sender-image.csv"
fi
if [[ -n "${LITE3_IMAGE_AUDIT_FILE:-}" ]]; then
  printf 'Image audit CSV (written on shutdown): %s\n' "${LITE3_IMAGE_AUDIT_FILE}"
fi
echo "Gateway time mode: ${time_mode}, camera mode: ${camera_mode}"

setsid bash -c '
  set -e
  source /opt/ros/foxy/setup.bash
  source /home/ysc/workspace/lite3_ws/install/local_setup.bash
  stereo_setup="$1"
  shift
  if [[ -n "$stereo_setup" ]]; then source "$stereo_setup"; fi
  export ROS_DOMAIN_ID=0
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  exec ros2 launch lite3_sensor_gateway sender.launch.py "$@"
' _ "${stereo_setup}" "${launch_args[@]}" &
launch_pid=$!
for ((i = 0; i < 100; ++i)); do
  if is_our_launch "${launch_pid}"; then
    break
  fi
  kill -0 "${launch_pid}" 2>/dev/null || { echo "Gateway launch exited during startup" >&2; exit 1; }
  sleep 0.1
done
if ! is_our_launch "${launch_pid}"; then
  echo "Failed to establish a dedicated gateway process group" >&2
  exit 1
fi
printf '%s\n' "${launch_pid}" > "${pid_file}"
echo "Lite3 sensor gateway PID/PGID ${launch_pid}; stop with Ctrl+C or $0 stop"
wait "${launch_pid}" || exit "$?"
