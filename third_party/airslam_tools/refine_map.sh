#!/usr/bin/env bash
# Optimize a saved AirSLAM map using the calibration directory's settings.
set -eo pipefail
ws="$(cd "$(dirname "$0")/../.." && pwd)"
runtime="$ws/src/airslam-jazzy"
rig="$(realpath -e "${1:?pass the prepared Lite3 calibration directory}")"
out="$(realpath -e "${2:?pass the existing AirSLAM result directory}")"
test -s "$out/trajectory_v0.txt" && test -s "$out/AirSLAM_mapv0.bin" || {
  echo 'Missing initial trajectory or map' >&2
  exit 1
}
if [[ -e "$out/trajectory_v1.txt" || -e "$out/AirSLAM_mapv1.bin" ]]; then
  echo "Refinement output already exists in $out" >&2
  exit 1
fi
source "$runtime/env.sh"
source "$runtime/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}"
ros2 run air_slam map_refinement --ros-args \
  -p "map_root:=$out" -p "model_dir:=$runtime/src/air_slam/output" -p "config_path:=$rig/mr.yaml" \
  -p "voc_path:=$runtime/src/air_slam/voc/point_voc_L4.bin" 2>&1 | tee "$out/refinement.log"
test -s "$out/trajectory_v1.txt" && test -s "$out/AirSLAM_mapv1.bin"
