#!/usr/bin/env bash
# Subscribe to the Lite3 receiver (or the same topics from rosbag2).
set -eo pipefail
ws="$(cd "$(dirname "$0")/../.." && pwd)"
runtime="$ws/src/airslam-jazzy"
rig="$(realpath -e "${1:?pass the prepared Lite3 calibration directory}")"
source "$runtime/env.sh"
source "$runtime/install/local_setup.bash"
models="$runtime/src/air_slam/output"
for engine in superpoint_v1_sim_int32 superpoint_lightglue plnet_s0 plnet_s1; do
  test -s "$models/$engine.engine" || { echo "Missing TensorRT engine: $engine" >&2; exit 1; }
done
out="$(mktemp -d "$rig/topics.XXXXXX")"
echo "结果目录 $out"
exec "$(ros2 pkg prefix air_slam)/lib/air_slam/lite3_topics" --ros-args \
  -p "camera_config_path:=$rig/camera.yaml" -p "config_path:=$rig/vo.yaml" \
  -p "model_dir:=$models" -p "saving_dir:=$out"
