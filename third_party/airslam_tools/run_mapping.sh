#!/usr/bin/env bash
# Run the Lite3 stereo-inertial dataset and refine the resulting map.
set -eo pipefail
ws="$(cd "$(dirname "$0")/../.." && pwd)"
runtime="$ws/src/airslam-jazzy"
data="$(realpath -e "${1:?pass the prepared AirSLAM dataset directory}")"
source "$runtime/env.sh"
source "$runtime/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}"
models="$runtime/src/air_slam/output"
for engine in superpoint_v1_sim_int32 superpoint_lightglue plnet_s0 plnet_s1; do
  test -s "$models/$engine.engine" || { echo "Missing TensorRT engine: $engine" >&2; exit 1; }
done
out="$(mktemp -d "$data/run.XXXXXX")"
echo "结果目录 $out"
ros2 run air_slam visual_odometry --ros-args \
  -p "config_path:=$data/vo.yaml" -p "model_dir:=$models" \
  -p "dataroot:=$data" -p "camera_config_path:=$data/camera.yaml" \
  -p "saving_dir:=$out" 2>&1 | tee "$out/odometry.log"
bash "$ws/third_party/airslam_tools/refine_map.sh" "$data" "$out"
