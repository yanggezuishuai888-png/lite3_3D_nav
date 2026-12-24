# Lite3 ORB-SLAM3 数据工具

ORB-SLAM3 源码在 [ORB_SLAM3](../ORB_SLAM3)，可视化依赖在 [Pangolin](../Pangolin)。本目录存放 Lite3 的录包配置、数据检查和转换工具。

## 内容索引

- [工具目录](#tools)
- [审计与转换](#export)
- [ORB-SLAM3 回放](#orb-replay)

<a id="tools"></a>

## 工具目录

| 位置 | 用途 |
| --- | --- |
| [config/stereo_bag_qos.yaml](config/stereo_bag_qos.yaml) | 录包时为 `/tf_static` 设置 transient-local，接收录制前已发布的静态 TF。 |
| [audit/audit_stereo_gateway_bag.py](audit/audit_stereo_gateway_bag.py) | 检查双目 MCAP 的左右图配对、时间间隔、IMU 覆盖及话题完整性。 |
| [audit/analyze_rgbd_audit.py](audit/analyze_rgbd_audit.py) | 对照同一轮 RGB-D 的 Sender 和 Receiver 审计 CSV 定位延迟或断帧，可选关联 bag 和相机日志。 |
| [export_stereo_imu_bag.py](export_stereo_imu_bag.py) | 将双目 MCAP 导出为 ORB-SLAM3 双目惯性数据集，从录包读取标定并生成运行 YAML。 |
| [export_rgbd_bag.py](export_rgbd_bag.py) 和 [export_rgbd_imu_bag.py](export_rgbd_imu_bag.py) | 分别导出 RGB-D 和 RGB-D 惯性数据。对应参数文件在 [config/](config/) 下。 |
| [compensate_imu_lever_arm.py](compensate_imu_lever_arm.py) | 用于对导出的 IMU 文本做杠杆臂补偿实验。 |
| `log/` | 本地 ORB-SLAM3 运行日志，已被 Git 忽略。 |

<a id="export"></a>

## 审计与转换

按 [双目采集与录包](../../scripts/Explanation.md#stereo-bringup) 完成 MCAP 后，在 PC 执行以下命令。替换 `bag` 为刚录好的绝对路径。示例使用 0 ms 相机时间补偿，导出目录需是新目录。已有的走廊基线可直接进入回放。

```bash
cd "$HOME/ros2_ws"
source scripts/pc_ros_env.bash
bag="$HOME/bag/binocular_30hz_20261208-114824"
name="$(basename "$bag")"
python3 third_party/orb3_tools/audit/audit_stereo_gateway_bag.py "$bag"
python3 third_party/orb3_tools/export_stereo_imu_bag.py \
  "$bag" "$HOME/bag/orb3_dataset/$name" --camera-time-offset 0.0
```

核对 `export_summary.json` 中的左右配对、最大源时间间隔及外参。当前导出脚本在 YAML 中写入 `Camera.fps: 15`，图像仍按原始时间戳成对导出。下方回放命令为已确认的 30 Hz 数据生成正确的运行配置。

<a id="orb-replay"></a>

## ORB-SLAM3 回放

下面使用已验收的走廊数据集和带 `--imu-guard` 的本机二进制。运行新导出时更换 `dataset`。需要 Viewer 时在 PC 桌面终端运行。

```bash
ws="$HOME/ros2_ws"
dataset="$HOME/bag/orb3_dataset/binocular_12_8_30HZ"
orb="$ws/build/lite3-imu-orb.iPwkVv/Examples/Stereo-Inertial/stereo_inertial_euroc"

(
  set -euo pipefail
  run="$(mktemp -d "$dataset/run.XXXXXX")"
  cd "$run"
  printf '结果目录 %s\n' "$run"

  sed -e 's/^Camera\.fps:.*/Camera.fps: 30/' \
      -e '/^System\.SaveAtlasToFile:/d' \
      "$dataset/lite3_stereo_inertial.yaml" > settings.yaml

  "$orb" "$ws/third_party/ORB_SLAM3/Vocabulary/ORBvoc.txt" \
    "$run/settings.yaml" "$dataset" "$dataset/timestamps.txt" \
    --imu-guard --viewer 2>&1 | tee orb3.log
)
```

去掉 `--viewer` 可做无界面回放。输出目录保存运行配置、日志、`CameraTrajectory.txt` 和 `KeyFrameTrajectory.txt`。这条命令关闭 Atlas 保存，只用于回放验收。验收看启动到 `end VIBA 2`、首个位姿后有无清图或失跟，以及走廊去回程是否对齐。 [走廊基线与待办](../../docs/project_status.md#orb-baseline)
