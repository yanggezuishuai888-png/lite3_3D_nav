# Lite3 ORB-SLAM3 数据工具

ORB-SLAM3 源码在 [ORB_SLAM3](../ORB_SLAM3)，可视化依赖在 [Pangolin](../Pangolin)。本目录存放 Lite3 的录包配置、数据检查和转换工具。

| 位置 | 用途 |
| --- | --- |
| [config/stereo_bag_qos.yaml](config/stereo_bag_qos.yaml) | 录包时为 `/tf_static` 设置 transient-local，接收录制前已发布的静态 TF。 |
| [audit/audit_stereo_gateway_bag.py](audit/audit_stereo_gateway_bag.py) | 检查双目 MCAP 的左右图配对、时间间隔、IMU 覆盖及话题完整性。 |
| [audit/analyze_rgbd_audit.py](audit/analyze_rgbd_audit.py) | 对照同一轮 RGB-D 的 Sender 和 Receiver 审计 CSV 定位延迟或断帧，可选关联 bag 和相机日志。 |
| [export_stereo_imu_bag.py](export_stereo_imu_bag.py) | 将双目 MCAP 导出为 ORB-SLAM3 双目惯性数据集，从录包读取标定并生成运行 YAML。 |
| [export_rgbd_bag.py](export_rgbd_bag.py) 和 [export_rgbd_imu_bag.py](export_rgbd_imu_bag.py) | 分别导出 RGB-D 和 RGB-D 惯性数据。对应参数文件在 [config/](config/) 下。 |
| [compensate_imu_lever_arm.py](compensate_imu_lever_arm.py) | 用于对导出的 IMU 文本做杠杆臂补偿实验。 |
| `log/` | 本地 ORB-SLAM3 运行日志，已被 Git 忽略。 |

## 在 PC 上录制、审计和转换双目数据

录包入口仍是 [scripts/record_stereo_gateway.sh](../../scripts/record_stereo_gateway.sh)，会自动加载 PC ROS 环境和这里的 QoS 文件。双目收发及静态 TF 的启动步骤见 [脚本目录说明](../../scripts/Explanation.md)。

```bash
cd ~/ros2_ws
name="lite3-stereo-$(date +%Y%m%d-%H%M%S)"
bag="$HOME/bag/$name"
bash scripts/record_stereo_gateway.sh "$bag"
```

按 Ctrl+C 完成录制后，在同一终端审计并转换。示例使用 0 ms 相机时间补偿，输出目录需是新目录。

```bash
source scripts/pc_ros_env.bash
python3 third_party/orb3_tools/audit/audit_stereo_gateway_bag.py "$bag"
python3 third_party/orb3_tools/export_stereo_imu_bag.py \
  "$bag" "$HOME/bag/orb3_dataset/$name" --camera-time-offset 0.0
```
