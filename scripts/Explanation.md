# Lite3 脚本目录

PC 使用 ROS 2 Jazzy，狗端使用 ROS 2 Foxy。以下 PC 命令从 `~/ros2_ws` 执行。狗端脚本在部署目录中执行，实际路径取决于部署方式。

## PC 日常操作

| 文件 | 用途 |
| --- | --- |
| [pc_ros_env.bash](pc_ros_env.bash) | 在当前终端加载 Jazzy 和工作空间，使用 Domain 74、CycloneDDS 和本机发现。手动运行 `ros2 topic`、`ros2 bag` 或离线审计前先执行 `source scripts/pc_ros_env.bash`。 |
| [run_receiver.sh](run_receiver.sh) | 启动 UDP Receiver 和速度命令 Sender。默认 RGB-D，双目使用 `bash scripts/run_receiver.sh --camera stereo-ir`。 |
| [stop_receiver.sh](stop_receiver.sh) | 用启动时的同一用户执行 `bash scripts/stop_receiver.sh`，停止 PC 的接收和命令发送进程组。狗端进程及独立启动的静态 TF 由各自入口管理。 |
| [record_stereo_gateway.sh](record_stereo_gateway.sh) | 自动加载 PC 环境并录制 MCAP，包含左右 IR、两路 CameraInfo、外置 IMU、足式里程计、超声、手柄、网关诊断、传感器状态及 `/tf_static`。 |

双目录包的 QoS、离线审计和 ORB-SLAM3 数据转换集中在 [third_party/orb3_tools](../third_party/orb3_tools/README.md)。录包脚本会自动加载该目录下的 QoS 文件。

双目录包前确认 PC 已收到左右图、IMU 和所需静态 TF。独立终端先加载 PC 环境，再用 `ros2 launch urdf_pkg static_tf.launch.py` 启动项目的静态 TF。录制完成后按 Ctrl+C，再做离线审计。

```bash
bag="$HOME/bag/lite3-stereo-$(date +%Y%m%d-%H%M%S)"
bash scripts/record_stereo_gateway.sh "$bag"
source scripts/pc_ros_env.bash
python3 third_party/orb3_tools/audit/audit_stereo_gateway_bag.py "$bag"
```

## 狗端相机与收发

| 文件 | 用途 |
| --- | --- |
| [dog/start_sensor_gateway.sh](dog/start_sensor_gateway.sh) | 狗端网关入口，支持 `start`、`status`、`stop`。默认 RGB-D，双目使用 `start --camera stereo-ir`，PC 端选择同一相机模式。有线模式等待 PTP，无线模式使用狗端源时间。 |
| [dog/install_stereo_camera.sh](dog/install_stereo_camera.sh) | 在狗端以 sudo 安装双目服务、相机配置、模式切换入口和探针。需要同目录下的四个配套文件。 |
| [dog/lite3_camera_mode.sh](dog/lite3_camera_mode.sh) | 安装为 `/usr/local/sbin/lite3-camera-mode`。在狗端用 `sudo lite3-camera-mode stereo-ir` 切到双目，或用 `sudo lite3-camera-mode rgbd` 恢复 RGB-D。经此入口切双目时，启动失败会尝试回滚并检查 RGB-D 出帧。 |
| [dog/lite3-realsense-stereo.service](dog/lite3-realsense-stereo.service) | 双目 systemd 单元。启动前等相机释放，启动后检查真实双目配对。 |
| [dog/lite3_camera_probe.py](dog/lite3_camera_probe.py) | 检查相机进程占用和实时出帧，由模式脚本及服务调用。 |
| [dog/realsense-stereo-ir.yaml](dog/realsense-stereo-ir.yaml) | 双 IR 相机配置，目前为 `640×480 @ 15 Hz`。 |

切模式时先停止两端网关，再切狗端相机，最后按同一模式启动两端网关。安装、启动和回滚的完整命令见 [双目运行说明](../src/lite3_sensor_gateway/docs/usage.md#双-ir-无线收发)。

## Wi-Fi 与授时维护

| 文件 | 用途 |
| --- | --- |
| [dog/install_wifi_link_watchdog.sh](dog/install_wifi_link_watchdog.sh) | 安装看门狗并备份原部署。会重新连接狗端热点，维护时从本地终端或有线连接执行。安装器从狗端 `/home/ysc/workspace/lite3_ws/scripts` 读取 watchdog 脚本和单元。 |
| [dog/lite3_wifi_link_watchdog.sh](dog/lite3_wifi_link_watchdog.sh) | 常驻检查狗端 Wi-Fi 及 PC 可达性，连续失败时重连。 |
| [dog/lite3-wifi-link-watchdog.service](dog/lite3-wifi-link-watchdog.service) | 管理狗端 Wi-Fi 看门狗进程。 |
| [dog/rollback_wifi_link_watchdog.sh](dog/rollback_wifi_link_watchdog.sh) | 用 sudo 和安装器生成的完整备份目录恢复原部署，可能重启看门狗。 |
| [lite3_chrony_network_refresh.sh](lite3_chrony_network_refresh.sh) | PC 网络恢复时刷新 Chrony，且仅在选定 `wired-ptp` 并且时间合格后启动 PTP Master。 |
| [NetworkManager/dispatcher.d/90-lite3-chrony-refresh](NetworkManager/dispatcher.d/90-lite3-chrony-refresh) | PC 联网事件触发 Chrony 恢复服务。 |
| [systemd/lite3-chrony-network-refresh.service](systemd/lite3-chrony-network-refresh.service) | PC Chrony 恢复的一次性服务。 |
| [systemd/lite3-ptp4l-pc.service.d/20-recovery.conf](systemd/lite3-ptp4l-pc.service.d/20-recovery.conf) | PC PTP 时间资格检查、重试及 phc2sys 联动。 |
| [systemd/lite3-phc2sys-pc.service.d/20-recovery.conf](systemd/lite3-phc2sys-pc.service.d/20-recovery.conf) | PC phc2sys 异常退出后的恢复配置。 |
| [time_modes/set_pc_time_mode.sh](time_modes/set_pc_time_mode.sh) 和 [time_modes/set_dog_time_mode.sh](time_modes/set_dog_time_mode.sh) | 各在对应机器检查或切换 `wired-ptp` 和 `wireless-source`。狗端另管理传感器服务的 PTP 启动依赖。见 [时间模式说明](time_modes/README.md)。 |

## 清理范围

`__pycache__/` 下的 `.pyc` 是 Python 自动生成的缓存，已被 Git 忽略，可清理。其余脚本和配套文件用于日常运行、部署、故障定位或回滚。狗端服务引用的是已安装的副本，保留仓库内的部署源文件便于重装和恢复。
