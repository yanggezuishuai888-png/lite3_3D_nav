# Lite3 传感器网关

C++17 / ament_cmake 包。狗端 Sender 和 PC Receiver 通过 UDP 收发双目或 RGB-D 图像、内参、相机内部 TF、IMU、足式里程计及其他遥测。PC 日常启动脚本同时启动命令 Sender。

## 常用入口

| 任务 | 说明 |
| --- | --- |
| 启动两端、录制双目数据和检查真实出帧 | [日常运行脚本](../../scripts/Explanation.md#stereo-bringup) |
| 构建与排查旧版部署、查话题和双目回滚 | [网关使用手册](docs/usage.md) |
| 查线上的消息格式 | [UDP 协议](docs/protocol.md) |
| 对照历史联调和当前建图进度 | [网关验收记录](docs/validation.md) · [项目进度](../../docs/project_status.md) |
| 切换有线 PTP 或无线源时间 | [授时模式](../../scripts/time_modes/README.md) |

## 运行配置

| 模式 | 狗端 → PC | 发布资格 |
| --- | --- | --- |
| `wired-ptp` | `10.42.0.2 → 10.42.0.1` | 检查本地源时间和跨机时钟映射。 |
| `wireless-source` 双目 | `192.168.50.2 → 192.168.50.1` | 检查狗端源时间和链路。保留相机与 IMU 的源时间关系。 |

狗端 ROS 域为 0，PC 为 74。传感器使用 UDP 45001/45003。相机由狗端服务启动，网关负责 ROS 订阅、编解码和传输。机体安装 TF 由 `urdf_pkg` 维护。
