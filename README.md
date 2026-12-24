# 绝影 Lite3 专业版 ROS 2 视觉建图与导航工作空间

## 内容索引

- [常用入口](#quick-links)
- [环境与快速开始](#quick-start)
- [工作空间结构](#layout)
- [源码目录索引](#source-index)
- [构建、运行与文档归属](#maintenance)

本工作空间将 Lite3 上的 D435i、外置 IMU 和足式里程计发送到 PC，用于视觉惯性建图、定位和后续导航。根 README 汇总日常入口，验收证据和待办在 [项目进度](docs/project_status.md) 更新，运行参数在各模块说明维护。

**当前主线是 ORB-SLAM3 双目惯性建图。** 走廊数据已跑通，仍有 Z 轴漂移。RTAB-Map 双目视觉里程计和 AirSLAM 掉头定位均未通过当前建图验收。地图重定位与实车导航待验证。 [项目进度](docs/project_status.md)

<a id="quick-links"></a>

## 常用入口

| 任务 | 入口 |
| --- | --- |
| 看当前基线、验收结果和下一步 | [项目进度](docs/project_status.md) |
| 启动双目相机和两端收发、发布静态 TF、录制 MCAP | [运行脚本说明](scripts/Explanation.md) |
| 审计录包、导出数据、运行 ORB-SLAM3 Viewer | [ORB-SLAM3 数据工具](third_party/orb3_tools/README.md) |
| 查看 RTAB-Map 双目、IMU、足式里程计实验 | [RTAB-Map 模块](src/rtabmap_robot/README.md) |
| 复现 AirSLAM 独立构建和回放 | [AirSLAM 接入](third_party/airslam_tools/README.md) |
| 排查相机、网络、图像或 IMU 间隔 | [网关说明](src/lite3_sensor_gateway/README.md) · [IMU 时间校正与打点](scripts/dog/imu_clock/README.md) |

<a id="quick-start"></a>

## 环境与快速开始

| 项目 | PC | Lite3 狗端 |
| --- | --- | --- |
| 工作空间 | `$HOME/ros2_ws` | `$HOME/workspace/lite3_ws` |
| ROS 2 | Ubuntu 24.04 / Jazzy | 厂家环境 / Foxy |
| DDS | Domain 74，CycloneDDS，本机发现 | Domain 0，CycloneDDS |
| 当前建图数据 | 订阅左右 IR、外置 IMU、足式里程计和诊断 | D435i 双目 IR `640×480 @ 30 Hz`，外置 IMU 约 `200 Hz` |
| 双机互通 | UDP 网关接收 | UDP 网关发送 |

在 PC 新终端加载环境后，先用网关状态检查链路。启用狗端校正 IMU、两端启动顺序和停止命令见 [双目采集与录包](scripts/Explanation.md#stereo-bringup)。

```bash
cd "$HOME/ros2_ws"
source scripts/pc_ros_env.bash
ros2 topic list
ros2 topic echo /lite3/gateway/status --once
```

<a id="layout"></a>

## 工作空间结构

```text
ros2_ws/
├── README.md                    # 项目总入口
├── docs/                        # 项目进度和验收记录
├── scripts/                     # 日常采集、狗端部署、授时、回滚
├── src/                         # ROS 2 功能包与独立 AirSLAM 实验
├── third_party/                 # ORB-SLAM3、Pangolin 和算法适配工具
└── build/、install/、log/       # 本机构建、安装和运行结果

~/bag/                           # 原始 MCAP、导出数据集和轨迹验收产物
```

<a id="source-index"></a>

## 源码目录索引

| 位置 | 职责 | 详细说明 |
| --- | --- | --- |
| `src/` | ROS 数据网关、机器人模型、里程计、可视化、RTAB-Map | [ROS 2 功能包索引](src/README_pkg.md) |
| `scripts/` | 启动和停止、相机模式、IMU 校时与回滚、Wi-Fi 和 PTP | [运行脚本说明](scripts/Explanation.md) |
| `third_party/ORB_SLAM3/` · `third_party/Pangolin/` | ORB-SLAM3 本地源码、Viewer 依赖 | [项目回放入口](third_party/orb3_tools/README.md#orb-replay) |
| `third_party/orb3_tools/` | 录包 QoS、离线审计、数据集转换 | [工具目录](third_party/orb3_tools/README.md) |
| `third_party/airslam_tools/` | AirSLAM 数据转换、话题适配和地图优化 | [实验说明](third_party/airslam_tools/README.md) |

<a id="maintenance"></a>

## 构建、运行与文档归属

| 内容 | 维护位置 |
| --- | --- |
| 网关编译、UDP 协议、话题、授时及历史验收 | [网关包说明](src/lite3_sensor_gateway/README.md) |
| 开机采集顺序、相机切换、录包及日志位置 | [运行脚本说明](scripts/Explanation.md) |
| 建图质量、已知问题、实验结论和下一轮验收 | [项目进度](docs/project_status.md) |
| 功能包启动入口与 TF、里程计职责 | [功能包索引](src/README_pkg.md) |

日常双目收发依赖两端各自的 `build/stereo-ir-current`。ORB-SLAM3 验收使用独立构建下的可执行文件。清理构建目录前先核对这些路径，并保留需要复现的配置。原始 bag 和建图产物位于 `~/bag/`，RTAB-Map 的本地数据库路径见 [模块说明](src/rtabmap_robot/README.md)。
