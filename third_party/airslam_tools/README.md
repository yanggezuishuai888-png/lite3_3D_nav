# Lite3 AirSLAM 双目惯性实验

## 内容索引

- [当前状态](#status)
- [源码与工具](#tools)
- [离线与话题回放](#replay)

<a id="status"></a>

## 当前状态

Jazzy 接入可运行，`lite3_topics` 已接入左右图和外置 IMU。当前掉头仍有漂移，走廊建图验收未通过。 [项目进度](../../docs/project_status.md)

<a id="tools"></a>

## 源码与工具

本机独立工程位于 `src/airslam-jazzy`，AirSLAM 源码位于其 `src/air_slam` 下。使用社区仓库 `maikelborys/AirSLAM_ROS_D455` 的 `jazzy-port`，本地基于提交 `99786f8`。启动脚本使用这个工程的安装目录、CUDA/TensorRT 运行库和已生成的模型引擎。

| 文件 | 用途 |
| --- | --- |
| [lite3_topics.cpp](lite3_topics.cpp) | 用源时间配对两路图像，收集对应 IMU 并交给 AirSLAM。 |
| [prepare_lite3.py](prepare_lite3.py) | 从 ORB 导出目录生成 AirSLAM 数据目录、时间戳和相机外参。 |
| [run_topics.sh](run_topics.sh) | 接入 PC Receiver 或 bag 回放出来的 ROS 话题。 |
| [run_mapping.sh](run_mapping.sh) | 直接读取离线数据，建图并调用地图优化。 |
| [refine_map.sh](refine_map.sh) | 单独优化已有初始地图。 |

<a id="replay"></a>

## 离线与话题回放

从已有 ORB 导出目录准备数据，使用与原始录包一致的安装外参。目标目录必须是新目录。

```bash
cd "$HOME/ros2_ws"
source scripts/pc_ros_env.bash
orb_data="$HOME/bag/orb3_dataset/binocular_12_8_30HZ"
air_data="$HOME/bag/airslam_dataset/binocular_12_8_30HZ"
upstream="$PWD/src/airslam-jazzy/src/air_slam"
python3 third_party/airslam_tools/prepare_lite3.py "$orb_data" "$air_data" "$upstream"
ROS_DOMAIN_ID=87 bash third_party/airslam_tools/run_mapping.sh "$air_data"
```

使用 ROS 话题验证时，改用 `bash third_party/airslam_tools/run_topics.sh "$air_data"`，让适配器、PC Receiver 或 bag 播放器处于同一 ROS 域。离线读文件和话题回放分别生成运行目录。对比掉头时的位姿跳变、去回程错层和优化日志中的回环次数。
