# Lite3 ROS 2 功能包索引

## 内容索引

- [功能包与入口](#packages)
- [数据与 TF 职责](#data-and-tf)

采集和部署入口见 [运行脚本说明](../scripts/Explanation.md)。算法使用及验收状态见 [项目总入口](../README.md)。

<a id="packages"></a>

## 功能包与入口

| 功能包或目录 | 职责 | 详细说明 |
| --- | --- | --- |
| `lite3_sensor_gateway` | 在 Foxy 与 Jazzy 间用 UDP 转发图像、内参、相机内部 TF、IMU 和遥测，提供网关诊断及命令通道。 | [网关说明](lite3_sensor_gateway/README.md) |
| `urdf_pkg` | 维护机体模型及相机、IMU 安装变换。`static_tf.launch.py` 发布固定关节 TF。 | [静态 TF 启动](urdf_pkg/launch/static_tf.launch.py) · [Lite3 URDF](urdf_pkg/Lite3_urdf/urdf/Lite3.urdf) |
| `ekf_pkg` | 融合足式里程计与外置 IMU，输出 `/odometry/filtered` 和 `ekf_odom → base_link`。 | [EKF 说明](ekf_pkg/README.md) |
| `lite3_leg_odom_adapter` | 校验原始足式里程计，并提供旧 RTAB-Map 配置使用的运动初值 TF。 | [足式里程计适配器](lite3_leg_odom_adapter/README.md) |
| `imu_orientation_viewer` | 观察 IMU 姿态的 ROS 2 可视化工具。 | [入口定义](imu_orientation_viewer/setup.py) |
| `rtabmap_robot` | RTAB-Map RGB-D 和双目实验的启动、参数、RViz 与地图数据库。 | [RTAB-Map 说明](rtabmap_robot/README.md) |
| `airslam-jazzy` | AirSLAM 社区版及本地 CUDA/TensorRT 运行环境，采用独立构建，通过 `COLCON_IGNORE` 从主工作空间构建中排除。 | [AirSLAM 接入说明](../third_party/airslam_tools/README.md) |

<a id="data-and-tf"></a>

## 数据与 TF 职责

```text
D435i 和运动板 → 狗端 ROS 2 → UDP 网关 → PC ROS 2
                                         ├── MCAP → 数据集 → ORB-SLAM3
                                         ├── 双目和 IMU → RTAB-Map / AirSLAM 实验
                                         └── 足式里程计和 IMU → EKF
```

网关提供相机内部 TF，`urdf_pkg` 提供 `base_link` 到相机和 IMU 的装配链。录包时保存两者构成的 `/tf_static`。旧足式适配器与 EKF 是不同的运动初值方案，按建图入口选择，避免同时给 `base_link` 发布两个动态父帧。ORB-SLAM3 离线入口从导出 YAML 读外参。
