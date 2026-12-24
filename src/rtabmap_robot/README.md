# Lite3 RTAB-Map 实验

## 内容索引

- [当前状态](#status)
- [模块与参数](#components)
- [运行与查看](#run)

<a id="status"></a>

## 当前状态

已接入双目、外置 IMU 和足式里程计辅助。当前测试中视觉里程计仍有漂移，建图验收未通过。 [项目进度](../../docs/project_status.md)

<a id="components"></a>

## 模块与参数

| 位置 | 用途 |
| --- | --- |
| [launch/rtabmap_stereo.launch.py](launch/rtabmap_stereo.launch.py) | 双目入口，默认启用足式里程计与 IMU 的 EKF。 |
| [config/rtabmap_stereo.yaml](config/rtabmap_stereo.yaml) | 左右图与 CameraInfo、IMU、QoS、同步、TF 和数据库参数。 |
| [config/rtabmap_stereo_params.yaml](config/rtabmap_stereo_params.yaml) | 双目视觉里程计和 RTAB-Map 建图节点的算法参数。 |
| [launch/rtabmap_rgbd.launch.py](launch/rtabmap_rgbd.launch.py) · [config/rtabmap.yaml](config/rtabmap.yaml) | RGB-D 入口及其算法参数。 |
| [rviz/rviz2.rviz](rviz/rviz2.rviz) | 查看地图、TF 和图像。 |

EKF 融合足式里程计与 IMU，发布 `ekf_odom → base_link`。双目视觉里程计把它用作配准初值，仍由视觉估计发布 `/rtabmap/odom`。

<a id="run"></a>

## 运行与查看

PC 接收端已运行后，在另一个终端启动。

```bash
cd "$HOME/ros2_ws"
source scripts/pc_ros_env.bash
ros2 launch rtabmap_robot rtabmap_stereo.launch.py
```

默认每次建图开始时覆盖 `$HOME/ros2_ws/src/rtabmap_robot/db/lite3_live.db`。需要保留实验结果时，通过 `database_path:=绝对路径` 指定独立数据库。

打开另一个同环境的终端，用 `rviz2 -d "$HOME/ros2_ws/src/rtabmap_robot/rviz/rviz2.rviz"` 查看。回放旧包时，建图入口设 `use_sim_time:=true`，录包回放加 `--clock`，使用 bag 中的 `/tf_static`。回放验证时用独立数据库。
