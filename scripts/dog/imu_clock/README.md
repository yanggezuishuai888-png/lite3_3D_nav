# Lite3 建图 IMU 时间校正

## 内容索引

- [校正方法](#校正方法)
- [隔离构建](#隔离构建)
- [试验切换与回滚](#试验切换与回滚)
- [IMU 链路打点](#imu-链路打点)
- [日常双目启动与图像打点](#日常双目启动与图像打点)
- [验证](#验证)

## 校正方法

`patch_transfer.py` 用于构建狗端的隔离版 `jetson2motion`。它接入 IMU 报文的板端毫秒计数和 Jetson 内核收包时间。在线估计使用 2 秒分窗的低分位到达样本，等获得两个有效窗口后才开始发布。拟合按较长的历史估计频率，偏移修正渐进应用。原来的 `/imu/data` 仍按现有方式发布。校正流在本机单调时间轴打戳，由 Sender 继续转换到相机使用的时间轴。

校正流保留板端长间隔。遇到同一板端计数时，实验版保留先到的一条并记录舍弃。晚到的数据不会把当前计数拉回去。可确认的回绕持续换算。连续出现的异常计数序列被视为新的时间段并重新预热。无线接收端继续在 `/lite3/imu/data` 发布 Sender 选中的一路。切换不增加第二条无线 IMU 流。

## 隔离构建

在狗端独立目录中运行，目录内放入本目录的 `patch_transfer.py`、`board_imu_clock.hpp` 和 `switch_transfer.sh`，以及网关的 `src/lite3_sensor_gateway/include/lite3_sensor_gateway/imu_trace.hpp`。

```bash
cp -a /home/ysc/lite_cog_ros2/transfer/src/transfer transfer
python3 patch_transfer.py transfer
source /opt/ros/foxy/setup.bash
source /home/ysc/lite_cog_ros2/transfer/install/local_setup.bash
cmake -S transfer -B transfer-build -DCMAKE_BUILD_TYPE=Release
cmake --build transfer-build --target jetson2motion -j2
```

Sender 隔离构建使用当前工作区的 `lite3_sensor_gateway` 包。调整的启动参数 `imu_topic` 可选，原 Sender YAML 的配置在省略参数时继续起效。旧 Sender 也可通过其参数文件中的 `imu_topic` 使用新话题。

## 试验切换与回滚

切换 `transfer_ros2.service` 时短暂中断运动转发。在机器人静止时执行。

```bash
sudo bash "$trial/switch_transfer.sh" enable
```

脚本使用 `/run` 下的 systemd 临时覆盖文件加载隔离构建，等待校正 IMU 就绪。现有 Sender 停止后，使用匹配的隔离构建启动。

```bash
LITE3_STEREO_INSTALL="$trial/gateway-install" \
  bash "$trial/start_sensor_gateway.sh" start \
  --camera stereo-ir imu_topic:=/imu/data_corrected
```

PC 按原方式启动双目接收。回滚时停止试验 Sender，执行 `sudo bash "$trial/switch_transfer.sh" disable`，再用原来的双目 Sender 启动命令。试验覆盖在狗端重启后会消失，重新测试时需先确认校正话题已经就绪。

## IMU 链路打点

打点是在数据经过程序的关键位置时，留一条简短记录。每条记录带源时间或序号、本机单调时间，以及这一步是否成功。发生卡顿时，沿同一条数据查到最后一个正常位置。之前的轻探针可以继续测两端话题，进程内打点可以追到队列、发包和发布。

先停旧 Sender 和 PC Receiver，机器人保持静止。狗端已经启用板端时间校正时，用 `sudo bash "$trial/switch_transfer.sh" update --trace` 切到带打点的构建。重启后第一次启用用 `enable --trace`。命令会打印 `motion.csv` 的路径。

狗端启动新 Sender。

```bash
trace_dir="$(mktemp -d "$HOME/workspace/lite3-imu-send.XXXXXX")"
printf 'Sender trace %s/sender.csv\n' "$trace_dir"
LITE3_SENDER_IMU_TRACE="$trace_dir/sender.csv" \
LITE3_STEREO_INSTALL="$trial/gateway-install" \
  bash "$trial/start_sensor_gateway.sh" start --camera stereo-ir imu_topic:=/imu/data_corrected
```

PC 使用带打点的隔离安装目录，替换下面的 `<构建目录>`。

```bash
trace_dir="$(mktemp -d "$HOME/bag/lite3-imu-recv.XXXXXX")"
printf 'Receiver trace %s/receiver.csv\n' "$trace_dir"
LITE3_RECEIVER_IMU_TRACE="$trace_dir/receiver.csv" \
LITE3_STEREO_INSTALL="$HOME/ros2_ws/build/<构建目录>/install" \
  bash "$HOME/ros2_ws/scripts/run_receiver.sh" --camera stereo-ir
```

三个文件约每秒刷新一次，CSV 的每个写入位置最多保留 24 万行。每个文件都要求新路径。出现 `# lane=... dropped=...` 或 `limited=1` 时，检查相应窗口的记录是否完整。末尾以 `#` 开头的行是诊断统计。未设置路径时关闭打点。

- `motion.csv` 的 `value` 是运动板毫秒计数，`detail=1` 表示使用内核收包时间。其 `raw_ns` 是原 `/imu/data` 时间戳，`source_ns` 是校正后的 `/imu/data_corrected` 时间戳。校正流没有输出时，`source_ns=0`。按 `motion.csv` 的 `source_ns` 对 `sender.csv` 的 `raw_ns`。
- Sender 与 Receiver 按 `session,sequence` 对账。Sender 入队前被时钟或时间戳检查拦下的记录无无线序号，可按 `raw_ns` 追查。Sender 的 `udp_sent` 是本机内核接收了发包请求，`udp_send_failed` 的 `value` 是末次错误号，两种记录的 `detail` 都是发送失败的尝试次数。
- Receiver 的 `udp_received` 记收到且识别出 IMU 头部的报文，`value` 是该 UDP 套接字的内核收包队列溢出累计值。`ros_published` 的 `value` 是实际 ROS 时间戳。用它对录包可以继续查 Receiver 发布到录包这一段。两台机器的 `mono_ns` 各用于本机耗时。

之后定位问题可以把这段话给 Codex。

> 请用低开销打点追查 Lite3 的数据链路。先核对实际运行的二进制、配置和已启用的打点。用同一条数据的源时间或序号串起采集、Sender、Receiver 和 ROS 发布。把本机到站时间、队列丢弃、发送错误、接收和发布结果写到有界的诊断记录。用卡顿时间或 bag 的源时间截取对应窗口，指出第一处缺失或延迟以及证据。复用已有打点，避免额外订阅大图像。

## 日常双目启动与图像打点

两端的正式脚本在双目模式下使用各自工作区的 `build/stereo-ir-current` 安装入口。狗端的默认双目构建订阅 `/imu/data_corrected`。狗端整机重启后，先按上文启用校正话题。

当前狗端部署的校正构建在 `$HOME/workspace/lite3-imu-trace.Dmx0DG`。在狗端执行 `sudo bash "$HOME/workspace/lite3-imu-trace.Dmx0DG/switch_transfer.sh" status` 检查，狗保持静止且校正尚未启用时，将 `status` 换为 `enable`。需要同时记录运动板打点时用 `enable --trace`。

```bash
# PC
bash "$HOME/ros2_ws/scripts/run_receiver.sh" --camera stereo-ir

# 狗端
bash "$HOME/workspace/lite3_ws/scripts/start_sensor_gateway.sh" start --camera stereo-ir
```

正式入口每次启动双目时会打印新的 CSV 路径，默认在各自工作区的 `log/image-audit/`。收发进程正常退出时才写 CSV。内存缓冲保留最近的逐帧记录，验收时结合 CSV 的覆盖计数确认记录范围。用 `LITE3_IMAGE_AUDIT=0` 关闭自动建档。仍可用 `LITE3_IMAGE_AUDIT_FILE` 指定一条新路径，或用 `LITE3_STEREO_INSTALL` 临时选择以前的构建。狗端指定旧构建时按该构建的配置选择 IMU。

## 验证

`test_board_imu_clock.cc` 验证成簇到达、重复、乱序、长间隔、重启和回绕。`smoke.py` 在隔离 ROS 域和环回 UDP 地址内启动试验二进制，验证报文到达、重打戳、发送与接收，并逐条核对三个打点文件。

首次实车验收时重新录制双目和 IMU。比较原始与校正序列的样本数、间隔及图像转动和陀螺积分的相对偏差。确认启动、停顿与重启行为，再将其用于正式建图。

新版 `stereo_inertial_euroc` 的 `--imu-guard` 显式启用边界插值。它使用图像两侧的有效样本，并剔除不递增或极近的样本。缺少有效覆盖时，当前地图用视觉跟踪，期间停止插入带不完整惯性约束的关键帧。数据恢复后开启新的惯性子图，原图保留在 Atlas 内。该选项适用于这版双目惯性回放入口。
