# 银河 G1 手柄底盘遥控

银河入口读取 Xbox 模式手柄的 `/galbot_joy/joy`，发布 `/galbot_joy/cmd_vel`，由独立桥接进程向 G1 SDK 发送速度。只控制前进、后退、左转和右转。以 `galbot_joy.launch.py` 启动银河入口。

| 操作 | 默认映射 |
| --- | --- |
| 使能 | 松开 LB 且左摇杆归中后，再按住 LB（`buttons[4]`） |
| 前进、后退 | 左摇杆上下（`axes[1]`），限速 0.15 m/s |
| 左转、右转 | 左摇杆左右（`axes[0]`），限速 0.30 rad/s |
| 停车 | 松开 LB，或让左摇杆回到死区 |

左摇杆死区为 0.12。倒车时向左拨仍然使用左转角速度。速度按 20 Hz 发布。手柄输入或速度话题中断达到 300 ms 后清除运动指令。手柄掉线或消息异常之后，需要松开 LB，并让摇杆归中，再按住 LB。速度话题或 SDK 链路超时、速度无效或 SDK 错误时，会尝试停车并关闭整组节点。恢复时请重启遥控入口，再按上述步骤使能。

## 构建

把本仓库放到 ROS 2 Foxy 工作区的 `src` 下。下面以 `~/galbot_joy_ws/src/galbot_wheeltec_joy` 为例。系统需有 `colcon` 和 Foxy 的 `joy`（`ros-foxy-joy`）。

```bash
cd ~/galbot_joy_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select wheeltec_joy --cmake-args -DBUILD_LEGACY_REMOTE=OFF -DBUILD_TESTING=OFF
```

旧 `wheeltec_joy` 可执行文件和轮趣入口沿用原行为。旧夹爪和语音节点 `joy_remote` 默认关闭。如确需构建旧节点，请先安装 `rclcpp_action`、`control_msgs`、`preset_voice` 并加载它们的环境，再指定 `-DBUILD_LEGACY_REMOTE=ON`。

## 手柄识别与干运行

```bash
source /opt/ros/foxy/setup.bash
ros2 run joy joy_enumerate_devices
ls -l /dev/input/js* /dev/input/by-id/
```

`joy_node` 通过 SDL 编号选择设备。`device_id` 默认是 `0`，也可用 `device_name` 指定枚举出的完整设备名。Linux 的 `/dev/input/js0` 和 `/dev/input/by-id/` 可用于诊断 USB 设备，SDL 编号以 `joy_enumerate_devices` 输出为准。

```bash
cd ~/galbot_joy_ws
bash src/galbot_wheeltec_joy/scripts/run_galbot_joy.sh device_id:=0
```

干运行是默认模式。它记录速度变化，完全不加载银河 SDK。另开终端核对实际手柄映射与速度输出。

```bash
source /opt/ros/foxy/setup.bash
source ~/galbot_joy_ws/install/setup.bash
ros2 topic echo /galbot_joy/joy
ros2 topic echo /galbot_joy/cmd_vel
```

先核实 LB、前后和左右映射，再验证松 LB 后归零。保留接收器，关闭或移走无线手柄，观察 `/galbot_joy/joy` 是否停止或回零。SDL 可能持续重发接收器保留的值，因此话题持续发布不能证明无线链路仍在线。若无线断开后仍持续输出运动请求，请继续使用干运行，实机启用前须解决断联停车。

## 实机模式与停止

真机运动前先完成上述干运行验证、清空运动范围，并安排可立即触发急停的人员。仅开启一个底盘遥控入口，确保其他底盘控制器处于合适的操作状态。首次运行可降低速度。

```bash
cd ~/galbot_joy_ws
GALBOT_SDK_DIR=/data/galbot/lib bash src/galbot_wheeltec_joy/scripts/run_galbot_joy.sh \
  device_id:=0 dry_run:=false v_linear:=0.05 v_angular:=0.15
```

脚本使用 `/usr/bin/python3` 和 Foxy 工作区。SDK 子进程单独加载 `GALBOT_SDK_DIR` 指向的 SDK 1.10.0，默认 `/data/galbot/lib`。SDK 由首次有效运动指令启动。初始化触发指令和就绪前收到的积压指令均会丢弃。终端提示 SDK 就绪后，请松开 LB 并让摇杆归中，再按住 LB 操作。

停车请先松开 LB。结束运行在启动终端按 **Ctrl+C**。若软件停车失败，立即使用机器人急停。SDK 1.10.0 的 `duration_s=0.0` 表示单次发送，依赖仍在运行的程序监控输入并执行 `stop_base()`。SDK 进程被强制结束、SDK 调用卡死或主机掉电时，软件无法保证实物停车。

本次实现阶段未驱动机器人运动。主机已枚举飞智 Direwolf 4 Xbox 模式接收器（`045e:028e`），并读取到中立位的 `/joy` 数据。按键映射、无线断链与实际底盘停车仍需操作验收。
