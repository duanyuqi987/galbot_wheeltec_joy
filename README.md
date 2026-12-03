# 银河 G1 手柄遥控

## 日常使用

> 状态（2026-12-03 11:45 后现场观察）：旧 `waist-20261202` 服务保持 enabled，接收器已重新绑定并获得 SDKready，实际底盘动作尚未验证。双臂新版未部署，厂家当前模式评分仍未就绪，实物双臂验收尚未进行。停车竞态修复已通过软件复验；下文双臂操作说明适用于新版本。

机器人开机后，服务按配置连接银河 SDK，并等待固定的飞智 Direwolf 4 接收器。手柄开机配对后，先松开 LB、RB、LT、RT，让两根摇杆回中。操作时保持周围安全空间；遥控异常先松开肩键，机器人未停时立即使用急停。

LB、RB 是位于 LT、RT 扳机上方的左、右肩键。开机进入底盘模式（BASE）。要切换模式、选择机械臂或切换精度，必须先松开两个肩键、两个扳机，并让两根摇杆回中，再按相应面键；不满足条件时的按键不会在之后自动补执行。

| 面键 | 作用 |
| --- | --- |
| Y | 在 BASE 和机械臂模式 ARM 之间切换 |
| X | ARM 中选择左臂；再次按 X 锁定并取消选择 |
| B | ARM 中选择右臂；再次按 B 锁定并取消选择 |
| A | ARM 中切换普通和精细速度 |

每次进入 ARM 默认没有选臂，且为普通速度。先选一只臂，再按住 LB 操作；未选臂时不会产生机械臂或夹爪动作。一次只控制选中的一只臂。

### BASE：底盘、腰部和升降

| 操作 | 手柄输入 | 服务默认请求速度 |
| --- | --- | --- |
| 前进、后退 | 按住 LB，左摇杆前后 | 最高 0.35 m/s，随推杆幅度变化 |
| 左转、右转 | 按住 LB，左摇杆左右 | 0.20 rad/s |
| 躯干升降 | 按住 RB，右摇杆上下 | 0.01 m/s |
| 腰部旋转 | 按住 RB，右摇杆左右 | 0.10 rad/s |

两组可同时操作。松开 LB 停止底盘，松开 RB 清除腰部和升降目标；相应摇杆回中也停止对应方向。双摇杆死区为 0.12，倒车时仍按左摇杆左右方向转向。升降采用厂家三电机联动，操作时保持上身直立，连杆运动可能带来少量前后位移。实际腰部旋向、升降与松键停车仍需现场验证。

### ARM：末端和夹爪

| 操作 | 手柄输入 |
| --- | --- |
| 前后平移 X | 按住 LB，左摇杆上下 |
| 左右平移 Y | 按住 LB，左摇杆左右 |
| 上下平移 Z | 按住 LB，右摇杆上下 |
| 俯仰 pitch | 同时按住 LB、RB，左摇杆上下 |
| 偏航 yaw | 同时按住 LB、RB，左摇杆左右 |
| 末端自身轴 roll | 同时按住 LB、RB，右摇杆左右 |
| 逐步开爪 | 按住 LB 和 LT |
| 逐步合爪 | 按住 LB 和 RT |

仅按 LB 是平移层；同时按住 LB、RB 是姿态层，姿态层不发送平移。切换层时先将摇杆回中，再操作；LB 可以保持按住。平移方向以机器人基座的前、左、上为 X、Y、Z 正方向。旋转作用于末端局部轴。

| 速度 | 平移上限 | 旋转上限 | 夹爪请求速度 |
| --- | --- | --- | --- |
| 普通 | 0.02 m/s | 5°/s | 0.01 m/s |
| 精细 | 0.005 m/s | 1°/s | 0.005 m/s |

同时按 LT、RT 会停止开合。松开 LB 时机械臂持姿，夹爪保持握持：合爪停止时保持最后握持目标；开爪停止时冻结实测宽度。夹爪默认宽度范围 0–0.10 m，最大 effort 为 5，命令非阻塞。不要将软件持姿或握持视为断电后的物理制动保证；实物抓放、负载和制动仍需现场验证。

当前控制点是厂家 `left_arm_end_effector_mount_link` / `right_arm_end_effector_mount_link` 末端挂载点，并非已标定的夹指中心。若需围绕夹指中心精确旋转，须先标定真实工具 TCP 偏置。碰撞检查只覆盖已加载的机器人和地面模型，不能代替对现场障碍物的实时感知。

### 断连和重新连接

输入断流时运动请求全零、使能为 false，原选臂仍可显示，不能把显示选臂理解为已使能；恢复输入后须先松开两个肩键和扳机、让双杆回中。识别到新接收器时才清除选臂，需重新选择。USB 接收器拔出后服务继续等待，无总等待时限；插回后自动核对固定身份并读取初始状态。若无线链路故障但接收器仍在线并持续保留旧值，不能仅凭设备在线判断链路健康。

## 构建和安装开机服务

把仓库放在 ROS 2 Foxy 工作区的 `src` 下。以下以 `~/galbot_joy_ws` 为例，需安装 `colcon` 和 `ros-foxy-joy`：

```bash
cd ~/galbot_joy_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select wheeltec_joy --cmake-args -DBUILD_LEGACY_REMOTE=OFF -DBUILD_TESTING=OFF
sudo bash src/galbot_wheeltec_joy/scripts/install_galbot_joy_service.sh
```

安装脚本写入 `/etc/systemd/system/galbot-joy.service`、`/usr/local/libexec/galbot-joy/run-service` 和 `/etc/default/galbot-joy`，启用开机启动；既有环境配置会保留，不同的旧服务文件和启动脚本留存 `.previous`。机械臂后端默认 `disabled`；要启用机械臂遥控，编辑 `/etc/default/galbot-joy`，明确设置：

```bash
GALBOT_JOY_ARM_BACKEND=ik_pvt
GALBOT_JOY_GRIPPER_EFFORT=5
```

夹爪 effort 不得超过 5。更改配置后，在现场确认安全时启动或重启服务：

```bash
sudo systemctl start galbot-joy.service
# 若服务已运行且修改了配置，执行：
sudo systemctl restart galbot-joy.service
systemctl status galbot-joy.service
journalctl -u galbot-joy.service -n 80 --no-pager
journalctl -u galbot-joy.service -f
```

服务以 `galbot` 用户及 `input` 附加组运行，SDK 默认位于 `/data/galbot/lib`，SDK 握手最多等待 30 秒；USB 等待独立且无总时限。实机入口必须由 systemd 启动，继承 FD 9 独占锁并绑定 `/dev/input/by-id/usb-Flydigi_Flydigi_Direwolf_4_Flydigi_Direwolf_4-event-joystick`，同时核对设备名称。SDK 在隔离进程中运行，握手阶段不发送运动或停车指令。

机械臂后端以新鲜完整的 21 关节状态和固定基座局部坐标为输入，调用厂家 IK，启用碰撞检查且不直接执行；候选再经正运动学、三点模型碰撞和单步关节变化不超过 0.02 rad 检查，仅向选中臂发送 7 关节 PVT。每次请求目标步长不超过 2 mm / 0.5°。软拒绝时持姿，并须释放 LB 后重新使能；底盘服务继续保留。

### 停止和回退

临时停止保留开机自启；手动停止后不会立即自动恢复，需执行 `start`：

```bash
sudo systemctl stop galbot-joy.service
# 需要恢复时：
sudo systemctl start galbot-joy.service
```

停止并关闭开机自启使用 `sudo systemctl disable --now galbot-joy.service`。恢复安装前版本时，仅在相应 `.previous` 文件存在时复制回原路径，再执行 `sudo systemctl daemon-reload`；首次安装没有上一版。进程正常退出、输入超时或断连时会尝试停止本模块目标；SDK 卡死、被强制结束或主机掉电时无法保证实物停车。

## 干运行与排查

干运行不加载银河 SDK，话题使用 `/galbot_joy_dry_run` 前缀。实物手柄可被两个入口同时读取，因此使用前临时停真实服务，结束或中断时恢复原先的运行状态。以下在机器人上执行；脚本仅在服务原先为 active 时恢复启动：

```bash
(
  was_active=0
  if systemctl is-active --quiet galbot-joy.service; then was_active=1; fi
  restore_service() {
    if [ "$was_active" -eq 1 ]; then
      sudo systemctl start galbot-joy.service || echo '服务恢复失败，请检查 systemctl status galbot-joy.service' >&2
    fi
  }
  trap restore_service EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  sudo systemctl stop galbot-joy.service || exit 1
  cd ~/galbot_joy_ws || exit 1
  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79 bash src/galbot_wheeltec_joy/scripts/run_galbot_joy.sh device_id:=0
)
```

按 Ctrl+C 结束干运行，检查服务是否恢复到原状态。若终端或主机异常中断导致清理未执行，手动检查并在原先运行时执行 `sudo systemctl start galbot-joy.service`。

另开终端查看干运行输入、控制和状态：

```bash
source /opt/ros/foxy/setup.bash
source ~/galbot_joy_ws/install/setup.bash
ros2 run joy joy_enumerate_devices
ls -l /dev/input/by-id/
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79 ros2 topic echo --qos-reliability best_effort /galbot_joy_dry_run/joy
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79 ros2 topic echo /galbot_joy_dry_run/control
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79 ros2 topic echo --qos-durability transient_local /galbot_joy_dry_run/status
```

实机 ROS 话题仅在机器人本机的域 79 内可见。在机器人上加载工作区环境后查看：

```bash
source /opt/ros/foxy/setup.bash
source ~/galbot_joy_ws/install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79 ros2 topic echo --qos-reliability best_effort /galbot_joy/joy
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79 ros2 topic echo /galbot_joy/control
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79 ros2 topic echo --qos-durability transient_local /galbot_joy/status
```

控制话题 `/galbot_joy/control` 类型为 `wheeltec_joy/msg/GalbotTeleopCommand`，取代旧私有 `Twist`；状态话题 `/galbot_joy/status` 是带 `transient_local` 的 `std_msgs/msg/String`。干运行使用对应的 `/galbot_joy_dry_run/control` 和 `/galbot_joy_dry_run/status`。旧 `wheeltec_joy` 和轮趣入口沿用原行为，旧夹爪和语音节点 `joy_remote` 默认关闭；需要构建时先安装并加载 `rclcpp_action`、`control_msgs` 和 `preset_voice`，再指定 `-DBUILD_LEGACY_REMOTE=ON`。

若 SDK 初始化超时且日志提示共享内存创建失败，可先检查 `df -h /dev/shm` 并由维护人员排查使用者；只能在充分确认无引用后处理失效段，切勿执行 `rm -rf /dev/shm/*` 或删除活动段。共享内存空间恢复不等于运动规划服务发现已恢复。
