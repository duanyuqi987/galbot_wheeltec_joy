# 银河 G1 手柄底盘遥控

## 日常使用

机器人开机后，系统服务会连接银河 SDK 并等待飞智 Direwolf 4 接收器。手柄开机配对后，松开 **LB、RB** 并让两根摇杆回中，再按住对应肩键操作。平时无需 SSH 或终端。

**LB 和 RB 是手柄左上方和右上方的肩键，位于 LT 和 RT 扳机上方。** ABXY 和两个扳机都不参与控制。

| 操作 | 手柄输入 | 开机服务默认限速 |
| --- | --- | --- |
| 前进、后退 | 按住 LB，左摇杆向前、向后 | 0–0.35 m/s，随推杆幅度变化 |
| 左转、右转 | 按住 LB，左摇杆向左、向右 | 0.20 rad/s |
| 腰部左转、右转 | 按住 RB，右摇杆向左、向右 | 默认请求 0.10 rad/s |
| 躯干升降 | 按住 RB，右摇杆向上、向下 | 默认请求 0.01 m/s |
| 停止一组动作 | 松开该组肩键，或让对应摇杆回到死区 | 0 |

两组可以同时操作。松开 LB 停止底盘前后和转向。松开 RB 清除腰部和升降目标，右摇杆单个方向回中只停止该方向。双摇杆死区均为 0.12。前后在死区外按幅度连续调速，满推或满拉均达到对应方向的 0.35 m/s。底盘只走前后和绕自身转向，偏航硬上限为 0.30 rad/s。倒车时仍按左摇杆的左右方向转向。若遥控失败，先松开两个肩键。若底盘未停，立即使用机器人急停。

升降沿用厂家的三关节联动控制，操作时保持上身直立。连杆运动可带来少量前后位移。单次高度目标最多前瞻 5 mm，软限位为 0.98–1.52 m。若实测高度已在软限位之外，只允许朝有效范围回退。程序发现位姿过时或明显倾斜时会停止遥控并重启服务。腰部使用同一厂家控制器的独立旋转目标，请求硬上限为 0.20 rad/s，软限位为 ±1.55 rad。每次最多前瞻 0.05 rad，并保持本次旋转开始时的另一关节角度。首次腰部操作会先暂停底盘，切换完成且输入仍有效时才继续。实际腰部旋向、升降与松键停车仍需现场验证。

这只飞智接收器在一次实际关机和开机测试中从 USB 消失后重新枚举。服务会检测到设备消失并重建连接。若接收器在某种无线故障下仍在线且保持旧值，系统无法仅凭设备在线或持续收到 Joy 判断无线链路健康。

**USB 可以随时拔下再插回。** 拔出时清除运动状态，服务自动恢复到等待状态，开机自启保持启用。USB 等待没有总时限：没有接收器就持续等待，插回后自动核对固定身份、读取完整初始状态。插回后先松开 LB、RB 并让双摇杆回中，再按住对应肩键；不沿用拔出前的输入。下文 30 秒仅是 SDK 连接握手期限，不是 USB 等待期限。

## 构建和安装开机服务

把仓库放在 Foxy 工作区的 `src` 下。下面使用默认工作区 `~/galbot_joy_ws`。系统需有 `colcon` 和 Foxy 的 `joy`（`ros-foxy-joy`）。

```bash
cd ~/galbot_joy_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select wheeltec_joy --cmake-args -DBUILD_LEGACY_REMOTE=OFF -DBUILD_TESTING=OFF
sudo bash src/galbot_wheeltec_joy/scripts/install_galbot_joy_service.sh
```

安装脚本写入 `/etc/systemd/system/galbot-joy.service`、`/usr/local/libexec/galbot-joy/run-service` 和 `/etc/default/galbot-joy`，并启用开机启动。既有环境配置会保留，替换前不同的服务文件和启动脚本会留存 `.previous` 副本。首次启用后，等现场确认可安全操作时再启动服务。

```bash
sudo systemctl start galbot-joy.service
systemctl status galbot-joy.service
journalctl -u galbot-joy.service -n 80 --no-pager
journalctl -u galbot-joy.service -f
```

看到日志中的“银河 G1 SDK 已就绪”和“已绑定飞智接收器”后，可按日常步骤使能。SDK 在握手阶段不发送速度或停车指令。服务使用 `galbot` 用户和 `input` 附加组，无需图形登录。SDK 目录默认为 `/data/galbot/lib`，使用主机配套的 SDK 1.10.0；服务等待 SDK 最多 30 秒，设备等待独立继续。实机入口统一走 systemd 锁，手动 launch 保留干运行。

需要调节服务限速、工作区或 SDK 目录时，使用 `sudoedit /etc/default/galbot-joy`，再执行 `sudo systemctl restart galbot-joy.service`。升级旧服务时，将 `GALBOT_JOY_V_LINEAR` 设为 `0.35`、`GALBOT_JOY_V_WAIST` 设为 `0.10`，并移除旧的 `GALBOT_JOY_V_LATERAL`。期望的接收器路径是 `/dev/input/by-id/usb-Flydigi_Flydigi_Direwolf_4_Flydigi_Direwolf_4-event-joystick`。启动时会核对同一设备的 joydev 接口和 `Microsoft X-Box 360 pad` 名称。

### 停止和回退

临时停止，保留开机自启：

```bash
sudo systemctl stop galbot-joy.service
```

停止并关闭开机自启：

```bash
sudo systemctl disable --now galbot-joy.service
```

若要恢复安装前的服务版本，在上面的停用操作后，仅在对应 `.previous` 文件存在时执行以下恢复命令。首次安装没有上一版，停用即可退出自启。

```bash
sudo cp -p /etc/systemd/system/galbot-joy.service.previous /etc/systemd/system/galbot-joy.service
sudo cp -p /usr/local/libexec/galbot-joy/run-service.previous /usr/local/libexec/galbot-joy/run-service
sudo systemctl daemon-reload
```

服务退出后 systemd 会尝试重新启动，手动执行 `stop` 或 `disable --now` 时保持停止。SDK 1.10.0 的底盘 `duration_s=0.0` 是单次发令。输入超时、进程断开或关闭时，程序会尝试发出 `stop_base()` 并清除本模块发出的腰部和升降目标。SDK 卡死、被强制结束或主机掉电时，程序无法保证实物停车。

## 干运行与排查

要拿实物手柄做干运行，先停实机服务。干运行话题独立，但两种入口仍能读取同一只手柄。

```bash
sudo systemctl stop galbot-joy.service
cd ~/galbot_joy_ws
bash src/galbot_wheeltec_joy/scripts/run_galbot_joy.sh device_id:=0
```

干运行记录速度变化，完全不加载银河 SDK。开另一个终端查看输入和速度，按 **Ctrl+C** 结束干运行。

```bash
source /opt/ros/foxy/setup.bash
source ~/galbot_joy_ws/install/setup.bash
ros2 run joy joy_enumerate_devices
ls -l /dev/input/by-id/
ros2 topic echo /galbot_joy_dry_run/joy
ros2 topic echo /galbot_joy_dry_run/cmd_vel
```

实机 ROS 话题仅在机器人本机的域 79 内可见。在机器人上查看：

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79 ros2 topic echo /galbot_joy/joy
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79 ros2 topic echo /galbot_joy/cmd_vel
```

工程调试时，私有速度话题只用 `linear.x` 表示底盘前后、`angular.z` 表示底盘偏航、`angular.y` 表示腰部旋转请求、`linear.z` 表示躯干升降请求。底盘 SDK 线速度的 Y/Z 始终为零。收到含非零 `linear.y` 的旧消息会停止遥控。

旧 `wheeltec_joy` 和轮趣入口沿用原行为。旧夹爪和语音节点 `joy_remote` 默认关闭。需要构建时先安装并加载 `rclcpp_action`、`control_msgs` 和 `preset_voice`，再指定 `-DBUILD_LEGACY_REMOTE=ON`。
