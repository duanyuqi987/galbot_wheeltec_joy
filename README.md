# 银河 G1 手柄遥控

目标机器人优先使用[无 ROS 独立运行包](#无-ros-独立运行包优先用于目标机器人)控制底盘，并可分别启用躯干、单臂及头部。下方 ROS 入口说明保留原有行为；两种入口的头部操作不同。

## 日常使用

> 2026-12-04 17:30:49，`.191` 已启用独立 SDK 版 `11807320`。底盘、躯干升降、腰部、两根俯仰轴、左右臂、夹爪和头部共用 `galbot-joy.service`，该服务已启用开机自启。启动或接收器重新连接后从底盘模式开始。[当日部署记录](docs/galbot_wheeltec_joy-2026-12-04.html)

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

**身体前后倾（独立 SDK）。** BASE 模式下，先松肩、松扳机、让双杆和十字键回中。按住 **LB＋十字上** 向前倾，按住 **LB＋十字下** 向后仰。使用十字键时保持 RB 松开、两个摇杆和扳机中立。松开 LB 或放开十字键会请求保持当前角度。换方向时先松 LB、回中，再按新方向。

十字上、下操作腰部偏航轴下方的 `leg_joint3`，指令峰值为 0.04 rad/s。独立 SDK 版 `11807320` 支持 **LB＋十字左**前倾、**LB＋十字右**后仰，操作相邻下方的 `leg_joint2`，指令峰值为 0.02 rad/s，距厂家升降曲线的关节偏移上限为 0.04 rad。每次只给选中的俯仰轴改变位置，其余四轴保持实测角度。

整体前后倾以底盘为参考，目标留在 ±4.75° 内。十字键斜按会撤销动作，换方向或换轴前要先松肩回中。要继续用 RB 升降，先用刚才操作的那一组按键回正，让三个升降关节重新接近厂家规定的 `1:3:2` 曲线。独立运行包通过 `GALBOT_JOY_LEAN_ENABLED=1` 启用。

两根轴都操作过时，要分别用各自的十字键回正，再松开双肩并回中。随后按住 **RB＋右摇杆上下** 恢复升降。程序要求俯仰和横滚各在 1° 内，`leg_joint2`、`leg_joint3` 相对联动曲线的误差各在 0.010 rad 内。

上表中的 LB＋左摇杆和 RB＋右摇杆可同时操作。松开 LB 停止底盘，松开 RB 清除腰部和升降目标。相应摇杆回中也停止对应方向。双摇杆死区为 0.12，倒车时仍按左摇杆左右方向转向。升降采用厂家三电机联动，操作时保持上身直立，连杆运动可能带来少量前后位移。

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

| 速度档位及入口 | 平移上限 | 旋转上限 | 夹爪请求速度 |
| --- | --- | --- | --- |
| 普通 · 独立 SDK 点按版 | 0.060 m/s | 15°/s | 0.020 m/s |
| 精细 · 独立 SDK 点按版 | 0.020 m/s | 5°/s | 0.005 m/s |
| 普通 · ROS 入口 | 0.020 m/s | 5°/s | 0.010 m/s |
| 精细 · ROS 入口 | 0.005 m/s | 1°/s | 0.005 m/s |

新独立 SDK 包的手臂点按见[单步操作说明](#独立-sdk-单步操作)。夹爪仍按扳机行程控制开合速度。

同时按 LT、RT 会停止开合。松开 LB 时机械臂持姿，夹爪保持握持：合爪停止时保持最后握持目标；开爪停止时冻结实测宽度。夹爪默认宽度范围 0–0.10 m，最大 effort 为 5，命令非阻塞。不要将软件持姿或握持视为断电后的物理制动保证；实物抓放、负载和制动仍需现场验证。

当前控制点是厂家 `left_arm_end_effector_mount_link` / `right_arm_end_effector_mount_link` 末端挂载点，并非已标定的夹指中心。若需围绕夹指中心精确旋转，须先标定真实工具 TCP 偏置。碰撞检查只覆盖已加载的机器人和地面模型，不能代替对现场障碍物的实时感知。

### 断连和重新连接

输入断流时运动请求全零、使能为 false，原选臂仍可显示，不能把显示选臂理解为已使能；恢复输入后须先松开两个肩键和扳机、让双杆回中。识别到新接收器时才清除选臂，需重新选择。USB 接收器拔出后服务继续等待，无总等待时限；插回后自动核对固定身份并读取初始状态。若无线链路故障但接收器仍在线并持续保留旧值，不能仅凭设备在线判断链路健康。

## 无 ROS 独立运行包：优先用于目标机器人

G1 使用开发端生成的 CPython 3.8 字节码包，通过机器原有的配套 SDK 启动。包中包含 `.pyc` 模块、systemd 单元与默认配置、版本和校验清单。开发端保存项目源码。底盘前后与转向默认启用，躯干、机械臂与头部使用各自的配置开关。升级时应同时核对发布版本与实际配置。

| 操作 | 手柄输入 | 默认请求速度 |
| --- | --- | --- |
| 前进、后退 | 按住 LB，左摇杆前后 | 最高 0.35 m/s，随推杆幅度变化 |
| 底盘转向 | 按住 LB，左摇杆左右 | 最高 0.20 rad/s |
| 躯干升降（需启用） | 按住 RB，右摇杆上下 | 0.01 m/s |
| 腰部旋转（需启用） | 按住 RB，右摇杆左右 | 0.10 rad/s |

以上为 BASE 底盘/躯干模式。启动或重连后两组分别先松开对应肩键并将对应摇杆回中，再按肩键操作。两组可同时使用；松开 LB 只停止底盘，松开 RB 只清除腰部和升降目标，摇杆对应方向回中也停止该方向。升降使用厂家三电机联动并保持上身直立，连杆运动可能带来少量水平位移。[厂家腿部高度接口说明](https://developer.galbot.com/docs/SDK/1.10.0/g1/zh/api_python_reference/#设置腿部高度set_leg_height)。腰部旋向、升降、分组停车和实际制动仍需现场验证。


### 无 ROS 机械臂与头部操作

以下仅适用于包含相应功能的更新包，并须分别显式开启。先松开 LB、RB、LT、RT，让双摇杆和十字键回中，再按面键；不符合中立条件的按键不会自动补执行。Y 在 BASE 与 ARM 机械臂场景之间切换；进入 ARM 默认无选臂、普通档。X 选择左臂，B 选择右臂，再次按相同键取消选择并锁定；A 切换普通和精细档。选臂和档位只在机械臂后端开启时生效。重新连接从 BASE 开始，清除选臂并重新取得操作资格。

| ARM 场景操作 | 输入 |
| --- | --- |
| 末端前后、左右平移 | 按住 LB，左摇杆上下、左右 |
| 末端上下平移 | 按住 LB，右摇杆上下 |
| 末端俯仰、偏航 | 同时按住 LB、RB，左摇杆上下、左右 |
| 末端自身轴 roll | 同时按住 LB、RB，右摇杆左右 |
| 开爪、合爪 | 按住 LB，分别按 LT、RT |

**夹爪操作适用于已选中的手臂。** 切到 ARM 后，从完整中立状态按 X 选左臂或 B 选右臂，再使用以下组合。

- **先扣扳机，再按住 LB。** 保持 RB 松开，双杆和十字键回中。LT 开爪，RT 合爪，该次持肩只控制夹爪。保持 LB 和其余控件中立时，可松开当前扳机再扣另一侧。
- **从中立先按住 LB。** 可用摇杆操作末端，同时用 LT 或 RT 控制选中臂的夹爪。按住 LB 平移，同时按住 LB 和 RB 切到姿态层。切层前让双杆、扳机和十字键回中。

松 LB 请求选中臂保持实测位置。同按 LT 和 RT 停止开合。合爪后释放扳机会保留最后的抓握目标，张爪时释放则冻结实测开度。

| 上一版 `59a8dbe9` 的请求上限 | 末端平移 | 末端旋转 | 夹爪开合 |
| --- | --- | --- | --- |
| 普通档 | 30 mm/s | 7°/s | 20 mm/s |
| 精细档 | 5 mm/s | 1°/s | 5 mm/s |

旧版的摇杆和扳机行程决定请求速度。持续推杆时，控制器根据实测进度续接厂家 SDK 的 8 ms 位置点，每段都有有限的减速尾段。独立 SDK 的夹爪每次以实测开度为基准，最多向前给 2.5 mm 的目标。平移和旋转的控制点在厂家末端挂载点，精确绕指尖旋转还需标定偏置。碰撞检查覆盖已加载的模型，现场障碍物由操作者确认。

上一版 `59a8dbe9` 使用本机原厂标定 URDF，以当前反馈为种子计算选中臂的连续逆解，再由 SDK 查询轨迹首尾和三点碰撞。单个 ARM 原始输入帧超时后只停选中臂。松开肩键及扳机并让双杆和十字键回中，随后重新按住 LB 可以恢复手臂控制。[现场与回放结果](docs/galbot_wheeltec_joy-2026-12-04.html)

#### 独立 SDK 单步操作

在 ARM 场景按 X 或 B 选臂。按住 **LB**，将对应摇杆向一个方向拨过约四成行程后回中。有效点拨会在 LB 持续按住时走完这一步。需要转动末端时先松扳机、让双杆回中，再加按 **RB**，用上表的姿态映射点拨。

| A 键档位 | 每次平移 | 平移速度上限 | 每次旋转 | 旋转速度上限 |
| --- | --- | --- | --- | --- |
| 普通 | 约 20 mm | 60 mm/s | 约 3° | 15°/s |
| 精细 | 约 5 mm | 20 mm/s | 约 0.8° | 5°/s |

摇杆决定方向，档位决定每步距离。长按偏杆只走一步，等手臂停稳后回中再拨。上一动作忙时的点拨会被丢弃。每步从当前实测姿态求解，沿关节的平滑轨迹运动，末端可略带弧线；关节限速、模型碰撞和实测反馈检查会影响哪些姿态能够执行。

松开 LB 或输入失联时请求取消本步并保持该侧手臂的实测位置。夹爪保持最后的合爪目标，正在开爪时冻结实测开度。现场验收需确认左右臂的实际停距和夹持表现。

头部独立启用后，在 ARM 场景中无需选臂：先松开双肩、释放扳机并让双摇杆和十字键回中，再**单独按住 RB**，用十字键左右偏航、上下俯仰；松开 RB 停止并请求保持头部当前位置。该路径使用 `head_pvt_ctrl` 的头部关节组，偏航、俯仰请求上限分别为 0.12、0.08 rad/s。头部运动请求与臂、夹爪开合、底盘、躯干运动请求互斥：操作头部时不能按 LB 或推动摇杆/扳机；发生冲突会撤销头部操作，须释放双肩并回中，再重新取得对应操作资格。LB 与 RB 同按属于机械臂姿态层，不触发头部。仅启用头部时也可通过 Y 进入该场景。

新装机仍须现场验收机械臂、夹爪保持、头部方向和停住后的实际姿态；只读反馈、目标构造和干运行不代表实物动作通过。厂家规划未就绪时保持已验证的旧入口，不将软件请求成功当作实物抓握或制动保证。

当前底盘入口在设备节点消失或读线程失效时撤销使能。若接收器仍在线并冻结了旧值，仅凭设备节点存活和摇杆事件静默无法判断无线是否失联。这样的场景需要验证所用接收器是否在失联时主动归零或撤下输入设备。 [Linux 摇杆设备文档](https://www.kernel.org/doc/html/v5.4/input/joydev/joystick-api.html)

### 开发端打包和传递

在含源码的开发环境使用 **CPython 3.8**（与目标机器主次版本一致）：

```bash
cd /path/to/galbot_wheeltec_joy
python3.8 scripts/build_galbot_runtime.py --version "$(git rev-parse HEAD)" --output /tmp/galbot-base-runtime.tar.gz
sha256sum /tmp/galbot-base-runtime.tar.gz
tar -tzf /tmp/galbot-base-runtime.tar.gz
```

把归档传到目标机器，并通过可信渠道携带开发端输出的 SHA-256；目标机先核对归档摘要，再解压并执行包内 `SHA256SUMS` 校验。版本号、接收器标识和归档位置按实际情况替换。应使用最终验收通过的包，不能用旧包摘要代替新包校验。

### 目标机安装与核对

目标需有 CPython 3.8、`galbot` 用户、`input` 组及与机器匹配的厂家 SDK；使用固定 `/dev/input/by-id/*-event-joystick` 和对应设备名。以下假设包已传到 `/tmp/galbot-base-runtime.tar.gz`，在目标机由维护人员执行。若已有同名 `galbot-joy.service`，先记录其 enabled/active 状态、当前 unit、环境配置及 `/opt/galbot-joy/current` 指向，备份现有文件；安装会切换同名服务。确认安全后停止旧服务，完成后按原运行状态恢复。

```bash
# 对照开发端记录的完整包 SHA-256，再继续。
sha256sum /tmp/galbot-base-runtime.tar.gz
/usr/bin/python3 --version
id galbot
ls -l /dev/input/by-id/

# 版本目录必须是此前不存在的新目录，不覆盖现有版本。
version=REPLACE_WITH_RELEASE_VERSION
release="/opt/galbot-joy/releases/$version"
sudo mkdir -p /opt/galbot-joy/releases
sudo mkdir "$release" && sudo tar -xzf /tmp/galbot-base-runtime.tar.gz -C "$release" && \
  (cd "$release" && sha256sum -c SHA256SUMS)
```

只有校验全部通过才继续。先保存原 enabled/active 状态、unit、配置和原 `current` 指向，再停止旧服务。使用 `systemctl cat galbot-joy.service` 确认是否存在其他位置的 unit 或 drop-in，并一并保存。`/opt/galbot-joy/current` 须是符号链接或不存在；若是实际目录，先由维护人员处理，勿直接覆盖。以下示例把本机已有文件备份到新的时间戳目录；备份路径应记录下来。若任一步失败，停止安装并恢复原状态。

```bash
backup_dir="/var/backups/galbot-joy-$(date +%Y%m%d-%H%M%S)"
sudo mkdir "$backup_dir"
systemctl is-enabled galbot-joy.service | sudo tee "$backup_dir/enabled.txt"
systemctl is-active galbot-joy.service | sudo tee "$backup_dir/active.txt"
readlink /opt/galbot-joy/current | sudo tee "$backup_dir/current.txt"
if [ -f /etc/systemd/system/galbot-joy.service ]; then
  sudo cp -a /etc/systemd/system/galbot-joy.service "$backup_dir/galbot-joy.service"
fi
if [ -f /etc/default/galbot-joy ]; then
  sudo cp -a /etc/default/galbot-joy "$backup_dir/galbot-joy.default"
fi
if systemctl cat galbot-joy.service >/dev/null 2>&1; then
  sudo systemctl stop galbot-joy.service
fi
sudo install -m 0644 "$release/systemd/galbot-joy.service" /etc/systemd/system/galbot-joy.service
sudo install -m 0644 "$release/systemd/galbot-joy.default" /etc/default/galbot-joy
sudoedit /etc/default/galbot-joy
sudo ln -sfn "$release" /opt/galbot-joy/current
sudo systemctl daemon-reload
sudo systemd-analyze verify /etc/systemd/system/galbot-joy.service
```

将 `GALBOT_JOY_DEVICE_PATH` 中的 `REPLACE_ME` 改成本机实际 by-id 标识，核对 `GALBOT_JOY_DEVICE_NAME` 与设备名称；确认 `GALBOT_SDK_DIR=/data/galbot/lib` 对应该机器配套 SDK。`GALBOT_JOY_V_LINEAR`、`GALBOT_JOY_V_ANGULAR` 默认分别为 0.35 m/s、0.20 rad/s，可在允许范围内降低。不要把另一台设备的 by-id 或 SDK 目录直接当作本机事实。

在支持相应功能的更新包中，三个开关相互独立且默认关闭。确认版本及现场条件后，在 `/etc/default/galbot-joy` 按实际需要设置；以下示例保持全部关闭：

```bash
GALBOT_JOY_TORSO_ENABLED=0
GALBOT_JOY_ARM_BACKEND=disabled
GALBOT_JOY_HEAD_ENABLED=0
GALBOT_JOY_V_WAIST=0.10
GALBOT_JOY_V_TORSO=0.01
```

躯干和头部开关仅接受 `0` 或 `1`，要启用时分别改为 `1`；机械臂后端仅接受 `disabled` 或 `ik_pvt`，后者开启单臂及夹爪，夹爪 `GALBOT_JOY_GRIPPER_EFFORT` 最大为 5。可单独启用头部而保持机械臂 `disabled`。腰部与升降请求速度单位分别为 rad/s 和 m/s，可在允许范围内降低。修改配置后重启服务才生效；升级或回退时检查实际包版本和保留的环境文件，未验证的执行器保持关闭。

确认现场安全、接收器配对，松开 LB、RB 并将左右摇杆回中后，按原服务状态启动；需开机自启时启用：

```bash
sudo systemctl enable galbot-joy.service
sudo systemctl start galbot-joy.service
systemctl status galbot-joy.service
journalctl -u galbot-joy.service -n 100 --no-pager
journalctl -u galbot-joy.service -f
```

检查日志中的 SDK 就绪、接收器连接和输入就绪；没有接收器时服务持续等待。重新连接后两组分别重新松肩并回中。无 SDK 干运行前需临时停真实入口。下面示例用于支持躯干、双臂和头部的更新包，将路径替换为本机实际 by-id；命令以 `galbot` 用户及 `input` 组运行，并在退出时恢复原先运行的服务：

```bash
(
  was_active=0
  if systemctl is-active --quiet galbot-joy.service; then was_active=1; fi
  restore_service() {
    if [ "$was_active" -eq 1 ]; then
      sudo systemctl start galbot-joy.service || echo '服务恢复失败，请检查服务状态' >&2
    fi
  }
  trap restore_service EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  if [ "$was_active" -eq 1 ]; then sudo systemctl stop galbot-joy.service || exit 1; fi
  sudo -u galbot -g input env \
    GALBOT_JOY_DEVICE_PATH=/dev/input/by-id/REPLACE_WITH_ACTUAL_EVENT_JOYSTICK \
    GALBOT_JOY_DEVICE_NAME="Microsoft X-Box360 pad" \
    GALBOT_JOY_TORSO_ENABLED=1 GALBOT_JOY_V_WAIST=0.10 GALBOT_JOY_V_TORSO=0.01 \
    GALBOT_JOY_ARM_BACKEND=ik_pvt GALBOT_JOY_HEAD_ENABLED=1 \
    /usr/bin/python3 -E -s -B -u /opt/galbot-joy/current/lib/galbot_base_runtime.pyc --dry-run
)
```

干运行显示底盘、躯干、机械臂、夹爪和头部的请求，不加载 SDK、不驱动实物。示例仅用于检查输入映射；可将相应开关设为关闭，分别验证各功能及冲突、松肩输出。确认服务恢复原状态；若终端或主机异常中断使清理未执行，手动检查并在原先运行时执行 `sudo systemctl start galbot-joy.service`。干运行不能验证实际运动、停车或制动。

需要回退时先 `sudo systemctl stop galbot-joy.service`，将 `current` 恢复到已记录的旧版本指向，恢复备份的旧 unit 和环境配置，执行 `sudo systemctl daemon-reload`；按安装前的 enabled/active 状态恢复并检查日志。回退后以旧包和旧配置的实际能力为准；旧包不因保留新环境变量而新增躯干、机械臂或头部功能。若安装前没有服务，停用新服务并保留包供排查。手动 `stop` 不会自动恢复，须明确 `start`。实际底盘运动、断联停车和制动距离必须在现场验收，SDK 或系统卡死及断电时软件无法保证物理停车。

## ROS 源码开发与调试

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
