# ROS2 Xbox 手柄按键映射说明

## 查看 Joy 消息格式

```bash
ros2 interface show sensor_msgs/msg/Joy
```

## Joy 消息说明

### axes（模拟量）

默认共有 8 个模拟量通道：

| Index | 功能 | 范围 |
|:---:|---|:---:|
|0|左摇杆 X（左+1，右-1）|-1～1|
|1|左摇杆 Y（上+1，下-1）|-1～1|
|2|LT|-1～1|
|3|右摇杆 X（左+1，右-1）|-1～1|
|4|右摇杆 Y（上+1，下-1）|-1～1|
|5|RT|-1～1|
|6|十字键 X（左+1，右-1）|-1或1|
|7|十字键 Y（上+1，下-1）|-1或1|

默认静止值：

```text
[-0.0, -0.0, 1.0, -0.0, -0.0, 1.0, 0.0, 0.0]
```

### buttons（数字量）

默认共有 11 个数字按键：

| Index | 按键 |
|:---:|---|
|0|A|
|1|B|
|2|X|
|3|Y|
|4|LB|
|5|RB|
|6|View（左小圆）|
|7|Menu（右小圆）|
|8|Home（中央大按键）|
|9|LS（左摇杆按下）|
|10|RS（右摇杆按下）|

默认值：

```text
[0,0,0,0,0,0,0,0,0,0,0]
```

按下对应位置变为 1。

> Home 键下方两个圆角矩形键默认无映射。

---


# 手柄映射方案

1. LT负责左夹爪闭合默认张开，按下闭合模拟量对应位置，RT右夹爪同
2. LB单击（上升沿）切换为左手模式（只控制左臂，右臂锁住）LR右手模式，同时按下（下降沿检测）切换双手模式（默认模式）模式切换提示音
3. 左摇杆Y轴前后运动模拟量对应线速度，X轴旋转运动模拟量对应角速度，按键松开 → 速度平滑回零
4. A键单击code1,B建单击code2（控制用模式）
5. 十字键上下控制机械臂末端Z轴速度渐增，按键松开 → 速度平滑回零，左右控制双臂开合
6. 右摇杆Y轴对应机械臂Y轴模拟量对应速度，X轴同
7. 模拟量对应速度系数可通过参数调整
8. 单独Home按键使能按键行为,带提示音

---

# 手柄遥控节点 `joy_remote` 使用说明

## 一、节点概述

`joy_remote`（源码 [src/joy_remote.cpp](src/joy_remote.cpp)）是本包新增的 Xbox 手柄遥控节点，替代原来的键盘遥控 `keyboard_remote.py`。它订阅 `joy_node` 的 `/joy` 话题，将按键/摇杆映射为控制变量：

```
joy_node(/joy) ──订阅──> joy_remote ──写共享内存 rob_ref_data_shm──> 控制层(运动执行)
                            ├──Action──> 夹爪 /gripper/gripper_cmd
                            └──Service──> 语音 /preset_voice_play
```

- 底盘/机械臂指令写入共享内存 `rob_ref_data_shm`（协议见 [src/information_center.py](src/information_center.py) 的 `Rob_Ref_Data`，296 字节）。
- 夹爪通过 `control_msgs/action/GripperCommand` 控制（详见 [n3-gripper.md](n3-gripper.md)）。
- 语音提示调用 `preset_voice` 包的 `/preset_voice_play` 服务。

## 二、运行方式

依赖：`joy` 包（提供 `joy_node`）、`preset_voice` 包（语音）、系统安装 `mpg123`。

```bash
# 终端 1：语音（声卡号按实际，aplay -l 查看；不传 audio_device 用默认声卡）
ros2 launch preset_voice preset_voice.launch.py audio_device:="hw:2,0"

# 终端 2：手柄遥控（joy_node + joy_remote）
ros2 launch wheeltec_joy joy_remote.launch.py
```

也可以分别 `ros2 run`（直接运行时 stdout 是 TTY，面板同样原地刷新）：

```bash
ros2 run joy joy_node
ros2 run wheeltec_joy joy_remote
```

启动后终端顶部会原地刷新一块状态面板，显示当前 `Enable / Mode / code / s / ds / phi / dphi / 左右手位置 / 右夹爪目标`。

## 三、按键 → 控制变量映射对照表

| 手柄输入 | Joy 源 | 目标 | 语义 |
|---|---|---|---|
| 左摇杆 Y | axes[1] | `ds` | 线速度，系数可调，松开平滑回零 |
| 左摇杆 X | axes[0] | `dphi` | 角速度，系数可调，松开平滑回零 |
| 右摇杆 X | axes[3] | 手 x 速度→积分进位置 | 机械臂末端 x，受当前模式约束 |
| 右摇杆 Y | axes[4] | 手 y 速度→积分进位置 | 机械臂末端 y，受当前模式约束 |
| 十字键 上/下 | axes[7] | 手 z 速度（渐增，松开回零） | 机械臂末端 z |
| 十字键 左/右 | axes[6] | 双臂开合（width） | 左右手 z 向间距（仅双手模式）|
| LT | axes[2] | 预留 | 左夹爪未接入，暂不动作 |
| RT | axes[5] | 右夹爪 Action `position` | 默认张开，按下闭合（模拟量）|
| LB | buttons[4] | mode=left + `remote_03` | 单击切左手模式 |
| RB | buttons[5] | mode=right + `remote_04` | 单击切右手模式 |
| LB+RB | buttons[4]&[5] | mode=both + `remote_05` | 依次按下切双手模式 |
| A | buttons[0] | `code = code1` | 单击 |
| B | buttons[1] | `code = code2` | 单击 |
| Home | buttons[8] | enable 翻转 + `remote_01/02` | 单击开/关遥控 |

> 说明：`ds/dphi` 与积分后的 `s/phi` **都写入**共享内存（沿用原键盘遥控行为），控制层按需读取。

## 四、模式切换规则（含注意事项）

- **左手模式**：单独单击 LB（按下再松开）→ 只控制左臂，右臂锁住。
- **右手模式**：单独单击 RB → 只控制右臂，左臂锁住。
- **双手模式**（默认）：**依次按下 LB、RB**（或先 RB 后 LB）即可切换。

> ⚠️ **注意事项**：切换双手模式时请**依次按下** LB、RB（不要两个键同时按下）。按住双手后松开其中一个，仍保持双手模式，不会退回单臂。

实现采用"单臂松手判定 + 双手按下判定"，并带 solo 保护，避免组合按键误触发单臂切换（详见 [src/joy_remote.cpp](src/joy_remote.cpp) 的 `handle_mode()`）。

## 五、参数说明

参数既可在 [launch/joy_remote.launch.py](launch/joy_remote.launch.py) 中改，也可 `ros2 run` 时用 `-p` 覆盖，例如：

```bash
ros2 run wheeltec_joy joy_remote --ros-args -p v_linear:=0.5 -p code1:=1600
```

> 参数是**启动时读取一次**的静态参数：节点未注册参数变更回调，运行时 `ros2 param set` 只会改参数服务器里的值，**不会**改变正在运行节点的行为。要改参数请在 launch 文件或 `-p` 里设置后重启。

### 轴/键索引（一般无需改）

| 参数 | 默认 | 含义 |
|---|---|---|
| `axis_linear` | 1 | 线速度轴（左摇杆 Y）|
| `axis_angular` | 0 | 角速度轴（左摇杆 X）|
| `axis_arm_x` | 3 | 臂 x 轴（右摇杆 X）|
| `axis_arm_y` | 4 | 臂 y 轴（右摇杆 Y）|
| `axis_dpad_x` | 6 | 十字键 X（开合）|
| `axis_dpad_y` | 7 | 十字键 Y（臂 z）|
| `axis_trigger_rt` | 5 | RT（右夹爪）|
| `axis_trigger_lt` | 2 | LT（预留）|
| `button_lb/rb/a/b/home` | 4/5/0/1/8 | 各功能键索引 |

### 速度系数

| 参数 | 默认 | 含义 |
|---|---|---|
| `v_linear` | 0.3 | 最大线速度 m/s（左摇杆打满）|
| `v_angular` | 0.5 | 最大角速度 rad/s |
| `arm_x_rate` / `arm_y_rate` | 0.03 | 臂 x/y 速度 m/s（右摇杆打满）|
| `arm_z_max` | 0.03 | 臂 z 最大速度 m/s（十字键上下）|
| `arm_z_ramp` | 0.06 | 臂 z 渐增/回零速率 m/s² |
| `width_rate` | 0.03 | 双臂开合速率 m/s |
| `ds_accel` / `dphi_accel` | 0.3 / 0.8 | 底盘速度平滑加减速率 |
| `stick_deadband` | 0.05 | 摇杆死区 |
| `dpad_deadband` | 0.5 | 十字键判定阈值 |

### 控制码 / 手部限幅

| 参数 | 默认 | 含义 |
|---|---|---|
| `code1` / `code2` | 1500 / 2500 | A/B 键对应控制码 |
| `box_x_min/max` | 0.4 / 1.0 | 手目标 x 限幅 |
| `box_y_min/max` | 0.7 / 1.3 | 手目标 y 限幅 |
| `box_z_min/max` | -0.3 / 0.3 | 手目标 z 限幅 |
| `width_min/max` | 0.1 / 1.0 | 双臂间距限幅 |
| `hand_init_x/y/z` | 0.5 / 0.9 / 0.0 | 手初始位置 |
| `width_init` | 0.2 | 双臂初始间距 |

### 夹爪

| 参数 | 默认 | 含义 |
|---|---|---|
| `gripper_action_name` | `/gripper/gripper_cmd` | 右夹爪 Action 名 |
| `gripper_param_node` | `/gripper/z_efg_c65_gripper` | 夹爪参数服务节点 |
| `gripper_speed_mmps` | 5.0 | 夹爪速度 mm/s（启动时设置一次）|
| `gripper_open` / `gripper_close` | 0.065 / 0.0 | 张开/闭合开口 m |
| `gripper_effort` | 60.0 | 名义最大夹持力 N |
| `gripper_deadband` | 0.001 | 目标变化死区 m，避免重复发 Goal |

### 其它

| 参数 | 默认 | 含义 |
|---|---|---|
| `control_hz` | 100.0 | 写共享内存频率 |
| `display_hz` | 10.0 | 面板刷新频率 |
| `enable_on_start` | true | 启动后是否默认使能 |
| `use_ansi_panel` | true | 是否启用原地刷新面板（false 则只用日志）|

## 六、语音提示

| 操作 | 语音 key | 内容 |
|---|---|---|
| Home 开启 | `remote_01` | 遥控开启 |
| Home 关闭 | `remote_02` | 遥控关闭 |
| 切左手模式 | `remote_03` | 左手模式 |
| 切右手模式 | `remote_04` | 右手模式 |
| 切双手模式 | `remote_05` | 双手模式 |

语音文件在 `preset_voice` 包的 `voices/` 目录，由该包的 `/preset_voice_play` 服务播放。

## 七、共享内存协议（简述）

- 名称：`rob_ref_data_shm`（落在 `/dev/shm/rob_ref_data_shm`），共 296 字节。
- 结构体 `Rob_Ref_Data` 定义见 [src/information_center.py](src/information_center.py)，C++ 侧在 [src/joy_remote.cpp](src/joy_remote.cpp) 中严格对齐（`static_assert` 锁死 296 字节）。
- **无需先运行任何脚本创建共享内存**：节点与控制层谁先启动谁创建，另一方自动连接。
- 协议尺寸变更时，需停进程后清理残留：`rm -f /dev/shm/rob_ref_data_shm`。

## 八、夹爪控制

- 目前**仅右夹爪**接入（RT 控制），左夹爪（LT）预留未启用。
- 夹爪走 `/gripper/gripper_cmd`（`control_msgs/action/GripperCommand`），调用规则见 [n3-gripper.md](n3-gripper.md)。
- 节点启动后等待夹爪 Action/参数服务，设置一次 `default_speed_mmps`；速度设置失败则不发送夹爪 Goal。
- 未接夹爪时不影响其它功能：面板中夹爪目标仍随 RT 变化，只是不发送 Goal，日志会周期提示"等待夹爪服务"。

## 九、常见问题

- **面板不是原地刷新、而是一直刷日志？** `ros2 launch` 会把 stdout 用管道转发，节点会自动改往控制终端 `/dev/tty` 写面板；若仍不行，确认是交互式终端运行，或临时设 `use_ansi_panel:=false` 看日志。
- **Home 关闭后手柄没反应？** 这是预期行为：关闭后除 Home 外所有按键失效，再按 Home 重新开启。
- **切双手模式没反应？** 请依次按 LB、RB，不要同时按下。
