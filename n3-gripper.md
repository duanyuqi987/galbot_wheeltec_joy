# N3 夹爪上层算法接入手册


## 1. 接口总览

| 项目 | 定义 |
|---|---|
| Action 名称 | `/gripper/gripper_cmd` |
| Action 类型 | `control_msgs/action/GripperCommand` |
| Action Server 节点 | `/gripper/z_efg_c65_gripper` |
| 动态速度参数 | `default_speed_mmps` |
| JointState | `/gripper/joint_states` |
| Diagnostics | `/gripper/diagnostics` |

平台应由部署系统长期维护。上层算法启动后等待上述 Action 和参数服务可用，不得自行启动第二个 Action Server。

## 2. Goal 参数

```text
control_msgs/action/GripperCommand

command.position
command.max_effort
```

| 参数 | 单位 | 有效范围 | 含义 |
|---|---:|---:|---|
| `position` | m | `0.000..0.065` | 安装结构的目标绝对开口 |
| `max_effort` | N | `0` 或 `60..300` | 名义最大夹持力 |

坐标方向固定为：

- `position` 增大：夹爪张开；
- `position` 减小：夹爪闭合；
- `position=0.000`：完全闭合；
- `position=0.065`：完全张开。

内部协议换算由服务端完成：

```text
protocol_mm = 65 - position_m * 1000
```

`max_effort=0` 表示使用默认 `180 N / 0.3 A`，不表示零力。当前力值由电机电流按产品手册名义关系换算，尚未经过外部测力标定，不适用于精密力控。

## 3. 速度参数

标准 `GripperCommand` 没有速度字段。上层通过 Action Server 节点的动态参数设置下一目标速度：

| 参数 | 类型 | 范围 | 默认值 |
|---|---|---:|---:|
| `default_speed_mmps` | `double` | `1..100 mm/s` | `5 mm/s` |

使用规则：

1. 等待 `/gripper/z_efg_c65_gripper` 参数服务可用；
2. 设置 `default_speed_mmps`；
3. 等待响应并确认 `successful=true`；
4. 再发送 Action Goal；
5. Goal 执行期间不得改速，服务端会拒绝修改。

不需要改变速度时可复用当前值，不必在每个 Goal 前重复设置。

## 4. 正式调用流程

1. 算法进程启动时创建一次长期存在的 Action Client 和参数 Client；
2. 等待 Action Server 和参数服务，建议等待上限 `5 s`；
3. 校验速度、开口和夹持力均为有限值且在有效范围内；
4. 如需改速，设置动态参数并确认成功；
5. 发送一个绝对开口 Goal，处理 accepted 或 rejected；
6. 持续处理 Feedback；
7. 根据 Action 状态和 Result 判定完成结果；
8. 当前 Goal 未结束前不得发送下一个 Goal；
9. 算法退出时取消自身未完成 Goal，但不停止平台 Action Server。

## 5. C++ 核心示例

```cpp
#include <chrono>
#include <memory>

#include "control_msgs/action/gripper_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter_client.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;
using Action = control_msgs::action::GripperCommand;

auto action_client = rclcpp_action::create_client<Action>(
  node, "/gripper/gripper_cmd");
auto parameter_client = std::make_shared<rclcpp::AsyncParametersClient>(
  node, "/gripper/z_efg_c65_gripper");

if (!parameter_client->wait_for_service(5s) ||
    !action_client->wait_for_action_server(5s)) {
  throw std::runtime_error("gripper interface unavailable");
}

auto speed_future = parameter_client->set_parameters({
  rclcpp::Parameter("default_speed_mmps", 5.0)
});

// spin_until_future_complete 后必须检查每项结果的 successful 字段。

Action::Goal goal;
goal.command.position = 0.001;   // 结构绝对开口 1 mm
goal.command.max_effort = 60.0;  // 名义最大夹持力 60 N

auto options = rclcpp_action::Client<Action>::SendGoalOptions();
options.feedback_callback = feedback_callback;
options.result_callback = result_callback;
action_client->async_send_goal(goal, options);
```

设置速度失败时不得继续发送 Goal。生产代码还必须处理 Goal Response、超时和 Cancel Response。

## 6. Feedback 与 Result

Feedback 和 Result 使用相同字段：

```text
float64 position
float64 effort
bool stalled
bool reached_goal
```

| 字段 | 含义 |
|---|---|
| `position` | 当前实际开口，单位 m |
| `effort` | 根据电机电流换算的名义夹持力，单位 N |
| `stalled` | 闭合过程中检测到夹持物体 |
| `reached_goal` | 进入位置容差且设备到位 |

当前位置容差为 `0.0003 m`。

| Action/Result | 上层处理 |
|---|---|
| `SUCCEEDED && reached_goal` | 目标开口到位 |
| `SUCCEEDED && stalled` | 闭合时夹到物体，按任务判断夹持成功 |
| `REJECTED` | 读取 Diagnostics，禁止无条件重试 |
| `ABORTED` | 停止后续夹爪动作并上报故障 |
| `CANCELED` | 已停止在当前位置 |

## 7. 连续状态

### `/gripper/joint_states`

类型：`sensor_msgs/msg/JointState`

```text
name[0]      = gripper_width
position[0]  = actual_width_m
velocity[0]  = actual_velocity_mps
effort[0]    = estimated_effort_n
header.stamp = feedback timestamp
```

### `/gripper/diagnostics`

类型：`diagnostic_msgs/msg/DiagnosticArray`

| 字段 | 正常值或含义 |
|---|---|
| `init_state` | `5` 表示初始化完成 |
| `grip_state` | `0` 到位，`1` 运动，`2` 夹到物体，`3` 故障 |
| `moving` | 当前是否运动 |
| `object_detected` | 是否处于夹持物体状态 |
| `fault_code` | `0` 正常；串口异常可能为 `serial_io` |
| `actual_width_m` | 当前实际开口 |
| `actual_velocity_mps` | 当前实际开口速度 |
| `actual_effort_n` | 当前名义估算夹持力 |
| `command_speed_mmps` | 当前配置的命令速度 |

故障判断必须同时检查诊断级别、`init_state`、`grip_state` 和 `fault_code`，不能只检查单个字段。

## 8. Goal 接收条件

服务端仅在以下条件全部满足时接收 Goal：

1. `position` 和 `max_effort` 是有限值且范围有效；
2. 设备已完成初始化；
3. 设备静止，或正在夹持物体且新目标为张开释放；
4. 当前没有其他 Goal 正在执行。

同一时刻最多允许一个未完成 Goal。上层不得周期性重复发送相同目标。

## 9. 异常处理

| 异常 | 上层要求 |
|---|---|
| Action 或参数服务不可用 | 上报平台不可用，不启动第二个 Server |
| 动态速度设置被拒绝 | 不发送 Goal，记录拒绝原因 |
| Goal 被拒绝 | 读取 Diagnostics，修正状态或参数后由任务层决定是否重试 |
| 串口、CRC 或目标超时导致 Abort | 停止当前任务后续夹爪动作并上报 |
| `grip_state=2` | 闭合时按夹到物体处理，不当作位置到位 |
| `grip_state=3` 或诊断 ERROR | 禁止继续发送目标，等待平台恢复 |

取消 Goal 后必须等待 `CANCELED` 结果，不能立即假定设备已经停止。

## 10. 联调命令

仓库提供上层 C++ 验收客户端：

```bash
ros2 run n3_gripper_algorithm_examples n3_gripper_sequence_client \
  --ros-args \
  -p widths_mm:="[0.0,1.0,0.0]" \
  -p max_effort_n:=60.0 \
  -p speed_mmps:=1.0 \
  -p settle_s:=0.5
```

该程序仅用于接口联调。生产算法应在自身进程中持久创建 Client，并按任务发送单个 Goal。

如果上层需要直接将该程序作为子进程运行，参见
[`n3-gripper-subprocess.md`](n3-gripper-subprocess.md)。

## 11. 上层禁止事项

- 不直接访问 `/dev/ttyS0`；
- 不调用 `n3gripper`、CuteCom 或底层 Modbus 工具；
- 不启动或停止平台 Action Server；
- 不绕过 Action 直接写设备目标；
- 不在 Goal 执行中修改速度；
- 不对 Reject、Abort 或故障状态进行无限自动重试。
