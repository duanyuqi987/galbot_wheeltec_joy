# 双臂末端遥控共享契约（2026-12-02）

> 当前实现与状态（2026-12-03）：本文件下方保留 12 月 2 日共享契约和当时的探索记录；其中全身 WBC、末端任务接口及路线待选的文字属于历史探索，不代表当前实现或验收结论。当前采用下述“实际路线与验收状态”。

## 实际路线与验收状态（2026-12-03 09:34:54）

- 选中臂控制采用厂家 `GalbotMotion.inverse_kinematics_by_state`，输入新鲜完整的 21 关节 `RobotStates`，规划基座使用局部 `base_link` 相对 identity；开启碰撞检查且不直接执行。候选经 FK、初始/中间/目标三点模型碰撞检查以及单步关节变化不超过 0.02 rad 后，仅发送选中臂 7 关节 PVT；单次目标步长不超过 2 mm / 0.5°。不依赖未启用的全身 WBC 控制。
- 控制点是厂家左右 `arm_end_effector_mount_link`，并非已标定的夹指中心；旋转中心精度需要真实工具 TCP 偏置标定。模型碰撞仅覆盖已加载机器人和地面，不是实时环境避障。
- 输入断流时所有请求为零且 `enabled=false`，选臂显示保留；输入恢复须松键、摇杆回中后重新使能，新接收器才清选臂。
- root 汇报：SDK 1.10 / G1 v2.2 原生只读 IK、FK、三点碰撞及双臂目标构造通过，未调用执行器。首次零位移持姿尝试中 native IK 两次返回 `FAULT`，均被安全拒绝，未发送控制器管理或目标；现场持姿尚未验收。
- root 汇报：独立审查 `78640e0` 与 `f42a7b0` 通过；合并后 Windows unittest 92 项中 89 通过、3 项 Linux 专属跳过；Foxy 域 96 无 SDK 干运行 64 场景、496 消息通过（`ROS_SMOKE_EXIT=0`）。目标机 `9550` 版 91 项与 CTest 3/3 通过，最终 `78640e0` 版仍待目标机重建与完整回归。
- 2026-12-03 09:33，正式服务仍为旧 `waist-20261202`，active/enabled，接收器重新出现；双臂新版本未部署。最终构建、现场持姿、完整真实接收器入口及发布后的 active/SDKready/参数核验均不能凭以上证据代替。

用户已确认完整6DoF方案并授权自主实现、测试、部署、自启与SSH推送；常规取舍不再反复询问。

## 架构与文件所有权
- 输入worker独占 msg/GalbotTeleopCommand.msg、include/wheeltec_joy/galbot_teleop_safety.hpp、src/galbot_joy_control.cpp、src/galbot_joy_device_guard.py、launch/galbot_joy.launch.py、CMakeLists.txt、package.xml、test/*、tests/test_galbot_joy_device_guard.py、scripts/run_galbot_joy_service.sh、systemd/galbot-joy.default。
- 后端worker独占 src/galbot_base_bridge.py、src/galbot_arm_control.py、src/galbot_teleop_protocol.py、tests/test_galbot_base_bridge.py、tests/test_galbot_arm_control.py、tests/test_galbot_teleop_protocol.py。尽量保持现有torso模块，确需改动先通知root。
- root维护计划、验收门槛、每日HTML/readme、问题台账和README，合并、真实主机核对、部署与推送。双方不改他方文件；共同边界变化先发消息冻结。

## ROS消息冻结
新topic /galbot_joy/control，type wheeltec_joy/msg/GalbotTeleopCommand，取代bridge原私有Twist输入。dryrun remap /galbot_joy_dry_run/control。SDKready仍Bool原topic。C++状态另发std_msgs/String /galbot_joy/status（JSON或固定人读格式），仅状态改变时输出中文日志。
```
uint8 MODE_BASE=0
uint8 MODE_ARM=1
uint8 ARM_NONE=0
uint8 ARM_LEFT=1
uint8 ARM_RIGHT=2
std_msgs/Header header
uint64 epoch
uint8 mode
uint8 arm
bool enabled
bool rotation_mode
bool precision
float64 base_linear
float64 base_yaw
float64 waist_rate
float64 torso_rate
geometry_msgs/Twist arm_velocity
float64 gripper_rate
```
- arm_velocity.linear xyz为机器人基座定义前/左/上，angular xyz分别为末端局部roll/pitch/yaw请求；实际工具轴由主机模型核对；gripper_rate正开负合（米/秒）。硬速度：body原值.35/.30/.20/.02；arm平移各轴和范数<=.02m/s，角速度范数<=5deg/s；gripper<=.01m/s。fine平移.005、旋转1deg/s、gripper.005。
- BASE: arm=NONE，rotation_mode=false，全部arm/grip=0；enabled为合法body使能且有活动请求时true（零时可false），body原双肩独立行为保留。
- ARM: body四分量恒0；arm NONE时enabled=false所有速度0；enabled=false时arm/grip全0；LB使能后即使全0可enabled=true。平移层角速度0；姿态层线速度0。非法/非有限/过限/组合不一致帧须停止并拒绝。
- epoch在source重连/全局reset/LB松开或LB释放代次变化/模式与选臂变化/RB姿态层变化时单调增加，严禁计数回退。backend据此停止此前活动目标、丢弃旧参考并重新从真实反馈起点建立局部目标；任何动作仅当前有效frame授权。
- header.stamp保留最近有效Joy的原采样时间，不用发布timer更新时间戳；DDS寿命100ms、Joy总期限300ms。backend父进程据source age减去已耗时，不能靠转发续期；SDK IPC仍monotonic<=300ms，新握手含arms协议版本，旧横移/腰部协议不能混用。

## 输入行为冻结
- Y=3按下沿切BASE/ARM，X=2选左/再次锁定取消选择，B=1选右/再次锁定取消选择，A=0切普通/精细。只有双肩松、双杆回中、LT/RT释放才接受这些切换，消费掉非法沿，不能松肩后自动补切。进入ARM默认无选择并普通低速；可选默认precision=true请先通知root保持统一。
- BASE现有LB左杆前后/底盘yaw，RB右杆上下高度/左右腰部，速限保留；Y切换前后动作必须为零。
- ARM: LB+左杆(UD X,LR Y)与右杆UD Z；LB+RB时左杆UD pitch、LR yaw，右杆LR roll，平移为0。无关右杆轴不发令。姿态层切换先归零，摇杆回中后可在LB仍按下时重新操作；不把未回中的平移轴突然重解释为旋转。
- LT axis2/RT axis5（已观测释放值+1）归一为压力(1-axis)/2；LB+LT开、LB+RT合；双触发同时按则grip0；松LB保持而非松爪。
- guard在原LB/RB释放代次外保留A/B/X/Y按下代次，版本化frame_id可定为 galbot_joy_v2/<receiver>/<lb_release>/<rb_release>/<a_press>/<b_press>/<x_press>/<y_press>。不漏同批短按/释放；计数跳跃/倒退或非法frame fail-closed。旧无frame SDL仅允许干运行，真实入口仍固定by-id。

## 后端安全与验收最低门槛
- 既有SDK独立进程、无SDK干运行、锁/本机域/USB无限等待/看门狗保留。首次初始化不发arm/torso/base/grip命令。
- ARM开始时先停止本模块body/torso，模式/选臂/epoch/RB切换时先停旧目标；只控制选中一臂，另一臂与base/torso约束必须在真实WBC配置里落实，不可仅假设全身IK不动它们。
- 末端按实际TCP最新TF及时间戳建立小步position/quaternion目标，使用厂家IK/末端控制。有限前瞻、不积累未执行目标；纯平移保持姿态、纯姿态保持位置；关节限位/反馈过时/异常状态拒绝。
- 已核对SDK set_end_effector_command(poses,frames,references)，7值[m,xyzw]，reference默认world必须显式或转换，clear_end_effector_command(hold=True)才保持，默认false会回参考姿态。clear接口可能作用全部末端任务，必须避免误清他方轨迹，真实ownership/独立控制由root核对后补证据。
- gripper set_gripper_command(width_m,velocity_mps,effort,is_blocking=False)与get_gripper_state；宽度范围按真实模型（SDK G1通用0..0.12不视为实装验证）；不回零、不自动张爪，最后抓握命令保持，开合需小步限幅及反馈时效；关断不丢物。命令阻塞不能让base保持非零。
- MIN测试：全部键/轴/双臂/方向/模式/precision/释放和快速沿；原body回归；进程队列零和epoch屏障/ready/过期/模式不一致/NaN；SDK镜像/TF/quaternion/限位/目标滞后/独立持姿和grasp；动作前后清理失败仍分别尝试；无SDK dryrun和SDK只读原生探针；目标Foxy构建/全Linux测试/隔离ROS集成/完整真实接收器干运行；独立审查后root部署并核验enabled/active/SDKready/新参数，失败完整回退。
- 不擅自启动/停止真机服务，不向真机发非零运动或控制器管理命令。真实接口/配置疑点报告root；root继续核查，常规问题自主判断，不借此反问用户。
## 已采纳的输入/后端澄清（19:38）
- BASE同模式epoch变化保留原双肩独立四分量；仅跨mode与ARM epoch要求新鲜全零资格帧。
- guard v2末字段追加eligible_mask 0..15，A/B/X/Y对应位表示该键最新按下瞬间是否肩键/杆/扳机全中立；即使非法仍计数和消费。C++另查当前中立且只有一条新沿。面键初始INIT不产生沿。
- header0或过期header的全零disabled是取消/待命keepalive，只证明进程间transport活跃、不能给输入授权或延长采样期限，无USB时可无限待命。
- A/X/B只在ARM生效，Y两模式切换；进入ARM默认无选择、普通低速。LT/RT压力死区0.05，SDL无代次仅dryrun接受空或精确joy来源。
- 已核对SDK G1硬件2.2，双臂各7joint。全身WBC状态当前为空；厂商配置using_wbc=false且leg/waist非固定，不直接假定全身接口可用。优先核对独立左右PvtPose控制器或厂商GalbotMotion仅查询IK+单臂PVT，最终硬件路线需只读预检/原生结构及无位移验收明确。