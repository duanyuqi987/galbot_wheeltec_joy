# 双臂末端遥控实施计划

用户于2026-12-02确认设计并授权自主取舍、测试、实机部署、继续自启和SSH推送。共享接口以 ../specs/2026-12-02-dual-arm-teleop-design.md 为准。目标是手柄对选中单臂的三轴平移/三轴旋转与端具控制，保留现有底盘和躯干；不将模拟/源码推断写成实物通过。

技术栈：C++14/rclcpp、Foxy同包rosidl自定义消息、Python3.8/rclpy、独立SDK1.10进程/Unix seqpacket、系统systemd、厂家单臂运动控制器。

- [ ] 输入worker：新msg/GalbotTeleopCommand.msg；新galbot_teleop_safety.hpp包装原body safety；Y/A/X/B事件、资格mask、LB/RB代次、epoch和中立重使能。先构造故障用例再实现，C++14严格告警+NDEBUG与实际wire字段验收；guard纯逻辑与Linux poll/pipe回归。
- [ ] 后端worker：版本化galbot_teleop_protocol.py，fresh source时间与transport heartbeat分离，idle不能授权；IPC批次停止屏障、BASE独立通道、ARM epoch资格与严格字段/速度检查。修改bridge使ROS只接新自定义命令、保留SDKready/隔离/无SDK dryrun/有序清理。运行Python全部测试并复现旧ready拒绝与过期不续期。
- [ ] root核实SDK：确认真实G1版本、TCP/基座TF/关节反馈、端具状态、单臂IK与控制器。现有全身WBC未启用，严禁用默认全身末端API假设body不动。独立PvtPose或厂商IK查询+单臂PVT须有原生结构与零位移验收；只读IK查询不能直接执行运动。任何碰撞模型异常要查明并记录，不为通过测试静默关闭保护。
- [ ] 后端worker接真实adapter：选中单臂以真实新鲜姿态起点做有限前瞻，保持非操作维度、限位/速度/工作空间检查；管理前停止本模块body；松键/断联/模式变化只清自身选中臂轨迹并持姿，夹持状态保持；失败分别尝试清理，不调用全身stop/回零/松爪。纯数学、fake SDK、原生对象回读和失败注入测试覆盖两臂。
- [ ] root与独立reviewer：每个关键提交复审，发现协议、队列、模式、硬限或停止问题先修复；合并到本地集成树后再跑完整C++/Python回归。
- [ ] root目标验收：SSH上传已核对LF和SHA的完整发布包，新隔离目录colcon构建（rosidl/Python必须可导入），ctest -R '^galbot_' --output-on-failure；隔离域自定义ROS消息验全部模式、两臂、释放、触发器、同时方向、过期/NaN/队列，并用真实by-id接收器固定dry_run完成完整入口检查。无USB时验证后台无限等候，SDK预热不触动执行器。
- [ ] root原生零位移验证：在已明确且本模块独占范围内验证单臂控制器的当前位置目标/停止持姿；若现场条件允许再做有限动态输入，客观记录已有物体抓握、实际制动及碰撞等尚未验证的范围。不要用返回SUCCESS替代实际状态观察。
- [ ] root发布：完整备份config/helper/unit，原子切到新workspace，默认保持BASE、ARM无选臂；自启enabled/active/SDKready与正确参数、实际输入字段同时确认。健康失败回退整个旧入口并恢复运行，不能遗留手动stop。交付后不因可选测试停止正式服务。
- [ ] root收尾：更新README、当天HTML与readme、月度问题台账、docs/acceptance-checks.md；无凭据/产物/原始现场日志入库；中文commit，git push origin main（SSH remote），核对ls-remote/本地HEAD及干净工作树。

每个阶段都保留可验证证据。测试依赖Linux/SDK时在目标主机完成，Windows跳过不能计为通过。新增验收加严项由root裁决后沉淀。

## 当前进度与证据（2026-12-03 09:34:54）

以下为 root 汇总，保留上面的原计划作为历史任务清单；勾选状态不得视为已自动满足。

- 输入、后端和操作说明已在 `fc248a4` 合并。独立审查 `78640e0`、`f42a7b0` 通过。当前实现选择碰撞检查 IK 查询加选中单臂 7 关节 PVT，不使用全身 WBC 末端任务执行；详细安全边界见设计文件的当前路线。
- 合并后 Windows unittest 共 92 项：89 项通过、3 项 Linux 专属跳过。目标机 `9550` 版 91 项及 CTest 3/3 通过；最终 `78640e0` 版仍待目标机重建和完整回归，不能沿用旧版本结果。
- 目标机 Foxy 隔离域 96 的无 SDK 端到端干运行 64 场景、496 条消息通过，`ROS_SMOKE_EXIT=0`；覆盖两臂六轴正负、松 LB、夹爪、模式、0.35 比例、层切换、断流归零及回中门禁、NaN、新接收器清选臂和返回底盘。断流本身保留选臂显示，输出全零且禁用；须松键回中后恢复。
- 原生 SDK 1.10 / G1 v2.2 只读 IK、FK、三点碰撞及双臂目标构造通过，未调用执行器。首次零位移持姿测试两次 native IK `FAULT` 均安全拒绝，未发送控制器管理或目标；持姿测试未通过，需查明后现场重验。
- 待办：最终版目标机重建和完整测试、完整真实接收器入口检查、现场零位移持姿验收；具备条件后由 root 部署，并核对 enabled、active、SDKready 与参数及失败回退。2026-12-03 09:33 正式服务仍为 `waist-20261202`、active/enabled，接收器已重新出现；新版本尚未部署。实物抓放、负载、制动和工具 TCP 偏置仍需现场验证。

## 目标机重建与故障排查（2026-12-03 09:54:39）

- root 汇报：`335e273` 完整包 SHA-256 `4dc594480dd36ff55e88dcadc753f1664d8aee15e20012ebf42efe6a0405e938`；目标 `/home/galbot/galbot_joy_releases/arms-20261203` 的 46 文件校验通过，清洁 ROS 环境 colcon 构建 16.5 秒成功。目标 `build/wheeltec_joy` 中 `ctest -R '^(galbot_.*|xmllint)$'` 4/4，包含 Python 92 项、无跳过。原 schema 失败已修复；此前全量 11 项 CTest 中 5 项版权/风格未过，不能称全量通过。
- `/dev/shm` 满额导致 Embosa 创建 SHM 段失败，原生 MPS 初始化超时。root 复核全部 539 个进程 maps/FD、双快照及年龄、锁和 inode/大小/mtime 后，仅清 1283 个无人引用的旧 fastrtps 段（26902368256 字节）；可用约 26 GiB，使用率由 100% 至 19%，保留活动段及其他共享内存对象，未重启服务。旧正式服务 PID 469856、NRestarts 1 不变。
- 空间恢复后新客户端仍发现不到 MPS/HPU 管理端点，UDP-only 探针未恢复。`service_motion_plan` 11711 状态仍发布；WBC 订阅 09:35 在回收前已停止。`hpu_task_command` 单组件重启确有发生，但新客户端 servers 仍为 0。不能盲杀连接 WBC 目标和控制器的 MPS。root 已询问现场静止、无悬挂物且有人看护，确认后才计划短暂停遥控并重启 `discovery_server.service`；双臂版暂不部署，旧正式服务保持 enabled/active。
- 完整真实 USB 干运行首测为外部观察器 QoS 不匹配：传感器 best-effort 与可靠订阅不兼容，ready 未使用 transient_local；产品 guard 已绑定、输入就绪。观察器已修正，重跑待结果。现场持姿、实物动作和发布后核验仍待完成。

## 真实接收器与厂家异常模式（2026-12-03 10:10:44）

- root 汇报：真实 USB 完整入口干运行重跑 `FULL_RECEIVER_VERIFIED_TEST_EXIT=0`，Joy 26、命令 127，私有 Joy 发布者 1、公共 0，进程组 4 且无 SDK 库，退出 0。观察器改为传感器 best_effort，且不等待干运行不发布的真实 SDKready；C++ 干运行使用本地 ready。此结果不代替实物动作验收。
- 09:56:38 用户确认现场静止、无悬挂物、有人看护可维护。root 暂停遥控，09:56:42 重启 `discovery_server.service`（8840→224450），MPS 预检仍失败，trap 恢复旧遥控入口。继续维护重建厂家 `launcher.service`：9526 按原单元 90 秒停止超时处理后，10:02:29 新 PID 249370 active；未改厂家配置、未动 XCU 硬件服务。
- 新 MPS 250587 于 10:02:36 启动并正确载入模型，10:02:40 因厂家 `ABNORMAL_MODE` 主动停止。另一个 SSH 会话于 09:52:18 启动的 `front_head_camera_capture` PID 202271（PPID 1、`session-2189.scope`）持有相机锁并持续发布；厂家启动同相机遇锁退出，引发 `hpu notify_xcu_abnormal(front_head_camera_capture, mode7)`，MPS 被降级策略移除。root 未删除活动锁、未终止未知用户进程、未绕过异常模式，等待用户对结束该独立相机并交回厂家托管的答复。
- 10:07 左右旧入口 enabled/active，但 SDK 初始化反复超时、NRestarts 8，不能认定可操控。`/dev/shm` 5.4/31 GiB、18%、约 26 GiB 可用；双臂新版本尚未部署。待用户决定相机处理，恢复厂家健康状态并核验旧入口 SDK 就绪，再进行现场持姿及部署验收。

## 相机恢复、厂家诊断与未解决问题（2026-12-03 11:34:38）

- root 汇报：前头相机已回厂家托管，PID 439924/311284；30 秒双目分别新增 544/537 帧，厂家 state 三项 RUNNING。10:31:48 XCU 先报 `WORKING`、来源未知；切换 helper 首次 import 退出未发请求，11:04 正式请求到 XCU 后同模式未切换，Acknowledge 不能视为就绪。
- 旧入口 11:08 获 SDKready 并收到真实 Joy 4 条（8 轴、11 键、18 ms），保持 enabled/active；11:34 左右 PID 519832、NRestarts 0、固定 Flydigi 路径存在。底盘实物动作未验；11:26–11:33 `/dev/shm` 16/31 GiB、52%，继续观察。新版未部署，未发送实机 PVT 目标或夹爪写入。
- 厂家完整日志为 3559 次 diagnose 发布且均有 metrics、含 mode_results 的发布为 0 次，不是网络抓包 3559 条。XCU 官方只读为 WORKING_MODE、关节 errors 为 No errors、MissionManager Process is Ready、急停 false，但当前模式 is_current_mode_ready=false；现有 diagnose 线程仅合入监控指标，mission_manager 还要求本模式主策略 score >30。安装件与厂家 release 逐字节一致；版本清单 2.3.0、程序自报 3.0.0，MD5 相同，未发现策略资源或补丁。磁盘告警及 gateway 缺 date 与此因果未明，待厂商确认策略生产者、签名兼容包或正规恢复方式。
- 独立复现 P1：旧 0.02 秒命令遇已入队松 LB 仍可能按 `switch → 非零 PVT → stop/clear/hold` 执行；修复进行中，不能将停车屏障记为通过。无线保留状态造成 20 秒静默已复现，实际无线故障场景待现场测试。待停机补丁与无运动真实 USB 观察证据，再继续现场验收与部署。

## 停车修复和真实接收器断连观察（2026-12-03 11:48:49）

- root 汇报：`63de921`、`0d88e80` 停车竞态修复合入 `0914ab5`，独立二审通过，`63c61e5` 增加验收门槛。候选 `0d88e80` 包 SHA-256 `abc968842bb7a084716c380af9ec34b3ee7ddbf925f3e7b47197aae801ef476b`，目标 `/home/galbot/galbot_joy_releases/arms-candidate-0d88e80`；Foxy 构建 75 秒，相关 CTest 4/4、Python 101 项无跳过；Windows 101 项中 89 通过、12 项 Linux 专属跳过。
- Linux 真实 SEQPACKET 测试覆盖规划中/规划前排队停止及反向短沿：停止批不发动作，后续须真实零值门禁，同向不续期。软件复验不能代替现场实物停车或制动。
- 11:41:20–11:44:12 隔离域 96 真实手柄干运行：一次链路超时后隔离 launch 自动重启；真实 Y/X 选择左臂，LB 加偏杆最后请求 0.02 m/s。11:44:06 raw poll HUP 且固定 js 路径缺失，约 11.34 ms 后全零、disabled、header 0，另一臂及 body 全零。物理触发是关手柄或拔 USB 尚待用户确认；不能记为两种故障、右臂或实物动作通过。无 USB 65.05 秒、1272 条全零取消帧的既有证据保留。
- 窗口父进程退出 0，trap 恢复旧服务 PID 751041、NRestarts 0、enabled/active；11:45 固定接收器已回。前轮 SDK 只读预检通过，但当前厂家 XCU 评分未就绪，需正式配套修复；新版未部署、未发实机双臂目标。双臂实物四例尚未进行、未通过，待厂商恢复、用户确认断连方式后再按门槛验收。

## 候选复验及 USB 重枚举（2026-12-03 11:52:01）

- root 汇报：`a1a83fa` 已 SSH 推送并核对远端同哈希；`0d88e80` 候选隔离域 97 复验 64 用例、492 条命令通过，C++ 和 Python 退出 0。右臂 USB 测试等待现场操作确认，未观察到右臂非零期间掉线。
- 左臂干运行 11:44:06 USB dev16 断开、11:44:20 dev17 同 `045e:028e` 重枚举；物理关机或拔 USB 尚不能区分。11:45:08 dev17 再掉线，11:45:13 先出现 `04b4:2412`，11:45:14 出现 `045e:028e`。旧正式服务 11:45:13 系统拉起 PID 758706、NRestarts 1，11:45:16 固定 by-id 绑定、11:45:26 SDKready；读取 Joy 4 条、8 轴 11 键、间隔不超过 44 ms，发布/订阅各 1，仍 enabled。
- 连续 3 条 XCU 工作模式状态仍 `ready=False`，未发新模式请求或臂控制。新版本未部署、实物双臂未验；需厂家正式配套修复。工单留在 TEMP，原始现场日志和采样不入库。
