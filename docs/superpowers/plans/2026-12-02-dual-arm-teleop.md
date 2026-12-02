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