"""以厂家的同一控制器执行独立的躯干高度和腰部旋转目标。"""

import math
import time

SDK_MIN_HEIGHT = 0.96
SDK_MAX_HEIGHT = 1.54
MIN_HEIGHT = 0.98
MAX_HEIGHT = 1.52
MAX_HEIGHT_STEP = 0.005
MAX_WAIST_ANGLE = 1.55
MAX_WAIST_STEP = 0.05
WAIST_JOINTS = ("leg_joint4", "leg_joint5")
WAIST_JOINT_LIMITS = dict(zip(WAIST_JOINTS, (1.5906, 0.1645)))
DURATION = 0.50
UPDATE_NS = 250_000_000
FEEDBACK_MAX_AGE_NS = 300_000_000
FEEDBACK_FUTURE_TOLERANCE_NS = 50_000_000
TF_TIMEOUT_MS = 50
MIN_UP_COMPONENT = math.cos(math.radians(3.0))


def bounded_target(position, rate, lower, upper, max_step):
    """从实测位置生成单步目标，处于软限外时只能向内回退。"""
    if (rate > 0.0 and position >= upper) or (rate < 0.0 and position <= lower):
        return None
    step = min(max_step, abs(rate) * DURATION)
    return min(position + step, upper) if rate > 0.0 else max(position - step, lower)


def target_height(height, rate):
    """给厂家三关节升降任务计算最多前瞻 5 mm 的目标。"""
    return bounded_target(height, rate, MIN_HEIGHT, MAX_HEIGHT, MAX_HEIGHT_STEP)


def fresh_feedback(stamp_ns, wall_ns):
    """校验厂家反馈的 Unix 纳秒时间戳及允许的过去和未来偏差。"""
    return (type(stamp_ns) is int and stamp_ns > 0 and
            -FEEDBACK_FUTURE_TOLERANCE_NS <= wall_ns - stamp_ns < FEEDBACK_MAX_AGE_NS)


def measured_height(transform, wall_ns):
    """校验最新的七维 TF 和直立姿态，返回实测高度。"""
    pose, stamp_ns = transform
    if len(pose) != 7 or not all(math.isfinite(value) for value in pose):
        raise RuntimeError("躯干 TF 必须包含七个有限位姿数")
    if not fresh_feedback(stamp_ns, wall_ns):
        raise RuntimeError("躯干 TF 时间戳异常或已过期")
    _, _, height, qx, qy, qz, qw = pose
    if not SDK_MIN_HEIGHT <= height <= SDK_MAX_HEIGHT:
        raise RuntimeError("躯干实测高度超出厂家允许范围")
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not 0.99 <= norm <= 1.01:
        raise RuntimeError("躯干 TF 四元数未归一化")
    # 躯干 z 轴与底盘 z 轴的夹角覆盖同时发生的俯仰和横滚。
    up_component = 1.0 - 2.0 * (qx * qx + qy * qy) / (norm * norm)
    if up_component < MIN_UP_COMPONENT:
        raise RuntimeError("躯干明显倾斜，停止遥控")
    return height


def measured_waist(states, wall_ns):
    """按名称校验腰部两路反馈、物理角度及各自时间戳。"""
    positions = {}
    for state in states:
        name = state.joint_name
        if name not in WAIST_JOINT_LIMITS or name in positions:
            raise RuntimeError("腰部反馈关节名缺失、重复或不匹配")
        if not fresh_feedback(state.timestamp_ns, wall_ns):
            raise RuntimeError(f"腰部关节 {name} 反馈时间戳异常或已过期")
        if not abs(state.position) <= WAIST_JOINT_LIMITS[name]:
            raise RuntimeError(f"腰部关节 {name} 实测角度超出范围")
        positions[name] = state.position
    if len(positions) != len(WAIST_JOINTS):
        raise RuntimeError("腰部反馈缺少必要关节")
    return tuple(positions[name] for name in WAIST_JOINTS)


class TorsoController:
    """复用 leg_height_ctrl 的高度任务和独立 4/5 关节组目标。"""

    def __init__(self, robot, sdk, clock=time.monotonic_ns, wall_clock=time.time_ns, *,
                 native_height=False):
        """保存厂家对象及双时钟，SDK 预热期间不读取或操作躯干。"""
        self._robot = robot
        self._sdk = sdk
        self._clock = clock
        self._wall_clock = wall_clock
        self._native_height = native_height
        self._next_height_ns = 0
        self._next_waist_ns = 0
        self._height_active = False
        self._waist_active = False
        self._waist_controller_selected = False
        self._waist_hold_q5 = None

    def move(self, height_rate, waist_rate, verify_current, *, before_switch=lambda: None):
        """分别限制两条目标发送频率，同时发令时共用一份已验证的直立 TF。"""
        now = self._clock()
        height_due = height_rate and now >= self._next_height_ns
        waist_due = waist_rate and now >= self._next_waist_ns
        if not (height_due or waist_due):
            return
        if waist_due or (height_due and self._native_height):
            self.prepare_waist(waist_rate or height_rate, verify_current, before_switch)
        if self._native_height:
            verify_current()
        transform = self._robot.get_transform("base_link", "head_base_link", 0, TF_TIMEOUT_MS)
        height = measured_height(transform, self._wall_clock())
        if height_due:
            self._move_height(height, height_rate, verify_current)
        if waist_due:
            if self._native_height:
                verify_current()
            self._move_waist(waist_rate, verify_current)

    def prepare_waist(self, rate, verify_current, before_switch=lambda: None):
        """确保原生目标使用腿高控制器，切换前后检查时效。"""
        if not rate or self._waist_controller_selected:
            return
        verify_current()
        before_switch()
        verify_current()
        status = self._robot.switch_controller("leg_height_ctrl")
        if status != self._sdk.ControlStatus.SUCCESS:
            raise RuntimeError(f"银河 SDK 腰部控制器切换失败 {status!r}")
        self._waist_controller_selected = True
        verify_current()

    def _move_height(self, height, rate, verify_current):
        """只发送高度任务目标，出软限的方向清除此前的高度任务。"""
        next_ns = self._clock() + UPDATE_NS
        position = target_height(height, rate)
        if position is None:
            self._next_height_ns = next_ns
            self.stop(waist=False)
            return
        target = self._height_target(position) if self._native_height else None
        verify_current()
        self._next_height_ns = next_ns
        self._height_active = True
        if target is None:
            status = self._robot.set_leg_height(position, duration=DURATION, is_blocking=False)
        else:
            status = self._robot.publish_target(target)
        if status != self._sdk.ControlStatus.SUCCESS:
            raise RuntimeError(f"银河 SDK 躯干高度发送失败 {status!r}")

    def _move_waist(self, rate, verify_current):
        """从新鲜 q4 生成小步目标，保持本次转腰激活时锁存的 q5。"""
        states = self._robot.get_joint_states(joint_names=list(WAIST_JOINTS))
        q4, q5 = measured_waist(states, self._wall_clock())
        next_ns = self._clock() + UPDATE_NS
        angle = bounded_target(q4, rate, -MAX_WAIST_ANGLE, MAX_WAIST_ANGLE, MAX_WAIST_STEP)
        if angle is None:
            self._next_waist_ns = next_ns
            self.stop(height=False)
            return
        held_q5 = q5 if self._waist_hold_q5 is None else self._waist_hold_q5
        target = self._waist_target(angle, held_q5)
        verify_current()
        self._next_waist_ns = next_ns
        self._waist_hold_q5 = held_q5
        self._waist_active = True
        status = self._robot.publish_target(target)
        if status != self._sdk.ControlStatus.SUCCESS:
            raise RuntimeError(f"银河 SDK 腰部目标发送失败 {status!r}")

    def _height_target(self, height):
        """构造厂家三关节升降任务，避免高度快捷 API 在发送前隐式切换控制器。"""
        sdk = self._sdk
        config = sdk.TargetConfig()
        config.target_data = sdk.TARGET_DATA_FRAME_POSE
        config.target_type = sdk.TARGET_TYPE_PROVERRIDE
        config.target_sampling = sdk.TargetSampling.TARGET_SAMPLING_S_CURVE_PROFILE

        frame = sdk.FrameTriad()
        header = sdk.Header()
        header.frame_id = "group_base"
        frame.header = header
        frame.body_frame_id = "head_base_link"
        frame.reference_frame_id = "base_link"
        frame.pose = sdk.Pose([0.0, 0.0, height], [0.0, 0.0, 0.0, 1.0])

        command = sdk.TaskCommand()
        command.time_from_start_s = DURATION
        command.subtask_commands = [frame]
        task = sdk.TargetTaskTrajectory()
        task.group_names = ["leg"]
        task.subtask_names = ["leg_height_task"]
        task.target_config = config
        task.task_commands = [command]

        target = sdk.SingoriXTarget()
        target.target_task_trajectory_map = {"leg_height": task}
        return target

    def _waist_target(self, q4, q5):
        """构造只针对 leg_joint4 和 leg_joint5 的厂家原生组位置目标。"""
        sdk = self._sdk
        config = sdk.TargetConfig()
        config.target_data = sdk.TARGET_DATA_JOINT_POSITION
        config.target_type = sdk.TARGET_TYPE_PROVERRIDE
        config.target_sampling = sdk.TargetSampling.TARGET_SAMPLING_S_CURVE_PROFILE

        group = sdk.TargetGroupTrajectory()
        group.target_config = config
        group.joint_names = list(WAIST_JOINTS)
        command = sdk.GroupCommand()
        command.time_from_start_s = DURATION
        commands = []
        for position in (q4, q5):
            joint = sdk.JointCommand()
            joint.position = position
            commands.append(joint)
        command.joint_commands = commands
        group.group_commands = [command]

        target = sdk.SingoriXTarget()
        target.target_group_trajectory_map = {"leg": group}
        return target

    def _clear_target(self, height, waist):
        """只对选中的目标发送 CLEAR，另一条目标保持有效。"""
        sdk = self._sdk
        target = sdk.SingoriXTarget()
        if height:
            task = sdk.TargetTaskTrajectory()
            config = sdk.TargetConfig()
            config.target_type = sdk.TARGET_TYPE_CLEAR
            task.target_config = config
            target.target_task_trajectory_map = {"leg_height": task}
        if waist:
            group = sdk.TargetGroupTrajectory()
            config = sdk.TargetConfig()
            config.target_type = sdk.TARGET_TYPE_CLEAR
            group.target_config = config
            target.target_group_trajectory_map = {"leg": group}
        status = self._robot.publish_target(target)
        if status != sdk.ControlStatus.SUCCESS:
            raise RuntimeError(f"银河 SDK 躯干目标清除失败 {status!r}")

    def stop(self, height=True, waist=True):
        """仅清除曾尝试发送的选中目标，CLEAR 失败才停止 leg 后异常退出。"""
        height = height and self._height_active
        waist = waist and self._waist_active
        if not (height or waist):
            return
        try:
            self._clear_target(height, waist)
        except Exception as error:
            self._fallback_stop(error)
        if height:
            self._height_active = False
        if waist:
            self._waist_active = False
            self._waist_hold_q5 = None

    def _fallback_stop(self, clear_error):
        """CLEAR 失败只兜底停止 leg，并向外报告异常以终止整个遥控会话。"""
        try:
            status = self._robot.stop_controller("leg")
            if status != self._sdk.ControlStatus.SUCCESS:
                raise RuntimeError(f"leg 控制器停车失败 {status!r}")
        except Exception as error:
            raise RuntimeError(f"{clear_error}。{error}") from error
        try:
            # 停止控制器不等于撤销服务端目标，仍尝试清理已发送的目标。
            self._clear_target(self._height_active, self._waist_active)
        except Exception as error:
            raise RuntimeError(f"{clear_error}。leg 已尝试停车但目标仍清除失败。{error}") from error
        self._height_active = False
        self._waist_active = False
        self._waist_hold_q5 = None
        raise RuntimeError(f"{clear_error}。已执行 leg 兜底停车并重新清除目标") from clear_error
