"""管理银河腿关节组的升降、腰转、俯仰及相互间的安全交接。"""

import math
import time

from galbot_joint_trajectory import TRAJECTORY_NS, TRAVEL_SECONDS, ScopedJointTrajectory
from galbot_teleop_protocol import BODY_LIMITS, LEAN_LIMIT, LOWER_LEAN_LIMIT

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
LEG_GROUP = "leg"
HEIGHT_CONTROLLER = "leg_height_ctrl"
PVT_CONTROLLER = "leg_pvt_ctrl"
LEG_JOINTS = tuple(f"leg_joint{index}" for index in range(1, 6))
LEG_HARD_LIMITS = (
    (0.0, 0.9374), (0.0, 2.5847), (0.0, 2.3262), (-1.5906, 1.5906), (-0.1645, 0.1645),
)
LEG_RATE_LIMITS = (0.0, LOWER_LEAN_LIMIT, LEAN_LIMIT, BODY_LIMITS[1], 0.0)
LEAN_STEP_RAD = 0.010
LEAN_FEEDBACK_NS = 100_000_000
LEAN_PITCH_RAD = math.radians(5.0)
LEAN_MARGIN_RAD = math.radians(0.25)
LEAN_ROLL_RAD = math.radians(3.0)
LEAN_SCOPES = ("lean", "lower_lean")
HEIGHT_ANGLE_RAD = math.radians(1.0)
HEIGHT_CURVE_TOLERANCE_RAD = 0.010
HANDOVER_SPEED_RAD_S = 0.020
LOWER_LEAN_OFFSET_RAD = 0.04
LOWER_LEAN_HEIGHT_MARGIN_M = 0.004
# 即使两个俯仰轴相互抵消，总俯仰的余量也不能被反复用于累计上轴偏移。
UPPER_LEAN_OFFSET_RAD = LEAN_PITCH_RAD - LEAN_MARGIN_RAD + HEIGHT_CURVE_TOLERANCE_RAD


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


def _height_feedback(transform, wall_ns, max_age_ns=FEEDBACK_MAX_AGE_NS):
    """从新鲜 head_base_link TF 提取高度和上向量 Z 分量，供不同组的姿态保护使用。"""
    pose, stamp_ns = transform
    if len(pose) != 7 or not all(math.isfinite(value) for value in pose):
        raise RuntimeError("躯干 TF 必须包含七个有限位姿数")
    if not fresh_feedback(stamp_ns, wall_ns) or wall_ns - stamp_ns >= max_age_ns:
        raise RuntimeError("躯干 TF 时间戳异常或已过期")
    _, _, height, qx, qy, qz, qw = pose
    norm = math.hypot(qx, qy, qz, qw)
    if not 0.99 <= norm <= 1.01:
        raise RuntimeError("躯干 TF 四元数未归一化")
    return height, 1.0 - 2.0 * (qx * qx + qy * qy) / (norm * norm)


def measured_height(transform, wall_ns):
    """沿用腿高控制器对实测高度和直立姿态的要求。"""
    height, up_component = _height_feedback(transform, wall_ns)
    if not SDK_MIN_HEIGHT <= height <= SDK_MAX_HEIGHT:
        raise RuntimeError("躯干实测高度超出厂家允许范围")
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


def measured_leg(states, wall_ns, *, require_still=False):
    """校验新鲜完整的五轴位置，要求交接近静止时在未稳定前返回空。"""
    limits = dict(zip(LEG_JOINTS, LEG_HARD_LIMITS))
    positions = {}
    still = True
    for state in states:
        name = state.joint_name
        if name not in limits or name in positions:
            raise RuntimeError("腿部反馈关节名重复或不匹配")
        if (not fresh_feedback(state.timestamp_ns, wall_ns) or
                wall_ns - state.timestamp_ns >= LEAN_FEEDBACK_NS):
            raise RuntimeError(f"腿部关节 {name} 的实测姿态已过期")
        lower, upper = limits[name]
        if not lower <= state.position <= upper:
            raise RuntimeError(f"腿部关节 {name} 的实测角度超出硬限")
        positions[name] = state.position
        if require_still:
            velocity = state.velocity
            if not math.isfinite(velocity):
                raise RuntimeError(f"腿部关节 {name} 的交接速度反馈无效")
            still = still and abs(velocity) <= HANDOVER_SPEED_RAD_S
    if len(positions) != len(LEG_JOINTS):
        raise RuntimeError("腿部反馈缺少必要关节")
    return tuple(positions[name] for name in LEG_JOINTS) if still else None


def _leg_up_axis(transform, wall_ns, label):
    """验证腿段变换，返回该段局部 +Z 在底盘坐标系中的单位向量。"""
    pose, stamp_ns = transform
    if (not fresh_feedback(stamp_ns, wall_ns) or wall_ns - stamp_ns >= LEAN_FEEDBACK_NS or
            len(pose) != 7 or not all(math.isfinite(value) for value in pose)):
        raise RuntimeError(f"{label} TF 异常或已过期")
    x, y, z, w = pose[3:]
    norm = math.hypot(x, y, z, w)
    if not 0.99 <= norm <= 1.01:
        raise RuntimeError(f"{label} TF 四元数未归一化")
    x, y, z, w = (value / norm for value in (x, y, z, w))
    return (2.0 * (x * z + w * y), 2.0 * (y * z - w * x),
            1.0 - 2.0 * (x * x + y * y))


def leg_attitude(transform, wall_ns):
    """返回未受腰部关节影响的 leg_link4 上向量相对底盘的前倾角与横滚。"""
    up_x, up_y, up_z = _leg_up_axis(transform, wall_ns, "腿部姿态")
    if up_z <= 0:
        raise RuntimeError("实测腿部姿态超出俯仰允许范围")
    return math.atan2(up_x, up_z), math.atan2(up_y, math.hypot(up_x, up_z))


def _lower_lean_height_allowed(head, pivot, axis, delta):
    """按下轴旋转验整段头高，在软件边界外只放行趋内的有限步。"""
    arm = tuple(value - center for value, center in zip(head, pivot))
    current = head[2]
    parallel = sum(a * b for a, b in zip(axis, arm))
    cosine_z = arm[2] - axis[2] * parallel
    sine_z = axis[0] * arm[1] - axis[1] * arm[0]

    def height(angle):
        """计算绕实测枢纽旋转后头高的 Rodrigues 公式 Z 分量。"""
        return current + cosine_z * (math.cos(angle) - 1.0) + sine_z * math.sin(angle)

    target = height(delta)
    heights = [current, target]
    # 有限单步不足半周，最近的驻点是区间里唯一可能的内部极值。
    extreme = math.remainder(math.atan2(sine_z, cosine_z), math.pi)
    if min(0.0, delta) < extreme < max(0.0, delta):
        heights.append(height(extreme))
    if not all(map(math.isfinite, heights)):
        return False
    minimum, maximum = min(heights), max(heights)
    if not SDK_MIN_HEIGHT <= minimum <= maximum <= SDK_MAX_HEIGHT:
        return False
    lower = SDK_MIN_HEIGHT + LOWER_LEAN_HEIGHT_MARGIN_M
    upper = SDK_MAX_HEIGHT - LOWER_LEAN_HEIGHT_MARGIN_M
    if current < lower:
        return target > current and minimum >= current and maximum <= upper
    if current > upper:
        return target < current and maximum <= current and minimum >= lower
    return lower <= minimum <= maximum <= upper


def lean_goal(positions, pitch, roll, rate, *, lower=False):
    """在关节硬限、直立曲线偏移和实测姿态允许内，仅改变所选俯仰轴。"""
    if abs(roll) >= LEAN_ROLL_RAD:
        return positions
    index = 1 if lower else 2
    offset = LOWER_LEAN_OFFSET_RAD if lower else UPPER_LEAN_OFFSET_RAD
    reference = (3.0 if lower else 2.0) * positions[0]
    hard_min, hard_max = LEG_HARD_LIMITS[index]
    angle = positions[index]
    pitch_direction = math.copysign(1.0, rate)
    joint_direction = -pitch_direction if lower else pitch_direction
    # 标定两轴的前倾角符号相反，以独立的机身前倾语义检查余量。
    joint_room = (min(hard_max, reference + offset) - angle if joint_direction > 0.0
                  else angle - max(hard_min, reference - offset))
    pitch_room = LEAN_PITCH_RAD - LEAN_MARGIN_RAD - pitch * pitch_direction
    step = min(LEAN_STEP_RAD, abs(rate) * TRAVEL_SECONDS, joint_room, pitch_room)
    if step <= 0.0:
        return positions
    return (*positions[:index], angle + joint_direction * step, *positions[index + 1:])


class TorsoController:
    """同一对象独占管理厂家升降控制器与腿部 PVT 队列。"""

    def __init__(self, robot, sdk, clock=time.monotonic_ns, wall_clock=time.time_ns, *,
                 native_height=False, lean_enabled=False):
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
        self._pvt = self._new_pvt() if lean_enabled else None
        self._pvt_scope = None
        self._next_pvt_ns = 0

    def _new_pvt(self):
        """创建只限 leg 五轴的有限轨迹与停止责任，不执行 SDK 操作。"""
        return ScopedJointTrajectory(self._robot, self._sdk, self._clock, LEG_GROUP,
                                     PVT_CONTROLLER, LEG_JOINTS, rate_limits=LEG_RATE_LIMITS)

    def _active_leg(self, verify_current=lambda: None):
        """只承认项目验证过的两个腿部控制器，防止抢占其他作用域。"""
        verify_current()
        controller = self._robot.get_active_controller(LEG_GROUP)
        verify_current()
        if controller not in (HEIGHT_CONTROLLER, PVT_CONTROLLER):
            raise RuntimeError(f"腿部当前控制器未知，禁止遥控切换 {controller!r}")
        return controller

    def _leg_positions(self, verify_current, *, require_still=False):
        """获取完整腿组的实测关节，前后复核输入有效性。"""
        verify_current()
        states = self._robot.get_joint_states(joint_names=list(LEG_JOINTS))
        verify_current()
        return measured_leg(states, self._wall_clock(), require_still=require_still)

    def _leg_transform(self, child, verify_current):
        """按底盘参考系读反馈，前后检查原始来源及排队取消。"""
        verify_current()
        transform = self._robot.get_transform("base_link", child, 0, TF_TIMEOUT_MS)
        verify_current()
        return transform

    def _leg_attitude(self, verify_current):
        """检查新鲜躯干方向，参考帧不受腰转影响。"""
        transform = self._leg_transform("leg_link4", verify_current)
        return leg_attitude(transform, self._wall_clock())

    def _lower_lean_height_safe(self, delta, verify_current):
        """在两个新鲜 TF 上校验已核准下轴步幅的头高包络。"""
        head = self._leg_transform("head_base_link", verify_current)
        pivot = self._leg_transform("leg_link2", verify_current)
        wall_ns = self._wall_clock()
        _height_feedback(head, wall_ns, LEAN_FEEDBACK_NS)
        axis = _leg_up_axis(pivot, wall_ns, "下轴枢纽")
        # 校准模型中 leg_link2 原点是 leg_joint2 枢纽，其局部 +Z 即关节旋转轴。
        return _lower_lean_height_allowed(head[0][:3], pivot[0][:3], axis, delta)

    def _safe_height_pose(self, verify_current, *, require_still=False):
        """要求在厂家 1:3:2 曲线和近直立内，实际切换时额外检查五轴近静止。"""
        positions = self._leg_positions(verify_current, require_still=require_still)
        if positions is None:
            return False
        q1, q2, q3, _, _ = positions
        pitch, roll = self._leg_attitude(verify_current)
        return (max(abs(q2 - 3.0 * q1), abs(q3 - 2.0 * q1)) <= HEIGHT_CURVE_TOLERANCE_RAD and
                max(abs(pitch), abs(roll)) <= HEIGHT_ANGLE_RAD)

    def lean(self, rate, verify_current, *, lower=False):
        """沿所选轴独占前后俯仰，归零时保持已有的俯仰目标。"""
        limit = LOWER_LEAN_LIMIT if lower else LEAN_LIMIT
        if self._pvt is None or not -limit <= rate <= limit:
            raise ValueError("腿部 PVT 俯仰未启用或超速")
        if not rate:
            if self._pvt_scope in LEAN_SCOPES:
                self._hold_pvt()
            return

        def goal(positions):
            """在每次实测五轴位置上计算已选轴的俯仰单步。"""
            pitch, roll = self._leg_attitude(verify_current)
            candidate = lean_goal(positions, pitch, roll, rate, lower=lower)
            if (lower and candidate != positions and
                    not self._lower_lean_height_safe(candidate[1] - positions[1], verify_current)):
                return positions
            return candidate

        self._move_pvt("lower_lean" if lower else "lean", goal, verify_current)

    def _move_pvt(self, scope, goal_at, verify_current):
        """最多发送一个短段，等待执行结束，避免排队和超速拼接。"""
        if self._pvt_scope not in (None, scope):
            self._hold_pvt()
            return
        if self._clock() < self._next_pvt_ns:
            return
        active = self._active_leg(verify_current)
        if self._pvt.owned and active != PVT_CONTROLLER:
            raise RuntimeError("持有的腿部 PVT 控制器已切换")
        switching = active != PVT_CONTROLLER
        if switching:
            # 高度控制器已接手，不得复用旧 PVT 保持帧的控制权限。
            self._pvt = self._new_pvt()
        if not self._pvt.ready(verify_current):
            return
        positions = self._leg_positions(verify_current, require_still=switching)
        if positions is None:
            return
        goal = goal_at(positions)
        if positions == goal:
            self._hold_pvt(scope)
            return
        if not self._pvt.owned:
            self._pvt_scope = scope
            self._pvt.acquire(verify_current)
            self._waist_controller_selected = False
            if self._active_leg(verify_current) != PVT_CONTROLLER:
                raise RuntimeError("腿部 PVT 切换未得到活动控制器确认")
            positions = self._leg_positions(verify_current, require_still=switching)
            if positions is None:
                self._hold_pvt(scope)
                return
            goal = goal_at(positions)
        if positions == goal:
            self._hold_pvt(scope)
            return
        if self._active_leg(verify_current) != PVT_CONTROLLER:
            raise RuntimeError("腿部 PVT 发送前已切换控制器")
        self._pvt.send(positions, goal, verify_current)
        # 从实际发送结束起等待完整有限尾段，调度抖动不会打开替换窗口。
        self._next_pvt_ns = self._clock() + TRAJECTORY_NS

    def _confirm_pvt_stop_scope(self):
        """有握手超时时复查一次，明确交接后不碰别的控制器目标。"""
        last_error = None
        for _ in range(2):
            try:
                active = self._active_leg()
            except Exception as error:
                last_error = error
                continue
            if active == PVT_CONTROLLER:
                return
            self._pvt = self._new_pvt()
            self._pvt_scope = None
            self._next_pvt_ns = 0
            raise RuntimeError("停止前腿部 PVT 控制器已交给升降作用域")
        raise RuntimeError("无法复核腿部 PVT 所有权，保留清理责任并结束会话") from last_error

    def _hold_pvt(self, scope=None):
        """撤销 PVT 小步，以最新实测保持五轴，并在发令前复核精确控权。"""
        if self._pvt is None or (scope is not None and scope != self._pvt_scope):
            return
        if self._pvt.owned:
            feedback_error = None
            try:
                states = self._robot.get_joint_states(joint_names=list(LEG_JOINTS))
            except Exception as error:
                feedback_error = error

            def feedback():
                """保留故障，以便只在确认拥有的 PVT 上执行原生停止兜底。"""
                if feedback_error is not None:
                    raise feedback_error
                return measured_leg(states, self._wall_clock())

            self._confirm_pvt_stop_scope()
            self._pvt.hold(feedback)
        self._pvt_scope = None
        self._next_pvt_ns = 0

    def _move_pvt_waist(self, rate, verify_current):
        """PVT 已占用时只改变 q4，保持俯仰与其余各轴的实测姿态。"""
        def goal(positions):
            """只在有效俯仰、横滚和高度包络内计算 q4 单步。"""
            pitch, roll = self._leg_attitude(verify_current)
            if abs(pitch) >= LEAN_PITCH_RAD or abs(roll) >= LEAN_ROLL_RAD:
                return positions
            transform = self._leg_transform("head_base_link", verify_current)
            height, _ = _height_feedback(transform, self._wall_clock(), LEAN_FEEDBACK_NS)
            if not SDK_MIN_HEIGHT <= height <= SDK_MAX_HEIGHT:
                return positions
            q4 = positions[3]
            delta = bounded_target(q4, rate, -MAX_WAIST_ANGLE, MAX_WAIST_ANGLE,
                                   abs(rate) * TRAVEL_SECONDS)
            return positions if delta is None else (*positions[:3], delta, positions[4])

        self._move_pvt("waist", goal, verify_current)

    def move(self, height_rate, waist_rate, verify_current, *, before_switch=lambda: None):
        """分别限制两条目标发送频率，同时发令时共用一份已验证的直立 TF。"""
        now = self._clock()
        height_due = height_rate and now >= self._next_height_ns
        waist_due = waist_rate and now >= self._next_waist_ns
        if not (height_due or waist_due):
            return
        if self._pvt is not None:
            active = self._active_leg(verify_current)
            if height_due and not self._safe_height_pose(verify_current):
                self.stop(waist=False, lean=False)
                self._next_height_ns = self._clock() + UPDATE_NS
                height_due = False
            if active == PVT_CONTROLLER:
                if not height_due:
                    if waist_due:
                        self._move_pvt_waist(waist_rate, verify_current)
                    return
                self._hold_pvt("waist")
            self._waist_controller_selected = active == HEIGHT_CONTROLLER
        if waist_due or (height_due and self._native_height):
            if not self.prepare_waist(waist_rate or height_rate, verify_current, before_switch):
                return
        if self._pvt is not None:
            if self._active_leg(verify_current) != HEIGHT_CONTROLLER:
                raise RuntimeError("升降或旧腰转发送前未确认活动控制器")
            if height_due and not self._safe_height_pose(verify_current):
                self.stop(waist=False, lean=False)
                return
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
            return True
        verify_current()
        before_switch()
        verify_current()
        if self._pvt is not None and not self._safe_height_pose(verify_current, require_still=True):
            return False
        status = self._robot.switch_controller(HEIGHT_CONTROLLER)
        if status != self._sdk.ControlStatus.SUCCESS:
            raise RuntimeError(f"银河 SDK 腰部控制器切换失败 {status!r}")
        self._waist_controller_selected = True
        verify_current()
        return True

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

    def stop(self, height=True, waist=True, lean=True):
        """撤销选中作用域，未发过目标的控制器不接受停止或 CLEAR。"""
        if (self._pvt_scope == "waist" and waist) or (self._pvt_scope in LEAN_SCOPES and lean):
            self._hold_pvt()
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
