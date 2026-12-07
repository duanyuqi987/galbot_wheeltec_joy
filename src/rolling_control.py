"""Time-aligned C2 rolling motion from the published continue-lh v4 controller."""

import math
import time

import galbot_arm_control as arm
import galbot_joint_trajectory as native
from galbot_teleop_protocol import ARM_FINE_LIMITS, ARM_NORMAL_LIMITS


# 时间参数以秒计，SDK 轨迹点间隔为 8 ms。
# 预测接头提前 48 ms，依次经过 64 ms 过渡、64 ms 匀速和 80 ms 制动。
# 关节位置以 rad 计，速度、加速度及加加速度上限依次为 rad/s、rad/s²、rad/s³。
DT = native.POINT_SPACING_S
LEAD = 0.048
TRANSITION = 0.064
CRUISE = 0.064
BRAKE = 0.080
IK_SPAN = 0.080
MAX_JOINT_SPEED = 0.30
MAX_JOINT_ACCEL = 6.0
MAX_JOINT_JERK = 600.0
TRACK_LAG = 0.100
TRACK_RESIDUAL = 0.004
TRACK_HARD_ERROR = 0.030
LIMIT_MARGIN = 0.002
ENCODE_TIME = 0.004
FEEDBACK_MAX_AGE_NS = 150_000_000
ZERO = (0.0,) * 7


class IncrementUnavailable(arm._ArmFrameUnverified):
    """The current direction lacks a locally continuous IK solution."""


class LimitWindowUnavailable(arm._ArmFrameUnverified):
    """A new curve cannot stop within its finite joint or Cartesian envelope."""


class FrameBudgetExpired(arm._ArmFrameUnverified):
    """The original frame cannot be spliced before the existing finite tail advances."""


def norm(values):
    """Return a finite-dimensional Euclidean norm."""
    return math.hypot(*values)


class Curve:
    """A cubic velocity transition, cruise and finite smooth brake with C2 position."""

    def __init__(self, stamp, q, v, acc, target):
        """Make a curve beginning at the previously sent position, velocity and acceleration."""
        self.stamp = stamp
        self.q, self.v, self.acc, self.target = map(tuple, (q, v, acc, target))
        # 三次速度多项式以旧段位置、速度、加速度为初值，末端达到目标速度且加速度为零。
        # 对速度积分得到位置，使接头的位置、速度和加速度连续。
        ramp = TRANSITION
        self.b = tuple((3 * (end - begin) - 2 * a * ramp) / ramp**2
                       for begin, a, end in zip(self.v, self.acc, self.target))
        self.c = tuple((2 * (begin - end) + a * ramp) / ramp**3
                       for begin, a, end in zip(self.v, self.acc, self.target))
        self.q1 = self._transition(ramp)[0]
        self.q2 = tuple(x + v * CRUISE for x, v in zip(self.q1, self.target))
        self.end = stamp + TRANSITION + CRUISE + BRAKE

    def _transition(self, t):
        """Evaluate the integrated transition and its first two derivatives."""
        position = tuple(q + v*t + a*t*t/2 + b*t**3/3 + c*t**4/4
                         for q, v, a, b, c in zip(self.q, self.v, self.acc, self.b, self.c))
        velocity = tuple(v + a*t + b*t*t + c*t**3 for v, a, b, c in zip(self.v, self.acc, self.b, self.c))
        acceleration = tuple(a + 2*b*t + 3*c*t*t for a, b, c in zip(self.acc, self.b, self.c))
        return position, velocity, acceleration

    def state(self, stamp):
        """Evaluate position, velocity, and acceleration; remain stationary after braking."""
        t = max(0.0, stamp - self.stamp)
        if t < TRANSITION:
            return self._transition(t)
        t -= TRANSITION
        if t < CRUISE:
            return tuple(x + v*t for x, v in zip(self.q1, self.target)), self.target, ZERO
        # 制动曲线在有限时间内把速度与加速度降到零，之后保持终点。
        # 新帧来不及续接时，已核验并发送的尾段仍有确定终点。
        u = min(1.0, (t - CRUISE) / BRAKE)
        position = tuple(q + v * BRAKE * (u - u**3 + 0.5*u**4) for q, v in zip(self.q2, self.target))
        velocity = tuple(v * (1 - 3*u*u + 2*u**3) for v in self.target)
        acceleration = tuple(v * (-6*u + 6*u*u) / BRAKE for v in self.target)
        return position, velocity, acceleration


class Timeline:
    """Keep recent sent references for measuring one common arm-wide phase lag."""

    def __init__(self, q, stamp, curves=()):
        """Anchor a stopped timeline at the initial measured joints."""
        self.initial, self.stamp, self.curves = tuple(q), stamp, tuple(curves)

    @property
    def end(self):
        """Find the terminal stop time of the most recent curve."""
        return self.curves[-1].end if self.curves else self.stamp

    def state(self, stamp):
        """Evaluate the latest reference whose splice is due at the given time."""
        for curve in reversed(self.curves):
            if stamp >= curve.stamp:
                return curve.state(stamp)
        return self.initial, ZERO, ZERO

    def append(self, curve, now):
        """Replace future reference and retain enough history for asynchronous feedback."""
        # 新曲线替换接头之后的未来参考，保留约 0.6 秒历史供异步反馈对时。
        prior = [item for item in self.curves if item.stamp < curve.stamp]
        while len(prior) > 1 and prior[1].stamp < now - 0.6:
            prior.pop(0)
        return Timeline(prior[0].q if prior else self.initial, self.stamp, prior + [curve])


class RollingBackend(arm.IkPvtBackend):
    """Use one calibrated, collision-checked rolling reference per authorized arm scope."""

    def __init__(self, robot, sdk, wall_clock, grip_effort=arm.GRIPPER_EFFORT, *,
                 clock=time.monotonic_ns, model=None, telemetry=None):
        """Bind the SDK, calibrated model, monotonic clock and optional instance metrics."""
        super().__init__(robot, sdk, wall_clock, grip_effort, clock=clock, model=model)
        self._clock = clock
        self.telemetry = telemetry
        self._precision = False
        # 字典按左右臂分别保存，避免切臂后复用旧轨迹、碰撞快照或控权信息。
        self._rolling = {}
        self._certified_body = {}
        self._feedback_times = {}
        self._feedback_stamps = {}
        self._acquired_stamp = {}
        self._held_orientation = {}
        self._progress = {}
        self._candidate_failure = {}
        self._adaptive_scale = {}

    def set_precision(self, precision):
        """Apply the validated input precision flag to the next candidate."""
        if type(precision) is not bool:
            raise ValueError("滚动机械臂精细档必须为布尔值")
        self._precision = precision

    def now(self):
        """Return the trajectory reference clock in monotonic seconds."""
        return self._clock() * 1e-9

    def _whole_body(self, side, verify_current):
        """Read and timestamp calibrated feedback without mixing independent joint phases."""
        # 读取前后检查原始输入仍然有效，防止耗时读取期间撤权后继续规划。
        verify_current()
        states = tuple(self._robot.get_joint_states(joint_names=list(arm.WHOLE_BODY_NAMES)))
        verify_current()
        names = arm.WHOLE_BODY_NAMES[arm.ARM_SLICES[side]]
        limits = dict.fromkeys(arm.WHOLE_BODY_NAMES, (-math.inf, math.inf))
        limits.update(zip(names, arm.ARM_LIMITS[side]))
        wall = self._wall_clock()
        try:
            positions = arm.checked_joint_feedback(states, limits, wall)
        except arm._StaleArmFeedback as error:
            raise arm._ArmFrameUnverified(str(error)) from error
        stamps = {state.joint_name: state.timestamp_ns for state in states}
        if any(wall - stamp >= FEEDBACK_MAX_AGE_NS for stamp in stamps.values()):
            raise arm._ArmFrameUnverified("滚动机械臂关节反馈超过 150 ms")
        now = self.now()
        # 选中臂有七个关节。最旧墙钟戳用于切换后的反馈门槛，
        # 每轴反馈年龄换算到本机单调时间，供后续用同一物理滞后量匹配。
        self._feedback_stamps[side] = min(stamps[name] for name in names)
        self._feedback_times[side] = tuple(now - max(0, wall - stamps[name]) * 1e-9 for name in names)
        return tuple(positions[name] for name in arm.WHOLE_BODY_NAMES)

    def ready(self, side, verify_current):
        """Allow planning only in the selected arm scope with no pending cleanup."""
        verify_current()
        if (side not in self._trajectories or self._active not in (arm.ARM_NONE, side) or
                self._trajectories[side]._pending_cleanup):
            raise arm.ArmPlanRejected("上一机械臂目标尚未结束或选臂无效")
        return True

    def _drop_reference(self, side):
        """Forget the stopped side's previous command and source-specific history."""
        for values in (self._rolling, self._certified_body, self._feedback_times, self._feedback_stamps,
                       self._acquired_stamp, self._held_orientation, self._progress,
                       self._candidate_failure, self._adaptive_scale):
            values.pop(side, None)

    def _controller(self, side, verify_current):
        """Read the exact SDK group assignment under the same original authorization."""
        verify_current()
        controller = self._robot.get_active_controller(arm.SIDE_NAMES[side])
        verify_current()
        return controller

    def _abandon_scope(self, side):
        """Discard local permission when another named controller owns this exact group."""
        name = arm.SIDE_NAMES[side]
        self._trajectories[side] = native.ScopedJointTrajectory(
            self._robot, self._sdk, self._clock, name, f"{name}_pvt_ctrl",
            arm.WHOLE_BODY_NAMES[arm.ARM_SLICES[side]], plan_ahead=True,
        )
        self._active = arm.ARM_NONE
        self._drop_reference(side)

    def _require_owner(self, side, verify_current):
        """Prevent further writes or later holds after a known group handoff."""
        # 每次下发前核对选中组控制器，发现明确易主则丢弃本地引用，
        # 避免继续写入或之后向其他控制器发保持指令。
        controller = self._controller(side, verify_current)
        if controller != f"{arm.SIDE_NAMES[side]}_pvt_ctrl":
            if controller:
                self._abandon_scope(side)
            raise arm.ArmPlanRejected(f"未确认滚动机械臂 PVT 控制器 {controller!r}")

    def _acquire(self, side, verify_current):
        """Acquire only after path validation and record the physical switch feedback fence."""
        trajectory = self._trajectories[side]
        if self._active != side:
            if trajectory._held:
                controller = self._controller(side, verify_current)
                if controller != f"{arm.SIDE_NAMES[side]}_pvt_ctrl":
                    self._abandon_scope(side)
                    trajectory = self._trajectories[side]
            # 路径核验完成后才切换控制器，记录切换时刻以要求更新的实测反馈。
            trajectory.acquire(verify_current, error_type=arm.ArmPlanRejected)
            self._active = side
            self._acquired_stamp[side] = self._wall_clock()
        return trajectory

    def hold_pose(self, side):
        """Use same-group measured hold or fallback only if control has not changed hands."""
        # 停止时只处理本侧已拥有的控制组，优先使用该组实测关节保持。
        # 控制器已易主时放弃本地权限，反馈不可用则交给原生保持逻辑处理。
        trajectory = self._trajectories[side]
        try:
            if not trajectory.owned:
                return
            try:
                positions, feedback_error = self._selected_joints(side), None
            except Exception as error:
                positions, feedback_error = None, error
            controller = self._controller(side, lambda: None)
            if controller != f"{arm.SIDE_NAMES[side]}_pvt_ctrl":
                if controller:
                    self._abandon_scope(side)
                    return
                raise RuntimeError("滚动机械臂停止前无法确认该组 PVT 控制器")

            def feedback():
                """Preserve an invalid hold reading for the scoped native STOP/CLEAR fallback."""
                if feedback_error is not None:
                    raise feedback_error
                return positions

            try:
                trajectory.hold(feedback)
            except arm._MeasuredJointLimit:
                if trajectory.owned:
                    raise
            self._active = arm.ARM_NONE
        finally:
            self._drop_reference(side)
            if self.telemetry is not None:
                self.telemetry.emit(force=True)

    def _tracking(self, side, body, timeline, now):
        """Fit one causal physical lag to every joint at its own timestamp."""
        if timeline is None:
            return
        # 各轴实测可能来自不同时间，各自在参考线上取值，但七轴共用一个滞后量。
        # 这样不会通过逐轴挑选不同相位掩盖真实跟随误差。
        measured = body[arm.ARM_SLICES[side]]
        stamps = self._feedback_times.get(side, (now,) * 7)
        cache = {}

        def reference_at(lag):
            """Evaluate a single shared lag without independently fitting individual joints."""
            result = []
            for index, timestamp in enumerate(stamps):
                stamp = timestamp - lag
                if stamp not in cache:
                    cache[stamp] = timeline.state(stamp)[0]
                result.append(cache[stamp][index])
            return tuple(result)

        reference = reference_at(0.0)
        raw = max(abs(q - ref) for q, ref in zip(measured, reference))
        residual, lag, matched = raw, 0.0, reference
        # 原始最大误差超过 0.004 rad 时，搜索最多 100 ms 的共同因果滞后。
        # 即使匹配后残差合格，原始最大误差超过 0.030 rad 仍拒绝。
        if raw > TRACK_RESIDUAL:
            for shift in (*tuple(i * DT for i in range(1, 13)), TRACK_LAG):
                candidate = reference_at(shift)
                error = max(abs(q - ref) for q, ref in zip(measured, candidate))
                if error < residual:
                    residual, lag, matched = error, shift, candidate
        if self.telemetry is not None and hasattr(self.telemetry, "track"):
            self.telemetry.track(raw, residual, lag)
        if raw > TRACK_HARD_ERROR or residual > TRACK_RESIDUAL:
            index = max(range(7), key=lambda i: abs(measured[i] - matched[i]))
            raise arm.ArmPlanRejected(f"{arm.SIDE_NAMES[side]} 关节 {index + 1} 跟随偏差未通过时序核对"
                                      f"（原始 {raw:.5f}，残差 {residual:.5f} rad，滞后 {lag * 1000:.0f} ms）")
        # 每隔至少 0.45 秒比较反馈与参考推进，目标明显前进但实测几乎不动时拒绝。
        previous = self._progress.get(side)
        feedback_time = min(stamps)
        if previous is None or feedback_time - previous[0] >= 0.45:
            if previous is not None:
                actual = norm(a - b for a, b in zip(measured, previous[1]))
                expected = norm(a - b for a, b in zip(reference, previous[2]))
                if expected > 0.002 and actual < 0.0001:
                    raise arm.ArmPlanRejected(f"{arm.SIDE_NAMES[side]} 滚动目标未产生实测推进")
            self._progress[side] = (feedback_time, measured, reference)

    def _rate_limits(self):
        """Return the running release's normal or fine Cartesian rate limits."""
        return ARM_FINE_LIMITS if self._precision else ARM_NORMAL_LIMITS

    def _check_rates(self, linear, angular):
        """Reject invalid motion scope or speed before building a new packet."""
        # 单帧必须是有效的纯平移或纯旋转，速度按普通档或精细档的模长校验，超限拒绝。
        # 普通档上限为 0.030 m/s 和 7°/s，精细档为 0.005 m/s 和 1°/s。
        # 标定模型缺失、数值异常或两类速度同时有值都不能规划。
        if (self._model is None or len(linear) != 3 or len(angular) != 3 or
                not all(map(math.isfinite, (*linear, *angular))) or bool(norm(linear)) == bool(norm(angular)) or
                any(norm(rate) > limit + 1e-12 for rate, limit in zip((linear, angular), self._rate_limits()))):
            raise arm.ArmPlanRejected("滚动机械臂需要标定模型及单独、有效的平移或旋转输入")

    def _check_cartesian_rates(self, poses):
        """Bound full translation and rotation at each sampled 8 ms interval."""
        for first, last in zip(poses, poses[1:]):
            if any(norm(delta) > limit * DT + 1e-10
                   for delta, limit in zip(arm._tcp_delta(first, last), self._rate_limits())):
                raise LimitWindowUnavailable("滚动轨迹笛卡尔速度超出当前档位")

    def _curve_samples(self, side, body, curve, params, verify_current):
        """Check every 8 ms position, plus the transition's sampled speed, acceleration and jerk."""
        # 检查完整过渡、匀速及制动尾段，网格为 8 ms。
        # 逐点核对硬限、关节速度和加速度，相邻点核对加加速度。
        count = round((curve.end - curve.stamp) / DT)
        states = tuple(curve.state(curve.stamp + i * DT) for i in range(count + 1))
        positions = tuple(state[0] for state in states)
        for q, velocity, acceleration in states:
            if any(not low <= angle <= high for angle, (low, high) in zip(q, arm.ARM_LIMITS[side])):
                raise arm.ArmPlanRejected("滚动轨迹超出关节硬限")
            if max(map(abs, velocity)) > MAX_JOINT_SPEED + 1e-8 or max(map(abs, acceleration)) > MAX_JOINT_ACCEL:
                raise LimitWindowUnavailable("滚动轨迹关节速度或加速度尚未收敛")
        for before, after in zip(states, states[1:]):
            if max(abs(a - b) / DT for a, b in zip(before[2], after[2])) > MAX_JOINT_JERK:
                raise LimitWindowUnavailable("滚动轨迹加速度衔接尚未收敛")
        poses = tuple(self._fk_at(side, body, q, params, verify_current) for q in positions)
        self._check_cartesian_rates(poses)
        return positions, poses

    def _solve_increment(self, side, feedback, linear, angular, orientation, params, verify):
        """Shorten unresolved local IK or an in-range branch jump without retrying hardware faults."""
        last = None
        start = feedback.whole_body[arm.ARM_SLICES[side]]
        angle_speed = norm(angular)
        # 从预测起点按 80 ms 的末端速度求局部目标，逆解不连续时逐级缩短。
        # 只重试指定的局部逆解问题，其他硬件或安全异常继续向上抛出。
        for scale in (1.0, 0.75, 0.5, 0.25, 0.125):
            verify()
            rotation = (arm._rotate_tcp(feedback.pose[3:], angular, angle_speed, angle_speed * IK_SPAN * scale)
                        if angle_speed else orientation)
            desired = tuple(p + v * IK_SPAN * scale for p, v in zip(feedback.pose[:3], linear)) + rotation
            try:
                goal, pose = self._solve_goal(side, feedback, desired, params, verify)
            except arm._JointStepTooLarge as error:
                last = error
                continue
            except arm._ArmFrameUnverified as error:
                if str(error) != "标定模型未得到可执行的连续逆解":
                    raise
                last = error
                continue
            # 解出的动作必须有可分辨的推进，末端实际移动方向也要与请求一致。
            if arm._unresolved_ik_step(start, goal, feedback.pose, pose):
                raise IncrementUnavailable("滚动输入低于连续逆解的推进分辨率")
            for actual, requested in zip(arm._tcp_delta(feedback.pose, pose), (linear, angular)):
                if any(requested) and sum(a * b for a, b in zip(actual, requested)) <= 0:
                    raise arm.ArmPlanRejected("滚动逆解的实际末端移动与请求方向不一致")
            self._adaptive_scale[side] = scale
            return goal, pose
        raise IncrementUnavailable("缩短滚动输入后仍无连续逆解") from last

    def _fit_limit_curve(self, side, anchor, q, v, acc, target):
        """Intersect a common target scale against the full transition/cruise/brake joint margin."""
        # 在有限尾段检查距关节硬限 0.002 rad 的余量，起点已靠近边界时允许从起点退出。
        # 余量检查网格为 4 ms，随后仍按硬限检查。
        # 全速不满足时所有关节共用缩放比例，保留各目标关节速度的相对比例。
        full = Curve(anchor, q, v, acc, target)
        bounds = tuple((min(low + LIMIT_MARGIN, angle), max(high - LIMIT_MARGIN, angle))
                       for angle, (low, high) in zip(q, arm.ARM_LIMITS[side]))
        times = tuple(anchor + i * DT / 2 for i in range(round((full.end - anchor) / (DT / 2)) + 1))
        positions = tuple(full.state(stamp)[0] for stamp in times)
        if all(all(low <= angle <= high for angle, (low, high) in zip(point, bounds)) for point in positions):
            return full, 1.0
        zero = Curve(anchor, q, v, acc, ZERO)
        first, last = 0.0, 1.0
        for stamp, point in zip(times, positions):
            for base, end, (low, high) in zip(zero.state(stamp)[0], point, bounds):
                delta = end - base
                if abs(delta) < 1e-12:
                    if not low - 1e-10 <= base <= high + 1e-10:
                        raise LimitWindowUnavailable("关节边界不足，只沿已核验尾段减速")
                    continue
                a, b = (low - base) / delta, (high - base) / delta
                first, last = max(first, min(a, b)), min(last, max(a, b))
                if first > last + 1e-9:
                    raise LimitWindowUnavailable("关节边界不足，只沿已核验尾段减速")
        if last < 0 or first > 1:
            raise LimitWindowUnavailable("关节边界不足，只沿已核验尾段减速")
        scale = min(1.0, last)
        return Curve(anchor, q, v, acc, tuple(rate * scale for rate in target)), scale

    def _candidate_curve(self, side, body, anchor, state, target, params, verify_current):
        """Fit one C2 reference without increasing requested speed or widening hard limits."""
        start, velocity, acceleration = state
        last = None
        # A slight common speed reduction can absorb FK curvature without making
        # a transition from a fast entry closer to that same excessive speed.
        softened = tuple(0.95 * value for value in target)
        transitions = (tuple(a + fraction * (b - a) for a, b in zip(velocity, target))
                       for fraction in (0.75, 0.5, 0.25, 0.1))
        # 尝试稍降目标速度或向当前速度靠拢，直到完整曲线通过约束。
        # 无法得到安全窗口时只保留已核验尾段，不扩大硬限。
        for desired in (target, softened, *transitions):
            try:
                curve, scale = self._fit_limit_curve(side, anchor, start, velocity, acceleration, desired)
                positions, poses = self._curve_samples(side, body, curve, params, verify_current)
            except LimitWindowUnavailable as error:
                last = error
                continue
            if scale < 0.999 and self.telemetry is not None and hasattr(self.telemetry, "limit"):
                self.telemetry.limit(scale)
            return curve, positions, poses
        raise last

    def prepare_curve(self, side, current, linear, angular, verify_current, check_native=True):
        """Check one predicted splice and the full braking tail on an explicit body snapshot."""
        # 从已发送参考预测未来接头，先检查其他关节及选中臂跟随状况。
        now = self.now()
        old = self._rolling.get(side)
        self._check_nonselected(side, current.whole_body)
        self._tracking(side, current.whole_body, old, now)
        # 旧段到达制动终点后不再当作运动接头，等待考虑最大滞后后的反馈再重新起步。
        if old is not None and old.end <= now:
            # A stopped reference is no longer a valid moving splice. Wait until
            # even the oldest possible matched feedback comes after its brake tail.
            stamps = self._feedback_times.get(side, (now,) * 7)
            if min(stamps) < old.end + TRACK_LAG:
                raise FrameBudgetExpired("等待有限尾段结束后的选臂实测")
            old = None
        # 左右臂各取全身向量中的七轴。初次以实测静止状态建线，续接时预测 48 ms 后的状态。
        # 将预测七轴放回全身快照，用标定模型正解作为局部逆解起点。
        part = arm.ARM_SLICES[side]
        timeline = old or Timeline(current.whole_body[part], now)
        anchor = now + LEAD
        state = timeline.state(anchor)
        start = state[0]
        body = current.whole_body[:part.start] + start + current.whole_body[part.stop:]
        params = self._planning_params()
        origin = self._fk_at(side, body, start, params, verify_current)
        if old is None:
            self._require_model_agreement(origin, current.pose, "滚动起步时标定模型与实测 TF 不一致")
        # 旋转输入更新姿态基准，纯平移期间保持首次记录的末端朝向。
        if any(angular):
            self._held_orientation.pop(side, None)
            orientation = origin[3:]
        else:
            if old is None:
                self._held_orientation[side] = origin[3:]
            orientation = self._held_orientation.setdefault(side, origin[3:])
        feedback = arm.ArmFeedback(body, origin, current.torso_xyz)
        goal, _ = self._solve_increment(side, feedback, linear, angular, orientation, params, verify_current)
        desired = tuple((end - begin) / IK_SPAN for begin, end in zip(start, goal))
        scale = min(1.0, MAX_JOINT_SPEED / max(1e-12, max(map(abs, desired))))
        target = tuple(rate * scale for rate in desired)
        curve, positions, poses = self._candidate_curve(side, body, anchor, state, target, params, verify_current)
        for pose in poses:
            arm._require_workspace(pose, current.torso_xyz)
        # 本机模型提供规划，原厂正解核对首尾，原厂路径检查覆盖旧段前缀和完整新段。
        # 每个采样末端也必须处于允许工作空间。
        if check_native:
            first = self._native_fk_at(side, body, start, params, verify_current)
            last = self._native_fk_at(side, body, positions[-1], params, verify_current)
            self._require_model_agreement(poses[0], first, "滚动轨迹起点原厂正解不一致")
            self._require_model_agreement(poses[-1], last, "滚动轨迹终点原厂正解不一致")
            prefix = (() if old is None else tuple(timeline.state(now + i * DT)[0]
                                                    for i in range(round(LEAD / DT))))
            self._check_joint_line(side, body, positions[-1], params, verify_current, samples=prefix + positions)
        return timeline.append(curve, now), curve, params

    def _check_nonselected(self, side, body, planning_body=None):
        """Invalidate an old or newly checked collision path if the other joints move."""
        # 碰撞结果依赖全身姿态，其他关节相对已认证或本次规划快照的偏移超过门槛时弃段。
        anchors = (self._certified_body.get(side), planning_body)
        if any(anchor is not None and self._other_joints_moved(side, anchor, body) for anchor in anchors):
            raise arm.ArmPlanRejected("碰撞检查使用的其他关节已改变，停止当前机械臂目标")

    def _first_point(self, side, curve, initial, latest, params, verify_current):
        """Verify post-acquisition measurements against the still first commanded point."""
        # 首次切控后等待七轴全部更新，再核对实测与首点的关节漂移和末端速度。
        # 切控前的旧反馈不能证明切换后首点仍安全。
        if self._feedback_stamps[side] < self._acquired_stamp[side]:
            raise arm._ArmFrameUnverified("等待控制器切换后采集的选臂反馈")
        measured = latest[arm.ARM_SLICES[side]]
        if any(abs(a - b) > arm.MAX_REBASE_DRIFT_RAD for a, b in zip(measured, curve.q)):
            raise arm._ArmFrameUnverified("首次滚动路点与切换后实测关节起点偏差过大")
        actual = self._fk_at(side, latest, measured, params, verify_current)
        command = self._fk_at(side, initial, curve.q, params, verify_current)
        self._check_cartesian_rates((actual, command))

    def _check_packet_positions(self, side, current, positions):
        """Recheck exact resampled SDK positions on the already certified body snapshot."""
        # 编码前对实际重采样点再验硬限、工作空间、相邻关节及笛卡尔速度。
        poses = []
        for joints in positions:
            if any(not low <= angle <= high for angle, (low, high) in zip(joints, arm.ARM_LIMITS[side])):
                raise arm.ArmPlanRejected("滚动发送点超出关节硬限")
            pose = arm._normalized_fk(self._model.pose(arm.SIDE_NAMES[side], current.whole_body, joints))
            arm._require_workspace(pose, current.torso_xyz)
            poses.append(pose)
        for first, last in zip(positions, positions[1:]):
            if any(abs(a - b) > MAX_JOINT_SPEED * DT + 1e-10 for a, b in zip(first, last)):
                raise LimitWindowUnavailable("滚动发送点超过相邻关节速度限值")
        self._check_cartesian_rates(poses)

    def _planning_verifier(self, verify_source, deadline):
        """Give native reads the earlier of the original source expiry and live splice deadline."""
        def verify():
            """Keep queued release and source expiry ahead of timing deferrals."""
            # 源帧失效和撤权优先，再限制厂家查询不能超过旧尾段或预测接头的截止时间。
            remaining = verify_source()
            if deadline is None:
                return remaining
            left = deadline - self.now()
            if left <= 0:
                raise FrameBudgetExpired("原厂核验超过预测接续窗口，本帧未下发")
            return left if remaining is None else min(left, remaining)

        return verify

    def _checked_query(self, verify_current, query, operation, params, **kwargs):
        """Treat a finished OEM timeout as a bounded deferral, retaining cancel precedence."""
        def checked():
            """Classify a timeout without swallowing native collision results or cancellation."""
            result = query()
            if result[0] == getattr(self._sdk.MotionStatus, "TIMEOUT", object()):
                verify_current()
                raise FrameBudgetExpired(f"原厂核验超时 {operation}")
            return result

        return super()._checked_query(verify_current, checked, operation, params, **kwargs)

    def _send_pose(self, side, current, linear, angular, verify_source):
        """Build, verify and publish at most one selected-arm batch from an original input."""
        self.ready(side, verify_source)
        self._check_rates(linear, angular)
        previous = self._rolling.get(side)
        started = self.now()
        old = previous if previous is not None and previous.end > started else None
        if previous is not None and old is None:
            self._require_owner(side, verify_source)
        # 留出一个点间隔及 4 ms 编码预算，超出窗口则本帧不发，旧段自行制动。
        deadline = min(old.end, started + LEAD - DT - ENCODE_TIME) if old is not None else None
        verify = self._planning_verifier(verify_source, deadline)
        try:
            timeline, curve, params = self.prepare_curve(side, current, linear, angular, verify)
        except (IncrementUnavailable, LimitWindowUnavailable, FrameBudgetExpired):
            self._candidate_failure.pop(side, None)
            raise
        except arm._ArmFrameUnverified as error:
            if max(norm(linear), norm(angular)) > 0.002:
                since = self._candidate_failure.setdefault(side, started)
                if started - since > 0.6:
                    raise arm.ArmPlanRejected(f"连续规划未恢复 {error}，松开 LB 回中后可重试") from error
            raise
        # 先完成路径检查，再申请控权、重读反馈并复核控制器和全身快照。
        trajectory = self._acquire(side, verify)
        latest = self._whole_body(side, verify)
        self._require_owner(side, verify)
        self._check_nonselected(side, latest, current.whole_body)
        self._tracking(side, latest, old, self.now())
        if old is None:
            self._first_point(side, curve, current.whole_body, latest, params, verify)
        send_at = self.now()
        if old is not None and send_at >= min(old.end, curve.stamp - DT):
            raise FrameBudgetExpired("原厂核验超过预测接续窗口，本帧未下发")
        # 首次起步的静止曲线可整体平移时间，已验证的关节几何不变。
        # 续接曲线必须保留预测接头时刻，过期就不能发送。
        if old is None:
            # Shift only a stationary curve whose absolute joint geometry already passed checks.
            curve = Curve(send_at + DT, curve.q, curve.v, curve.acc, curve.target)
            timeline = Timeline(curve.q, send_at).append(curve, send_at)
        count = max(2, math.ceil((timeline.end - send_at) / DT - 1e-9))
        positions = tuple(timeline.state(send_at + i * DT)[0] for i in range(1, count + 1))
        self._check_packet_positions(side, current, (timeline.state(send_at)[0],) + positions)
        # 按 8 ms 重采样并编码选中组的七轴点，最后再检查授权与编码耗时。
        # 只有 SDK 确认发送成功后，才把新时间线记作已发送参考。
        packet = native._encode_path(self._sdk, trajectory._names, positions)
        verify()
        if self.now() - send_at > ENCODE_TIME:
            raise FrameBudgetExpired("轨迹编码延迟，本帧未下发")
        status = self._robot.set_joint_commands_batch(packet)
        trajectory._check(status, "滚动轨迹发送", arm.ArmPlanRejected)
        self._rolling[side] = timeline
        self._certified_body.setdefault(side, current.whole_body)
        self._candidate_failure.pop(side, None)
        if self.telemetry is not None:
            self.telemetry.submitted += 1
            self.telemetry.seams += int(old is not None and old.end > send_at)
        verify_source()

    def send_pose(self, side, current, linear, angular, verify_current):
        """Run one rolling frame and report accepted/deferred counts on the injected instance."""
        telemetry = self.telemetry
        if telemetry is None:
            return self._send_pose(side, current, linear, angular, verify_current)
        telemetry.select(side)
        telemetry.plans += 1
        before = telemetry.submitted
        started = self.now()
        try:
            return self._send_pose(side, current, linear, angular, verify_current)
        except (arm._ArmFrameUnverified, arm.ArmPlanRejected, arm.ArmSourceExpired) as error:
            telemetry.failure(error)
            raise
        finally:
            telemetry.elapsed_ms.append((self.now() - started) * 1000)
            if telemetry.submitted == before:
                telemetry.deferred += 1
            telemetry.emit()
