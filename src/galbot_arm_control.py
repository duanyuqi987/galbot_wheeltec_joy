"""Bounded arm/TCP and gripper targets, independent of ROS and the physical SDK import."""

import math
import os
import time
from typing import NamedTuple

from galbot_joint_trajectory import (MAX_FIXED_POINT_COUNT, MAX_POINT_COUNT, MIN_PROGRESS_RAD,
                                     POINT_COUNT, POINT_SPACING_S, RAMP_FRACTION, CheckedPath,
                                     FixedPointExecutionError, ScopedJointTrajectory, TRAVEL_SECONDS,
                                     joint_positions)
from galbot_teleop_protocol import ARM_LEFT, ARM_NONE, ARM_RIGHT, COMMAND_TIMEOUT_NS
from galbot_torso_control import fresh_feedback


POSE_STEP_SECONDS = TRAVEL_SECONDS
# Leave room for the IK solution's tracking error below the actual step ceiling.
POSE_REQUEST_FRACTION = 0.90
MAX_POSE_DELTA = 0.002
MAX_ROTATION_DELTA = math.radians(0.5)
ARM_UPDATE_NS = 40_000_000
GRIPPER_STEP_SECONDS = 0.25
GRIPPER_MAX_STEP_M = 0.0025
GRIPPER_UPDATE_NS = 50_000_000
FEEDBACK_TIMEOUT_MS = 30
SIDE_NAMES = {ARM_LEFT: "left_arm", ARM_RIGHT: "right_arm"}
# G1 v2.2 limit_plb/limit_pub of the installed per-arm PVT controllers.
ARM_LIMITS = {
    ARM_LEFT: ((-3.00432619, 3.00432619), (-1.608062789, 1.608062789),
               (-2.916972222, 2.916972222), (-2.567993878, 1.869862177),
               (-2.916972222, 2.916972222), (-0.822664626, 0.735398163),
               (-1.538202778, 1.538202778)),
    ARM_RIGHT: ((-3.00432619, 3.00432619), (-1.608062789, 1.608062789),
                (-2.916972222, 2.916972222), (-1.869862177, 2.567993878),
                (-2.916972222, 2.916972222), (-0.735398163, 0.822664626),
                (-1.538202778, 1.538202778)),
}
# Gross plausibility bound relative to the arm groups' parent, torso_base_link.
MAX_TORSO_RADIUS_M = 1.0
GRIPPER_LIMITS = (0.0, 0.10)
GRIPPER_FEEDBACK_TOLERANCE_M = 0.0001
GRIPPER_EFFORT = 5.0
MOTION_TIMEOUT_S = 0.2
# Fixed SDK G1 RobotStates order, independent of the order of joint feedback.
WHOLE_BODY_NAMES = tuple(f"{chain}_joint{i}"
                         for chain, count in (("leg", 5), ("head", 2),
                                              ("left_arm", 7), ("right_arm", 7))
                         for i in range(1, count + 1))
ARM_SLICES = {ARM_LEFT: slice(7, 14), ARM_RIGHT: slice(14, 21)}
BASE_IDENTITY = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
MAX_JOINT_STEP_RAD = 0.02
MAX_OTHER_JOINT_DRIFT_RAD = 0.002
MAX_SELECTED_JOINT_DRIFT_RAD = 0.003
# Bound the small joint-feedback variation on a stationary G1 (measured peak 118.7 µrad).
MAX_REBASE_DRIFT_RAD = 0.000125
# Keep a margin above the observed stationary FK/TF discrepancy of 0.0924 mm and 0.01046°.
MAX_START_TCP_DRIFT_M = 0.00015
MAX_START_TCP_DRIFT_RAD = math.radians(0.025)
FK_POSITION_ERROR_M = 0.0008
FK_ROTATION_ERROR_RAD = math.radians(0.3)
INACTIVE_TRANSLATION_M = 0.00015
INACTIVE_ROTATION_RAD = math.radians(0.05)
WAYPOINT_DIRECTION_NOISE = (0.000001, math.radians(0.001))
POINT_LINEAR_M = (0.020, 0.005)
POINT_ANGULAR_RAD = (math.radians(3), math.radians(0.8))
POINT_LINEAR_MPS = (0.060, 0.020)
POINT_ANGULAR_RADPS = (math.radians(15), math.radians(5))
POINT_JOINT_TRAVEL_RAD = 0.16
POINT_JOINT_SPEED_RADPS = 0.30
POINT_IK_LINEAR_M = 0.0018
POINT_IK_ANGULAR_RAD = math.radians(0.45)
POINT_COLLISION_COUNT = 9
POINT_CORRIDOR_M = (0.0015, 0.0004)
POINT_CORRIDOR_RAD = (math.radians(0.35), math.radians(0.15))
POINT_ENDPOINT_M = (0.0004, 0.00015)
POINT_ENDPOINT_RAD = (math.radians(0.06), math.radians(0.025))


class ArmPlanRejected(RuntimeError):
    """Reject an unsafe or unsolved arm target without invalidating the body transport."""


class ArmSourceExpired(RuntimeError):
    """Revoke one arm epoch whose original input expired while IPC stayed connected."""


class _JointStepTooLarge(ArmPlanRejected):
    """Report a finite in-range IK solution that moved too far from its seed."""


class _MeasuredJointLimit(ArmPlanRejected):
    """A physical selected arm angle is outside the configured hard stop."""


class _StaleArmFeedback(RuntimeError):
    """A position timestamp does not describe the current control window."""


class _ArmFrameUnverified(Exception):
    """Drop one calibrated frame without revoking the next valid arm request."""


class ArmFeedback(NamedTuple):
    """Validated whole-body joints, selected TCP, and physical torso reference."""

    whole_body: tuple
    pose: tuple
    torso_xyz: tuple


class GripperGoal(NamedTuple):
    """Remember the submitted direction, aperture, and feedback barrier across LB cycles."""

    width: float
    rate: float
    feedback_floor_ns: int


def measured_pose(transform, wall_ns):
    """Validate a fresh TCP pose and normalize its xyzw quaternion."""
    pose, stamp_ns = transform
    if len(pose) != 7 or not all(math.isfinite(component) for component in pose):
        raise RuntimeError("TCP 位姿必须包含七个有限数值")
    if not fresh_feedback(stamp_ns, wall_ns):
        raise _StaleArmFeedback("TCP 位姿反馈时间戳异常或过期")
    q = pose[3:]
    norm = math.hypot(*q)
    if not 0.99 <= norm <= 1.01:
        raise RuntimeError("TCP 姿态四元数未归一化")
    return (*pose[:3], *(component / norm for component in q))


def _local_rotation(quaternion, rates):
    """Compose a bounded angular step on the right, in local TCP axes."""
    norm = math.hypot(*rates)
    if not norm:
        return quaternion
    angle = POSE_REQUEST_FRACTION * min(MAX_ROTATION_DELTA, norm * POSE_STEP_SECONDS)
    return _rotate_tcp(quaternion, rates, norm, angle)


def _rotate_tcp(quaternion, axis, norm, angle):
    """Compose an angle about the provided local TCP axis onto the base-relative pose."""
    factor = math.sin(angle * 0.5) / norm
    dx, dy, dz = (value * factor for value in axis)
    dw = math.cos(angle * 0.5)
    x, y, z, w = quaternion
    return (
        w * dx + x * dw + y * dz - z * dy,
        w * dy - x * dz + y * dw + z * dx,
        w * dz + x * dy - y * dx + z * dw,
        w * dw - x * dx - y * dy - z * dz,
    )


def pose_target(pose, linear, angular):
    """Generate a small base-frame translation or local rotation from actual feedback."""
    norm = math.hypot(*linear)
    horizon = POSE_REQUEST_FRACTION * min(POSE_STEP_SECONDS, MAX_POSE_DELTA / norm) if norm else 0.0
    xyz = tuple(position + rate * horizon for position, rate in zip(pose[:3], linear))
    return (*xyz, *_local_rotation(pose[3:], angular))


def checked_joint_feedback(states, limits, wall_ns):
    """Check every expected joint once, its timestamp, position, and validated bounds."""
    positions = {}
    for state in states:
        name = state.joint_name
        if name not in limits or name in positions:
            raise RuntimeError("手臂关节反馈重复或包含未知关节")
        if not fresh_feedback(state.timestamp_ns, wall_ns):
            raise _StaleArmFeedback(f"手臂关节 {name} 反馈时间戳异常或过期")
        lower, upper = limits[name]
        if not math.isfinite(state.position) or not lower <= state.position <= upper:
            raise _MeasuredJointLimit(f"手臂关节 {name} 实测角度超出许可范围")
        positions[name] = state.position
    if set(positions) != set(limits):
        raise RuntimeError("手臂关节反馈缺失")
    return positions


def _bounded_gripper_width(width, lower, upper):
    """Clip small endpoint measurement errors to the unchanged gripper command limits."""
    tolerance = GRIPPER_FEEDBACK_TOLERANCE_M
    if not math.isfinite(width) or not lower - tolerance <= width <= upper + tolerance:
        raise RuntimeError("夹爪实测开度超出验证范围")
    return max(lower, min(upper, width))


def gripper_target(width, rate, lower, upper):
    """Compute the bounded rolling target from measured aperture and proportional speed."""
    width = _bounded_gripper_width(width, lower, upper)
    if not math.isfinite(rate):
        raise RuntimeError("夹爪速度必须为有限数值")
    step = math.copysign(min(abs(rate) * GRIPPER_STEP_SECONDS, GRIPPER_MAX_STEP_M), rate)
    target = max(lower, min(upper, width + step))
    return target if target != width else None


def check_candidate_joints(solution, arm, current):
    """Require exactly the selected chain, finite configured angles and a small joint step."""
    side = SIDE_NAMES[arm]
    if not isinstance(solution, dict) or set(solution) != {side}:
        raise RuntimeError("手臂逆解返回了错误的控制组")
    candidate = solution[side]
    if not isinstance(candidate, (list, tuple)) or len(candidate) != 7:
        raise RuntimeError("手臂逆解必须包含七个关节角度")
    for proposed, (lower, upper) in zip(candidate, ARM_LIMITS[arm]):
        if isinstance(proposed, bool) or not isinstance(proposed, (int, float)):
            raise RuntimeError("手臂逆解包含无效关节角度")
        if not math.isfinite(proposed):
            raise ArmPlanRejected("手臂逆解包含非有限关节角度")
        if not lower <= proposed <= upper:
            raise ArmPlanRejected("手臂逆解超过关节硬限")
    if any(abs(proposed - previous) > MAX_JOINT_STEP_RAD
           for proposed, previous in zip(candidate, current)):
        raise _JointStepTooLarge("手臂逆解超过关节单步范围")
    return tuple(candidate)


def _within_pose_delta(first, second, max_translation, max_rotation):
    """Compare position and shortest-angle distances for validated unit-quaternion poses."""
    distance = math.hypot(*(a - b for a, b in zip(first[:3], second[:3])))
    alignment = abs(sum(a * b for a, b in zip(first[3:], second[3:])))
    return (distance <= max_translation + 1e-9 and
            alignment >= math.cos((max_rotation + 1e-8) / 2))


def verify_pose_delta(first, second, max_translation, max_rotation, error):
    """Reject a position or angle outside the caller's existing bound."""
    if not _within_pose_delta(first, second, max_translation, max_rotation):
        raise ArmPlanRejected(error)


def _normalized_fk(pose):
    """Validate and normalize a finite position and quaternion returned by native FK."""
    if len(pose) != 7 or not all(math.isfinite(value) for value in pose):
        raise RuntimeError("手臂候选正解位姿不完整")
    norm = math.hypot(*pose[3:])
    if not 0.99 <= norm <= 1.01:
        raise RuntimeError("手臂候选正解姿态未归一化")
    return (*pose[:3], *(value / norm for value in pose[3:]))


def verify_candidate_pose(pose, desired):
    """Require that the normalized native FK agrees with the intended TCP target."""
    normalized = _normalized_fk(pose)
    verify_pose_delta(normalized, desired, FK_POSITION_ERROR_M, FK_ROTATION_ERROR_RAD,
                      "手臂逆解的正解校验超过位姿误差限制")
    return normalized


def _within_hard_step(candidate, current):
    """Check the unchanged absolute Cartesian step against the provided reference."""
    return _within_pose_delta(candidate, current, MAX_POSE_DELTA, MAX_ROTATION_DELTA)


def verify_actual_pose_step(candidate, current, *, phase="实际步长"):
    """Enforce the hard Cartesian step and identify the failing reference in diagnostics."""
    if not _within_hard_step(candidate, current):
        translation, rotation = _tcp_delta(current, candidate)
        raise ArmPlanRejected(f"手臂候选末端相对实测位姿超过单步范围（{phase}，"
                              f"{math.hypot(*translation) * 1000:.3f} mm / "
                              f"{math.degrees(math.hypot(*rotation)):.4f}°）")


def _verify_fk_feedback(model, physical):
    """Check agreement of two physical baselines without treating their fixed bias as motion."""
    verify_pose_delta(model, physical, FK_POSITION_ERROR_M, FK_ROTATION_ERROR_RAD,
                      "手臂同关节样本的正解与实测 TF 偏差超限")


def _in_workspace(xyz, torso_xyz):
    """Check the measured torso-relative workspace using a physical position."""
    return math.hypot(*(value - torso for value, torso in zip(xyz, torso_xyz))) <= MAX_TORSO_RADIUS_M


def _require_workspace(xyz, torso_xyz):
    """Reject physical workspace boundary violations before native output."""
    if not _in_workspace(xyz, torso_xyz):
        raise ArmPlanRejected("手臂末端超出相对躯干的工作范围")


def _tcp_delta(before, after):
    """Return base-frame displacement and shortest local rotation vectors between two poses."""
    x, y, z, w = before[3:]
    a, b, c, d = after[3:]
    relative = (w * a - x * d - y * c + z * b, w * b + x * c - y * d - z * a,
                w * c - x * b + y * a - z * d)
    scalar = x * a + y * b + z * c + w * d
    norm = math.hypot(*relative)
    factor = math.copysign(2.0 * math.atan2(norm, abs(scalar)) / norm, scalar) if norm else 0.0
    return (tuple(new - old for old, new in zip(before[:3], after[:3])),
            tuple(axis * factor for axis in relative))


def _tcp_intent_error(before, after, rates):
    """Describe opposite motion or excursion in an uncommanded TCP component."""
    for change, request, inactive in zip(_tcp_delta(before, after), rates,
                                         (INACTIVE_TRANSLATION_M, INACTIVE_ROTATION_RAD)):
        if any(request):
            if sum(delta * command for delta, command in zip(change, request)) <= 0.0:
                return "手臂实测正解方向与请求不一致"
        elif math.hypot(*change) > inactive + 1e-9:
            return "手臂未请求的末端分量发生漂移"
    return None


def _unresolved_ik_step(seed, joints, origin, target):
    """Recognize native quantization only when both the joint and full TCP changes are tiny."""
    return (all(abs(new - old) <= MIN_PROGRESS_RAD for old, new in zip(seed, joints)) and
            all(math.hypot(*change) <= noise for change, noise in
                zip(_tcp_delta(origin, target), WAYPOINT_DIRECTION_NOISE)))


def _rate_ratio(before, after, rates, duration):
    """Compare actual model displacement and angle to the live request's timed budgets."""
    inactive = (INACTIVE_TRANSLATION_M, INACTIVE_ROTATION_RAD)
    result = 0.0
    for change, request, tolerance in zip(_tcp_delta(before, after), rates, inactive):
        speed = math.hypot(*request) or tolerance / TRAVEL_SECONDS
        result = max(result, math.hypot(*change) / (speed * duration))
    return result


def _opposes_waypoint_request(before, after, rates):
    """Ignore only a tiny projection error when checking each sampled TCP direction."""
    for change, request, noise in zip(_tcp_delta(before, after), rates, WAYPOINT_DIRECTION_NOISE):
        forward = sum(delta * speed for delta, speed in zip(change, request))
        if forward < -noise * math.hypot(*request):
            return True
    return False


def _matches_path_timing(path, first, last, rates):
    """Check the movement between explicit endpoints under the segment's existing time budget."""
    duration = TRAVEL_SECONDS * ((len(path.positions) - 1) / (POINT_COUNT - 1))
    return (_tcp_intent_error(first, last, rates) is None and
            _rate_ratio(first, last, rates, duration) <= 1.0 + 1e-8)


def _defer_arm_path(trajectory, measured, verify_current):
    """Discard a transient mismatch and keep a persistent bad start isolated to the arm."""
    if not trajectory.defer(measured, verify_current):
        raise ArmPlanRejected("手臂实测起点持续无法匹配")


def _timed_count(count, ratio):
    """Scale peak speed by more 8 ms intervals while preserving a hard 200 ms horizon."""
    needed = 1 + math.ceil((count - 1) * max(1.0, ratio) - 1e-8)
    if needed > MAX_POINT_COUNT:
        raise ArmPlanRejected("手臂实际末端速度超出有限轨迹时标")
    return needed


def _seam_pose(before, after, fraction):
    """Interpolate between the two checked TCP sample poses adjacent to a live splice."""
    sign = -1.0 if sum(a * b for a, b in zip(before[3:], after[3:])) < 0 else 1.0
    xyz = tuple(a + (b - a) * fraction for a, b in zip(before[:3], after[:3]))
    quaternion = tuple(a + (sign * b - a) * fraction for a, b in zip(before[3:], after[3:]))
    norm = math.hypot(*quaternion)
    return (*xyz, *(component / norm for component in quaternion))


def _safe_step_fraction(model_origin, measured, endpoint):
    """Calculate how far an intended or solved endpoint fits measured clearance."""
    if _within_hard_step(endpoint, measured):
        return 1.0
    lower, upper = 0.0, 1.0
    for _ in range(20):
        fraction = (lower + upper) * 0.5
        if _within_hard_step(_seam_pose(model_origin, endpoint, fraction), measured):
            lower = fraction
        else:
            upper = fraction
    return lower * POSE_REQUEST_FRACTION


def _fit_requested_step(model_origin, measured, desired):
    """Shorten the original intent using the available measured clearance."""
    scale = _safe_step_fraction(model_origin, measured, desired)
    return desired if scale == 1.0 else _seam_pose(model_origin, desired, scale)


def _project_from_measured(point, feedback, model_origin):
    """Project an already checked model displacement onto the physical workspace origin."""
    return tuple(actual + target - reference
                 for actual, target, reference in zip(feedback.pose[:3], point[:3], model_origin[:3]))


def _point_target(origin, linear, angular, fine):
    """Use joystick direction to choose one fixed displacement and TCP orientation."""
    distance = math.hypot(*linear)
    angle = math.hypot(*angular)
    if bool(distance) == bool(angle):
        raise ArmPlanRejected("手臂点按需要独占平移或局部旋转方向")
    if distance:
        xyz = tuple(value + axis * POINT_LINEAR_M[fine] / distance
                    for value, axis in zip(origin[:3], linear))
        return (*xyz, *origin[3:])
    return (*origin[:3], *_rotate_tcp(origin[3:], angular, angle, POINT_ANGULAR_RAD[fine]))


def _point_corridor_error(actual, requested):
    """Measure distance from a finite Cartesian or orientation segment, allowing natural arcs."""
    length2 = sum(value * value for value in requested)
    fraction = 0.0
    if length2:
        fraction = min(1.0, max(0.0, sum(a * b for a, b in zip(actual, requested)) / length2))
    return math.hypot(*(a - fraction * b for a, b in zip(actual, requested)))


def _point_check_endpoint(origin, goal, requested, fine):
    """Confirm the relative native or calibrated endpoint matches the selected displacement."""
    for actual, expected, tolerance in zip(_tcp_delta(origin, goal), requested,
                                            (POINT_ENDPOINT_M[fine], POINT_ENDPOINT_RAD[fine])):
        if math.hypot(*(a - b for a, b in zip(actual, expected))) > tolerance:
            raise ArmPlanRejected("手臂点按端点与请求的位移或转角不符")


def _point_rate_ratio(first, second, fine):
    """Compare the two 8 ms TCP displacement and angle norms with both speed limits."""
    linear, angular = _tcp_delta(first, second)
    return max(math.hypot(*linear) / (POINT_LINEAR_MPS[fine] * POINT_SPACING_S),
               math.hypot(*angular) / (POINT_ANGULAR_RADPS[fine] * POINT_SPACING_S))


class IkPvtBackend:
    """Plan with collision checks from explicit feedback, then submit one arm's joint segment."""

    def __init__(self, robot, sdk, wall_clock, grip_effort=GRIPPER_EFFORT, *,
                 clock=time.monotonic_ns, model=None):
        """Store bindings and track scopes without contacting physical controllers."""
        if not 0 < grip_effort <= GRIPPER_EFFORT:
            raise ValueError("夹爪力矩配置超出遥控许可范围")
        self._grip_effort = grip_effort
        self._robot = robot
        self._sdk = sdk
        self._wall_clock = wall_clock
        self._model = model
        self._motion = None
        self._active = ARM_NONE
        self._point_body = None
        self._trajectories = {
            arm: ScopedJointTrajectory(robot, sdk, clock, side, f"{side}_pvt_ctrl",
                                       WHOLE_BODY_NAMES[ARM_SLICES[arm]], plan_ahead=True)
            for arm, side in SIDE_NAMES.items()
        }
        self._tool_history = {}
        self._owned_tools = set()

    def _check(self, status, operation):
        """Require SDK acceptance of an individual controller or target write."""
        if status != self._sdk.ControlStatus.SUCCESS:
            raise RuntimeError(f"{operation}失败 {status!r}")

    def _checked_query(self, verify_current, query, operation, params, rejected_statuses=()):
        """Bound planner calls by remaining source time and distinguish target rejection."""
        remaining = verify_current()
        if remaining is not None:
            params.set_timeout(min(MOTION_TIMEOUT_S, remaining))
        status, value = query()
        verify_current()
        if status in rejected_statuses:
            raise ArmPlanRejected(f"{operation}拒绝本次目标 {status!r}")
        if status != self._sdk.MotionStatus.SUCCESS:
            raise RuntimeError(f"{operation}失败 {status!r}")
        return value

    def prepare(self):
        """Connect the planner read-only before the SDK announces command readiness."""
        self._ensure_motion(lambda: None)

    def _ensure_motion(self, verify_current):
        """Set up the planning client without altering a physical control mode."""
        if self._motion is not None:
            return
        verify_current()
        motion = self._sdk.GalbotMotion.get_instance(self._sdk.MachineType.G1)
        verify_current()
        if motion is None or not motion.init():
            raise RuntimeError("银河运动规划 SDK 初始化失败")
        verify_current()
        self._motion = motion

    def _transform(self, frame, verify_current):
        """Read recent base-relative TF and check its age against the physical clock."""
        verify_current()
        transform = self._robot.get_transform("base_link", frame, 0, FEEDBACK_TIMEOUT_MS)
        verify_current()
        try:
            return measured_pose(transform, self._wall_clock())
        except _StaleArmFeedback as error:
            if self._model is None:
                raise
            raise _ArmFrameUnverified(str(error)) from error

    def _whole_body(self, arm, verify_current):
        """Read all 21 timestamped positions and validate the selected arm's limits."""
        limits = dict.fromkeys(WHOLE_BODY_NAMES, (-math.inf, math.inf))
        limits.update(zip(WHOLE_BODY_NAMES[ARM_SLICES[arm]], ARM_LIMITS[arm]))
        verify_current()
        states = self._robot.get_joint_states(joint_names=list(WHOLE_BODY_NAMES))
        verify_current()
        try:
            positions = checked_joint_feedback(states, limits, self._wall_clock())
        except _StaleArmFeedback as error:
            if self._model is None:
                raise
            raise _ArmFrameUnverified(str(error)) from error
        return tuple(positions[name] for name in WHOLE_BODY_NAMES)

    def read_pose(self, arm, verify_current):
        """Collect a validated whole-body state before switching a physical controller."""
        self._ensure_motion(verify_current)
        whole_body = self._whole_body(arm, verify_current)
        torso_xyz = self._transform("torso_base_link", verify_current)[:3]
        pose = self._transform(f"{SIDE_NAMES[arm]}_end_effector_mount_link", verify_current)
        return ArmFeedback(whole_body, pose, torso_xyz)

    def _robot_state(self, whole_body):
        """Encode explicit SDK feedback at an identity base in the local planning frame."""
        state = self._sdk.RobotStates()
        state.whole_body_joint = list(whole_body)
        state.base_state = list(BASE_IDENTITY)
        return state

    def _planning_params(self):
        """Create a bounded read-only native planning request, without enabling execution."""
        params = self._sdk.Parameter()
        params.set_direct_execute(False)
        params.set_blocking(False)
        params.set_timeout(MOTION_TIMEOUT_S)
        params.set_check_collision(True)
        return params

    def _solve_goal(self, arm, feedback, desired, params, verify_current):
        """Read a bounded IK goal and confirm its FK against the requested endpoint."""
        whole_body = feedback.whole_body
        current = whole_body[ARM_SLICES[arm]]
        side = SIDE_NAMES[arm]
        if self._model is not None:
            verify_current()
            candidate = self._model.solve(side, whole_body, desired, ARM_LIMITS[arm],
                                          MAX_JOINT_STEP_RAD, verify_current)
            verify_current()
            if candidate is None:
                raise _ArmFrameUnverified("标定模型未得到可执行的连续逆解")
            solution = {side: candidate}
        else:
            initial = self._robot_state(whole_body)
            solution = self._checked_query(
                verify_current,
                lambda: self._motion.inverse_kinematics_by_state(
                    list(desired), [side], target_frame="EndEffector", reference_frame="base_link",
                    reference_robot_states=initial, enable_collision_check=True, params=params),
                "手臂逆解", params,
                rejected_statuses=(self._sdk.MotionStatus.FAULT,),
            )
        joints = check_candidate_joints(solution, arm, current)
        pose = self._fk_at(arm, whole_body, joints, params, verify_current)
        return joints, verify_candidate_pose(pose, desired)

    def _plan(self, arm, feedback, model_origin, desired, rates, params, verify_current, *,
              allow_retry=True, check_collision=True):
        """Allow one shorter solve for an in-range branch jump or insufficient TF clearance."""
        retry_scale = 1.0
        try:
            joints, target = self._solve_goal(arm, feedback, desired, params, verify_current)
        except _JointStepTooLarge:
            if not allow_retry:
                raise
            retry_scale = 0.5
            shortened = _seam_pose(model_origin, desired, retry_scale)
            joints, target = self._solve_goal(arm, feedback, shortened, params, verify_current)
        verify_actual_pose_step(target, model_origin, phase="候选端点对同快照 FK")
        if (allow_retry and retry_scale == 1.0 and not _within_hard_step(target, feedback.pose) and
                _tcp_intent_error(model_origin, target, rates) is None):
            if check_collision:
                self._check_joint_line(arm, feedback.whole_body, joints, params, verify_current)
            retry_scale = _safe_step_fraction(model_origin, feedback.pose, target)
            shortened = _seam_pose(model_origin, desired, retry_scale)
            joints, target = self._solve_goal(arm, feedback, shortened, params, verify_current)
            verify_actual_pose_step(target, model_origin, phase="缩步端点对同快照 FK")
        verify_actual_pose_step(target, feedback.pose, phase="候选端点对规划 TF")
        if check_collision:
            self._check_joint_line(arm, feedback.whole_body, joints, params, verify_current)
        return joints, target, retry_scale

    def _check_joint_line(self, arm, whole_body, goal, params, verify_current, *, samples=None):
        """Check the planned whole-body collision states without commanding the SDK."""
        part = ARM_SLICES[arm]
        fixed_point = samples is not None
        if samples is None:
            start = whole_body[part]
            middle = tuple((initial + end) * 0.5 for initial, end in zip(start, goal))
            samples = (start, middle, goal)
        states = [self._robot_state(whole_body[:part.start] + sample + whole_body[part.stop:])
                  for sample in samples]
        collisions = self._checked_query(
            verify_current,
            lambda: self._motion.check_collision(states, True, params),
            "手臂路径碰撞检查", params,
            rejected_statuses=(self._sdk.MotionStatus.FAULT,) if self._model is not None else (),
        )
        if (not isinstance(collisions, (list, tuple)) or len(collisions) != len(states) or
                any(type(collision) is not bool for collision in collisions)):
            error = ArmPlanRejected if fixed_point else RuntimeError
            raise error("手臂路径碰撞检查返回的数据无效")
        if any(collisions):
            if fixed_point:
                raise ArmPlanRejected("手臂点按执行路径存在模型碰撞")
            raise ArmPlanRejected("手臂当前点、中点或目标点存在模型碰撞")

    def _verified_path(self, arm, current, model_origin, goal, target, params, rates,
                       verify_current, *, replacing):
        """FK-check the exact 8 ms command grid and try one finite retiming if necessary."""
        origin = current.whole_body[ARM_SLICES[arm]]
        count = _timed_count(POINT_COUNT, _rate_ratio(model_origin, target, rates, TRAVEL_SECONDS))
        poses = {goal: target, origin: model_origin}
        entry = 1.0 if replacing else None
        for _ in range(2):
            positions = joint_positions(origin, goal, entry=entry, point_count=count)
            for sample in positions:
                if sample not in poses:
                    poses[sample] = self._fk_at(arm, current.whole_body, sample, params, verify_current)
            path = tuple(poses[sample] for sample in positions)
            ratio = self._path_rate_ratio(path, current, model_origin, rates)
            if ratio <= 1.0 + 1e-8:
                return CheckedPath(positions, path)
            # A changed grid can reveal a steeper interval between the old sampled points.
            count = min(MAX_POINT_COUNT, _timed_count(count, ratio) + 1)
        raise ArmPlanRejected("手臂实际末端轨迹超过请求速度")

    def _fk_at(self, arm, whole_body, joints, params, verify_current):
        """Evaluate the calibrated waypoint locally, or use native FK for the legacy diagnostic."""
        if self._model is None:
            return self._native_fk_at(arm, whole_body, joints, params, verify_current)
        verify_current()
        pose = self._model.pose(SIDE_NAMES[arm], whole_body, joints)
        verify_current()
        return _normalized_fk(pose)

    def _native_fk_at(self, arm, whole_body, joints, params, verify_current):
        """Query native FK once for an explicit whole-body anchor or endpoint."""
        body = list(whole_body)
        body[ARM_SLICES[arm]] = joints
        state = self._robot_state(body)
        frame = f"{SIDE_NAMES[arm]}_end_effector_mount_link"
        pose = self._checked_query(
            verify_current,
            lambda: self._motion.forward_kinematics_by_state(frame, state, "base_link", params),
            "手臂路点正解", params,
            rejected_statuses=(self._sdk.MotionStatus.FAULT,) if self._model is not None else (),
        )
        return _normalized_fk(pose)

    @staticmethod
    def _path_rate_ratio(path, feedback, model_origin, rates):
        """Bound every modeled waypoint and all actual adjacent 8 ms displacement samples."""
        for point in path:
            verify_actual_pose_step(point, feedback.pose, phase="规划路点对规划 TF")
            verify_actual_pose_step(point, model_origin, phase="规划路点对规划 FK")
            motion = _tcp_delta(model_origin, point)
            _require_workspace((actual + delta for actual, delta in zip(feedback.pose, motion[0])),
                               feedback.torso_xyz)
            for delta, rate, limit in zip(motion, rates,
                                          (INACTIVE_TRANSLATION_M, INACTIVE_ROTATION_RAD)):
                if not any(rate) and math.hypot(*delta) > limit + 1e-9:
                    raise ArmPlanRejected("手臂未请求的末端分量发生漂移")
        peak = 0.0
        for first, second in zip(path, path[1:]):
            if _opposes_waypoint_request(first, second, rates):
                raise ArmPlanRejected("手臂实际末端路点方向与请求不一致")
            peak = max(peak, _rate_ratio(first, second, rates, POINT_SPACING_S))
        return peak

    def ready(self, arm, verify_current):
        """Check the selected segment before performing any new arm planning or readback."""
        if self._active not in (ARM_NONE, arm):
            raise RuntimeError("切换手臂前必须保持旧控制组的实测位置")
        return self._trajectories[arm].ready(verify_current)

    def point_ready(self, arm, verify_current):
        """Observe only this selected finite path, leaving transport failures distinct."""
        if self._active not in (ARM_NONE, arm):
            raise ArmPlanRejected("切换手臂前必须保持旧控制组的实测位置")

        def measured():
            """Validate the active point's nonselected collision anchor and selected progress."""
            body = self._whole_body(arm, verify_current)
            if self._point_body is not None and self._other_joints_moved(arm, self._point_body, body):
                raise ArmPlanRejected("点按执行期间非选中关节已离开碰撞检查起点")
            return body[ARM_SLICES[arm]]

        try:
            return self._trajectories[arm].fixed_point_ready(verify_current, measured)
        except (FixedPointExecutionError, _StaleArmFeedback, _ArmFrameUnverified) as error:
            raise ArmPlanRejected(str(error)) from error

    def _point_goal(self, arm, feedback, origin, desired, params, verify_current):
        """Find a nearby branch using bounded local IK seeds from consecutive substeps."""
        part = ARM_SLICES[arm]
        body = feedback.whole_body
        start = body[part]
        travel, rotation = _tcp_delta(origin, desired)
        count = math.ceil(max(math.hypot(*travel) / POINT_IK_LINEAR_M,
                              math.hypot(*rotation) / POINT_IK_ANGULAR_RAD))
        for index in range(1, count + 1):
            target = _seam_pose(origin, desired, index / count)
            joints, pose = self._solve_goal(arm, feedback._replace(whole_body=body), target,
                                            params, verify_current)
            if any(abs(goal - initial) > POINT_JOINT_TRAVEL_RAD for goal, initial in zip(joints, start)):
                raise ArmPlanRejected("手臂点按超过关节总步进范围")
            body = body[:part.start] + joints + body[part.stop:]
        return joints, pose

    @staticmethod
    def _point_joint_ratio(first, second):
        """Check peak axis velocity for an adjacent pair of exact command samples."""
        return max(abs(a - b) for a, b in zip(first, second)) / (POINT_JOINT_SPEED_RADPS * POINT_SPACING_S)

    def _point_path(self, arm, feedback, origin, goal, limits, params, verify_current):
        """Time and verify every waypoint of the single joint line before native collision checks."""
        joints, endpoint = goal
        requested, fine = limits
        start = feedback.whole_body[ARM_SLICES[arm]]
        interval_time = max(_point_rate_ratio(origin, endpoint, fine), self._point_joint_ratio(start, joints))
        count = max(POINT_COLLISION_COUNT, 1 + math.ceil(interval_time / (1 - RAMP_FRACTION)))
        poses = {start: origin, joints: endpoint}
        for _ in range(3):
            if count > MAX_FIXED_POINT_COUNT:
                break
            samples = joint_positions(start, joints, point_count=count)
            for sample in samples:
                if sample not in poses:
                    poses[sample] = self._fk_at(arm, feedback.whole_body, sample, params, verify_current)
            path = CheckedPath(samples, tuple(poses[sample] for sample in samples))
            peak = self._verify_point_samples(path, feedback, origin, requested, fine)
            if peak <= 1.0 + 1e-8:
                return path
            count = 2 + math.ceil((count - 1) * peak)
        raise ArmPlanRejected("手臂点按实际关节或末端速度超出有限轨迹时标")

    def _verify_point_samples(self, path, feedback, origin, requested, fine):
        """Allow bounded natural arcs, checking every actual 8 ms command interval."""
        budgets = (POINT_CORRIDOR_M[fine], POINT_CORRIDOR_RAD[fine])
        for pose in path.poses:
            _require_workspace(_project_from_measured(pose, feedback, origin), feedback.torso_xyz)
            if any(_point_corridor_error(delta, intent) > limit
                   for delta, intent, limit in zip(_tcp_delta(origin, pose), requested, budgets)):
                raise ArmPlanRejected("手臂点按执行路径偏离请求位移或握持姿态")
        linear_ratio = max(_point_rate_ratio(a, b, fine) for a, b in zip(path.poses, path.poses[1:]))
        joint_ratio = max(self._point_joint_ratio(a, b) for a, b in zip(path.positions, path.positions[1:]))
        return max(linear_ratio, joint_ratio)

    def _check_point_native(self, arm, feedback, path, requested, fine, params, verify_current):
        """Compare native FK endpoints and collision-check nine distributed submitted samples."""
        positions, poses = path
        first = self._native_fk_at(arm, feedback.whole_body, positions[0], params, verify_current)
        last = self._native_fk_at(arm, feedback.whole_body, positions[-1], params, verify_current)
        self._require_model_agreement(poses[0], first, "点按标定与厂家起点正解不一致")
        self._require_model_agreement(feedback.pose, first, "点按厂家起点正解与实测 TF 不同步")
        self._require_model_agreement(poses[-1], last, "点按标定与厂家端点正解不一致")
        _point_check_endpoint(first, last, requested, fine)
        _require_workspace(last, feedback.torso_xyz)
        indices = (round(index * (len(positions) - 1) / (POINT_COLLISION_COUNT - 1))
                   for index in range(POINT_COLLISION_COUNT))
        samples = tuple(positions[index] for index in indices)
        self._check_joint_line(arm, feedback.whole_body, positions[-1], params, verify_current,
                               samples=samples)

    def _point_latest_start(self, arm, feedback, path, fine, params, verify_current):
        """Recheck measured origin and start seam after native calls and any controller switch."""
        latest = self._check_latest_start(arm, feedback, path.positions[-1], path.poses[-1],
                                          verify_current, check_cartesian=False,
                                          joint_step=POINT_JOINT_TRAVEL_RAD)
        measured = latest.whole_body[ARM_SLICES[arm]]
        if (any(abs(a - b) > MAX_REBASE_DRIFT_RAD for a, b in zip(path.positions[0], measured)) or
                not _within_pose_delta(feedback.pose, latest.pose, MAX_START_TCP_DRIFT_M,
                                       MAX_START_TCP_DRIFT_RAD)):
            raise _ArmFrameUnverified("点按实测起点已离开碰撞检查快照")
        pose = self._fk_at(arm, latest.whole_body, measured, params, verify_current)
        self._require_model_agreement(pose, latest.pose, "点按提交前标定正解与实测 TF 不同步")
        if (_point_rate_ratio(pose, path.poses[0], fine) > 1.0 + 1e-8 or
                self._point_joint_ratio(measured, path.positions[0]) > 1.0 + 1e-8):
            raise _ArmFrameUnverified("点按首路点不符合实测起点速度限值")
        for point in path.poses:
            _require_workspace(_project_from_measured(point, latest, path.poses[0]), latest.torso_xyz)
        return measured

    def send_point(self, arm, feedback, linear, angular, fine, verify_current, verify_after):
        """Build and publish one guarded finite point step, returning its nominal end time."""
        if self._model is None:
            raise ArmPlanRejected("点按步进需要本机标定运动学")
        params = self._planning_params()
        origin = self._fk_at(arm, feedback.whole_body, feedback.whole_body[ARM_SLICES[arm]],
                             params, verify_current)
        self._require_model_agreement(origin, feedback.pose, "点按标定起点正解与实测 TF 不同步")
        _require_workspace(feedback.pose, feedback.torso_xyz)
        desired = _point_target(origin, linear, angular, fine)
        requested = _tcp_delta(origin, desired)
        goal = self._point_goal(arm, feedback, origin, desired, params, verify_current)
        _point_check_endpoint(origin, goal[1], requested, fine)
        path = self._point_path(arm, feedback, origin, goal, (requested, fine), params, verify_current)
        self._check_point_native(arm, feedback, path, requested, fine, params, verify_current)
        trajectory = self._trajectories[arm]
        try:
            if self._active != arm:
                trajectory.acquire(verify_current, error_type=FixedPointExecutionError)
                self._active = arm
            measured = self._point_latest_start(arm, feedback, path, fine, params, verify_current)
            finish_ns = trajectory.send_fixed_point(path, measured, verify_current, verify_after)
            self._point_body = feedback.whole_body
            return finish_ns
        except FixedPointExecutionError as error:
            raise ArmPlanRejected(str(error)) from error

    def send_pose(self, arm, current, linear, angular, verify_current):
        """Plan and submit only the selected arm's collision-checked joint line."""
        _require_workspace(current.pose, current.torso_xyz)
        _require_workspace(pose_target(current.pose, linear, angular), current.torso_xyz)
        params = self._planning_params()
        if self._model is not None:
            self._send_calibrated_pose(arm, current, (linear, angular), params, verify_current)
            return
        start = current.whole_body[ARM_SLICES[arm]]
        model_origin = self._fk_at(arm, current.whole_body, start, params, verify_current)
        _verify_fk_feedback(model_origin, current.pose)
        rates = linear, angular
        target_pose = _fit_requested_step(
            model_origin, current.pose, pose_target(model_origin, linear, angular)
        )
        joints, candidate_pose, retry_scale = self._plan(
            arm, current, model_origin, target_pose, rates, params, verify_current
        )
        trajectory = self._trajectories[arm]
        if _unresolved_ik_step(start, joints, model_origin, candidate_pose):
            trajectory.defer(start, verify_current, start_failure=False)
            return
        error = _tcp_intent_error(model_origin, candidate_pose, rates)
        if error:
            raise ArmPlanRejected(error)
        replacing = trajectory.replacing
        if replacing:
            path = self._verified_path(arm, current, model_origin, joints, candidate_pose, params,
                                       rates, verify_current, replacing=True)
        if self._active != arm:
            trajectory.acquire(verify_current)
            self._active = arm
            verify_current()
        latest = self._check_latest_start(
            arm, current, joints, candidate_pose, verify_current, check_cartesian=not replacing
        )
        measured = latest.whole_body[ARM_SLICES[arm]]
        max_drift = MAX_SELECTED_JOINT_DRIFT_RAD if replacing else MAX_REBASE_DRIFT_RAD
        if any(abs(old - actual) > max_drift for old, actual in zip(start, measured)):
            _defer_arm_path(trajectory, measured, verify_current)
            return
        latest_model = model_origin
        if latest.whole_body != current.whole_body:
            latest_model = self._fk_at(arm, latest.whole_body, measured, params, verify_current)
        _verify_fk_feedback(latest_model, latest.pose)
        if not replacing:
            if latest.whole_body != current.whole_body:
                target_pose = _fit_requested_step(
                    latest_model, latest.pose, pose_target(latest_model, linear, angular)
                )
                if retry_scale < 1.0:
                    target_pose = _seam_pose(latest_model, target_pose, retry_scale)
                joints, candidate_pose, _ = self._plan(
                    arm, latest, latest_model, target_pose, rates, params, verify_current,
                    allow_retry=retry_scale == 1.0,
                )
                if _unresolved_ik_step(measured, joints, latest_model, candidate_pose):
                    trajectory.defer(measured, verify_current, start_failure=False)
                    return
            if _tcp_intent_error(latest_model, candidate_pose, rates):
                _defer_arm_path(trajectory, measured, verify_current)
                return
            path = self._verified_path(arm, latest, latest_model, joints, candidate_pose, params,
                                       rates, verify_current, replacing=False)
            start = measured
            checked_start = latest
            latest = self._check_latest_start(arm, checked_start, joints, candidate_pose, verify_current)
            measured = latest.whole_body[ARM_SLICES[arm]]
            translation, rotation = _tcp_delta(checked_start.pose, latest.pose)
            if (any(abs(old - actual) > MAX_REBASE_DRIFT_RAD for old, actual in zip(start, measured)) or
                    math.hypot(*translation) > MAX_START_TCP_DRIFT_M or
                    math.hypot(*rotation) > MAX_START_TCP_DRIFT_RAD):
                _defer_arm_path(trajectory, measured, verify_current)
                return
            _verify_fk_feedback(latest_model, latest.pose)
            for point in path.poses:
                verify_actual_pose_step(point, latest.pose, phase="起步路点对提交前 TF")
                verify_actual_pose_step(point, latest_model, phase="起步路点对同快照 FK")
                _require_workspace(_project_from_measured(point, latest, latest_model), latest.torso_xyz)
        if not _matches_path_timing(path, latest_model, path.poses[-1], rates):
            _defer_arm_path(trajectory, measured, verify_current)
            return

        self._send_checked_path(trajectory, start, joints, measured, path, latest, latest_model,
                                rates, verify_current)

    def _send_calibrated_pose(self, arm, current, rates, params, verify_current):
        """Solve once on recent measured joints and validate the exact selected-arm line."""
        trajectory = self._trajectories[arm]
        replacing = trajectory.replacing
        start = current.whole_body[ARM_SLICES[arm]]
        model_origin = self._fk_at(arm, current.whole_body, start, params, verify_current)
        self._require_model_agreement(model_origin, current.pose, "标定正解与实测 TF 不同步")
        desired = _fit_requested_step(model_origin, current.pose, pose_target(model_origin, *rates))
        joints, target, _ = self._plan(arm, current, model_origin, desired, rates, params,
                                       verify_current, check_collision=False)
        if _unresolved_ik_step(start, joints, model_origin, target):
            trajectory.defer(start, verify_current, start_failure=False)
            return
        error = _tcp_intent_error(model_origin, target, rates)
        if error:
            raise ArmPlanRejected(error)
        path = self._verified_path(arm, current, model_origin, joints, target, params,
                                   rates, verify_current, replacing=replacing)
        self._check_calibrated_line(arm, current, model_origin, joints, path, rates, params,
                                    verify_current)
        if self._active != arm:
            trajectory.acquire(verify_current)
            self._active = arm
            verify_current()

        latest = self._check_latest_start(arm, current, joints, target, verify_current,
                                          check_cartesian=False)
        measured = latest.whole_body[ARM_SLICES[arm]]
        drift = MAX_SELECTED_JOINT_DRIFT_RAD if replacing else MAX_REBASE_DRIFT_RAD
        if any(abs(before - after) > drift for before, after in zip(start, measured)):
            raise _ArmFrameUnverified("实测关节已离开本帧规划起点")
        if not replacing and not _within_pose_delta(
                current.pose, latest.pose, MAX_START_TCP_DRIFT_M, MAX_START_TCP_DRIFT_RAD):
            raise _ArmFrameUnverified("实测末端已离开本帧规划起点")
        latest_model = (model_origin if latest.whole_body == current.whole_body else
                        self._fk_at(arm, latest.whole_body, measured, params, verify_current))
        self._require_model_agreement(latest_model, latest.pose, "提交前标定正解与实测 TF 不同步")
        if not _matches_path_timing(path, latest_model, path.poses[-1], rates):
            raise _ArmFrameUnverified("最新实测起点无法匹配已验证的时标")
        if not replacing and not self._safe_suffix(path.poses, latest, latest_model):
            raise _ArmFrameUnverified("起步路径已超出最新实测末端的允许范围")
        self._send_checked_path(trajectory, start, joints, measured, path, latest, latest_model,
                                rates, verify_current)

    @staticmethod
    def _require_model_agreement(first, second, reason):
        """Reject this snapshot if independently timed FK/TF origins disagree."""
        if not _within_pose_delta(first, second, FK_POSITION_ERROR_M, FK_ROTATION_ERROR_RAD):
            raise _ArmFrameUnverified(reason)

    def _check_calibrated_line(self, arm, feedback, model_origin, joints, path, rates, params,
                               verify_current):
        """Prove calibration at the exact anchor/endpoint and retain the native collision gate."""
        measured = feedback.whole_body[ARM_SLICES[arm]]
        first = self._native_fk_at(arm, feedback.whole_body, measured, params, verify_current)
        last = self._native_fk_at(arm, feedback.whole_body, joints, params, verify_current)
        local_goal = path.poses[-1]
        self._require_model_agreement(model_origin, first, "标定与厂家起点正解不一致")
        self._require_model_agreement(feedback.pose, first, "厂家起点正解与实测 TF 不同步")
        self._require_model_agreement(local_goal, last, "标定与厂家端点正解不一致")
        verify_actual_pose_step(last, first, phase="厂家端点对厂家起点")
        verify_actual_pose_step(last, feedback.pose, phase="厂家端点对实测 TF")
        _require_workspace(last, feedback.torso_xyz)
        if not _matches_path_timing(path, first, last, rates):
            raise ArmPlanRejected("厂家端点位移或旋转不符合本帧请求的方向和速度")
        self._check_joint_line(arm, feedback.whole_body, joints, params, verify_current)

    @staticmethod
    def _safe_suffix(poses, latest, latest_model):
        """Check submitted path samples against both latest references and their workspace."""
        return all(_within_hard_step(point, latest.pose) and
                   _within_hard_step(point, latest_model) and
                   _in_workspace(_project_from_measured(point, latest, latest_model), latest.torso_xyz)
                   for point in poses)

    def _send_checked_path(self, trajectory, start, joints, measured, path, latest, latest_model,
                           rates, verify_current):
        """Use the common PVT seam and the exact prevalidated finite tail for both planners."""
        def seam_safe(bracket, fraction, next_pose):
            """Keep the first checked point within one period of the preceding TCP reference."""
            reference = _seam_pose(*bracket, fraction)
            return (not _opposes_waypoint_request(reference, next_pose, rates) and
                    _rate_ratio(reference, next_pose, rates, POINT_SPACING_S) <= 1.0 + 1e-8)

        def suffix_safe(poses):
            """Keep the exact submitted suffix within both latest Cartesian reference limits."""
            return self._safe_suffix(poses, latest, latest_model)

        trajectory.send(start, joints, verify_current,
                        measured=measured, checked=path, seam_safe=seam_safe, suffix_safe=suffix_safe)

    def _check_latest_start(self, arm, current, joints, candidate_pose, verify_current, *,
                            check_cartesian=True, joint_step=MAX_JOINT_STEP_RAD):
        """Read the latest feedback and enforce hard step and nonselected-body limits."""
        side = SIDE_NAMES[arm]
        latest_pose = self._transform(f"{side}_end_effector_mount_link", verify_current)
        if check_cartesian:
            verify_actual_pose_step(candidate_pose, latest_pose, phase="起步候选端点对最新 TF")
        latest = self._whole_body(arm, verify_current)
        arm_slice = ARM_SLICES[arm]
        if self._other_joints_moved(arm, current.whole_body, latest):
            if self._model is not None:
                raise _ArmFrameUnverified("非选中关节已离开本帧碰撞检查起点")
            raise RuntimeError("碰撞检查后非选中关节发生移动")
        if any(abs(goal - actual) > joint_step
               for goal, actual in zip(joints, latest[arm_slice])):
            raise ArmPlanRejected("手臂目标与最新实测关节的偏差超过单步范围")
        _require_workspace(latest_pose, current.torso_xyz)
        return ArmFeedback(latest, latest_pose, current.torso_xyz)

    @staticmethod
    def _other_joints_moved(arm, start, latest):
        """Detect drift of a joint outside the selected collision-checked arm."""
        part = ARM_SLICES[arm]
        return any(not part.start <= index < part.stop and abs(old - new) > MAX_OTHER_JOINT_DRIFT_RAD
                   for index, (old, new) in enumerate(zip(start, latest)))

    def _selected_joints(self, arm):
        """Read freshly measured positions for the exact arm allowed to receive a hold."""
        names = WHOLE_BODY_NAMES[ARM_SLICES[arm]]
        limits = dict(zip(names, ARM_LIMITS[arm]))
        states = self._robot.get_joint_states(joint_names=list(names))
        positions = checked_joint_feedback(states, limits, self._wall_clock())
        return tuple(positions[name] for name in names)

    def hold_pose(self, arm):
        """Hold the owned controller in place or finish its scoped fallback after a failure."""
        trajectory = self._trajectories[arm]
        try:
            trajectory.hold(lambda: self._selected_joints(arm))
        except _MeasuredJointLimit:
            # An out-of-limit reading cannot be republished as a hold. Preserve the
            # ARM rejection after a successful scoped STOP+CLEAR, or fail closed otherwise.
            if self._model is None or trajectory.owned:
                raise
        if self._active == arm:
            self._active = ARM_NONE
            self._point_body = None

    def _gripper_feedback(self, arm):
        """Return the selected gripper and a fresh physical opening measurement."""
        tool = f"{SIDE_NAMES[arm].split('_', 1)[0]}_gripper"
        state = self._robot.get_gripper_state(tool)
        if not fresh_feedback(state.timestamp_ns, self._wall_clock()):
            raise RuntimeError(f"{tool} 夹爪反馈时间戳异常或过期")
        return tool, state

    def _send_gripper(self, tool, target, speed):
        """Use the configured bounded effort and a nonblocking native position command."""
        self._check(self._robot.set_gripper_command(tool, target, speed, self._grip_effort,
                                                   is_blocking=False), f"{tool} 夹爪目标发送")

    def move_tool(self, arm, rate, verify_current):
        """Authorize only bounded targets consistent with the latest owned or retained jaw goal."""
        verify_current()
        previous = self._tool_history.get(arm)
        owned = arm in self._owned_tools
        if owned and previous.rate > 0 and rate < 0:
            self.hold_tool(arm)
            return
        tool, state = self._gripper_feedback(arm)
        verify_current()
        if previous is not None and state.timestamp_ns <= previous.feedback_floor_ns:
            return
        same_direction = previous is not None and (
            previous.rate > 0 if rate > 0 else previous.rate < 0
        )
        if state.is_moving and not (owned and same_direction):
            return
        target = gripper_target(state.width, rate, *GRIPPER_LIMITS)
        if target is None or (same_direction and self._skip_tool_goal(previous, target, rate)):
            return
        verify_current()
        self._tool_history[arm] = GripperGoal(
            target, rate, max(state.timestamp_ns, self._wall_clock())
        )
        self._owned_tools.add(arm)
        self._send_gripper(tool, target, abs(rate))
        verify_current()

    @staticmethod
    def _skip_tool_goal(previous, target, rate):
        """Suppress redundant output and backwards goals along a still-commanded direction."""
        if target == previous.width:
            return rate == previous.rate
        return target < previous.width if rate > 0 else target > previous.width

    def hold_tool(self, arm):
        """Freeze an owned opening and preserve the most recent feedback fence across release."""
        if arm not in self._owned_tools:
            return
        goal = self._tool_history[arm]
        if goal.rate > 0:
            tool, state = self._gripper_feedback(arm)
            width = _bounded_gripper_width(state.width, *GRIPPER_LIMITS)
            if state.is_moving or abs(width - goal.width) > 1e-6:
                feedback_floor_ns = max(state.timestamp_ns, self._wall_clock())
                self._send_gripper(tool, width, goal.rate)
                self._tool_history[arm] = GripperGoal(width, 0.0, feedback_floor_ns)
        self._owned_tools.remove(arm)


def _load_calibrated_model():
    """Load the robot's official physical calibration only when arm control is enabled."""
    from galbot_arm_kinematics import load_kinematics

    return load_kinematics(WHOLE_BODY_NAMES)


def _configured_backend(robot, sdk, wall_clock, clock, *, backend_type=IkPvtBackend):
    """Enable collision-checked arm control only by explicit deployment selection."""
    name = os.environ.get("GALBOT_JOY_ARM_BACKEND", "disabled")
    if name == "disabled":
        return None
    if name != "ik_pvt":
        raise ValueError(f"未识别的手臂控制后端 {name!r}")
    effort = float(os.environ.get("GALBOT_JOY_GRIPPER_EFFORT", str(GRIPPER_EFFORT)))
    model = _load_calibrated_model()
    if model is None:
        raise RuntimeError("手臂标定模型加载失败")
    return backend_type(robot, sdk, wall_clock, effort, clock=clock, model=model)


class ArmController:
    """Apply rate-limited non-accumulating pose and tool goals behind SDK ownership."""

    def __init__(self, robot, sdk, clock=time.monotonic_ns, wall_clock=time.time_ns,
                 backend_factory=_configured_backend, *, pose_update_ns=ARM_UPDATE_NS):
        """Initialize local arm control state without calling physical setters."""
        self._backend = backend_factory(robot, sdk, wall_clock, clock) if backend_factory else None
        self._set_precision = getattr(self._backend, "set_precision", None)
        self._pose_update_ns = pose_update_ns
        self._clock = clock
        self._pose_arm = ARM_NONE
        self._tool_arm = ARM_NONE
        self._next_pose_ns = 0
        self._next_tool_ns = 0
        self._point_epoch = None
        self._point_id = 0
        self._point_until_ns = -1
        self._point_inflight = False

    def prepare(self):
        """Finish read-only planner startup before any motion command is accepted."""
        if self._backend is not None:
            self._backend.prepare()

    def drive(self, command, verify_current, *, verify_tool=None):
        """Stop each released arm axis and preserve the gripper's last grasp."""
        if not command.enabled or command.arm == ARM_NONE:
            self.stop()
            return
        point_id = getattr(command, "point_id", 0)
        moving_pose = point_id > 0 or any(command.linear) or any(command.angular)
        if not moving_pose:
            self._hold_pose()
        if not command.gripper:
            self._hold_tool()
        if not (moving_pose or command.gripper):
            return
        if self._backend is None:
            raise RuntimeError("当前没有已验证的单臂控制配置")
        now = self._clock()
        if point_id > 0:
            self._move_point(command, point_id, verify_current)
        elif moving_pose and now >= self._next_pose_ns:
            self._move_pose(command, verify_current)
        if command.gripper and now >= self._next_tool_ns:
            if self._tool_arm not in (ARM_NONE, command.arm):
                raise RuntimeError("切换手臂前必须结束上一个夹爪手动动作")
            self._next_tool_ns = self._clock() + GRIPPER_UPDATE_NS
            self._tool_arm = command.arm
            self._backend.move_tool(command.arm, command.gripper, verify_tool or verify_current)

    def _move_point(self, command, point_id, verify_current):
        """Poll each keeper and consume new edges before checking whether they can execute."""
        if self._pose_arm not in (ARM_NONE, command.arm):
            raise ArmPlanRejected("切换手臂前必须撤销上一个末端目标")
        if command.epoch != self._point_epoch:
            self._point_epoch, self._point_id = command.epoch, 0
        is_new = point_id > self._point_id
        if is_new:
            self._point_id = point_id
        if not self._backend.point_ready(command.arm, verify_current):
            self._point_until_ns = max(self._point_until_ns, self._clock())
            return
        if self._point_inflight:
            # The native status has no completion timestamp. Do not replay any edge
            # from between the scheduled end and this first verified completion.
            self._point_until_ns = max(self._point_until_ns, self._clock())
            self._point_inflight = False
        age = self._clock() - point_id
        if not is_new or point_id <= self._point_until_ns or not 0 <= age < COMMAND_TIMEOUT_NS:
            return

        def verify_edge():
            """Preserve the original physical edge deadline until the finite path is published."""
            remaining = verify_current()
            age = self._clock() - point_id
            if age < 0 or age >= COMMAND_TIMEOUT_NS:
                raise ArmSourceExpired("银河 SDK 发送前点按原始边沿已超时或时间戳无效。")
            edge_remaining = (COMMAND_TIMEOUT_NS - age) / 1_000_000_000
            return edge_remaining if remaining is None else min(remaining, edge_remaining)

        try:
            current = self._backend.read_pose(command.arm, verify_edge)
            verify_edge()
            self._pose_arm = command.arm
            self._point_until_ns = self._backend.send_point(
                command.arm, current, command.linear, command.angular, command.precision,
                verify_edge, verify_current,
            )
            self._point_inflight = True
        except _ArmFrameUnverified:
            # An unsolved or moving initial snapshot consumes this point without a write.
            return

    def _move_pose(self, command, verify_current):
        """Read fresh pose and joint state, then send just one small owned target."""
        if self._pose_arm not in (ARM_NONE, command.arm):
            raise RuntimeError("切换手臂前必须撤销上一个末端目标")
        started_ns = self._clock()
        if self._set_precision is not None:
            self._set_precision(command.precision)
        if not self._backend.ready(command.arm, verify_current):
            return
        self._next_pose_ns = started_ns + self._pose_update_ns
        try:
            current = self._backend.read_pose(command.arm, verify_current)
            verify_current()
            self._pose_arm = command.arm
            self._backend.send_pose(
                command.arm, current, command.linear, command.angular, verify_current
            )
        except _ArmFrameUnverified:
            # This frame never grants a new write. Retain the previous already checked finite tail.
            return

    def _hold_pose(self):
        """Hold only the previously commanded arm; retry via outer cleanup if this fails."""
        if self._pose_arm != ARM_NONE:
            self._backend.hold_pose(self._pose_arm)
            self._pose_arm = ARM_NONE
        self._point_until_ns = -1
        self._point_inflight = False

    def _hold_tool(self):
        """Close the prior gripper action and leave its grasp in place."""
        if self._tool_arm != ARM_NONE:
            self._backend.hold_tool(self._tool_arm)
            self._tool_arm = ARM_NONE

    def stop_tool(self):
        """Freeze only the owned gripper action during an otherwise live point step."""
        self._hold_tool()
        self._next_tool_ns = 0

    def stop(self):
        """Attempt scoped arm hold and opening freeze independently on every exit."""
        errors = []
        for action in (self._hold_pose, self._hold_tool):
            try:
                action()
            except Exception as error:
                errors.append(str(error))
        self._next_pose_ns = 0
        self._next_tool_ns = 0
        if errors:
            raise RuntimeError("。 ".join(errors))
