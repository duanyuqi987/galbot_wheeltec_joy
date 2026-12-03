"""Bounded arm/TCP and gripper targets, independent of ROS and the physical SDK import."""

import math
import os
import time
from typing import NamedTuple

from galbot_teleop_protocol import ARM_LEFT, ARM_NONE, ARM_RIGHT
from galbot_torso_control import fresh_feedback


POSE_STEP_SECONDS = 0.10
# Leave room for the IK solution's tracking error below the actual step ceiling.
POSE_REQUEST_FRACTION = 0.90
MAX_POSE_DELTA = 0.002
MAX_ROTATION_DELTA = math.radians(0.5)
POSE_DURATION = 0.15
ARM_UPDATE_NS = 50_000_000
GRIPPER_STEP_SECONDS = 0.25
GRIPPER_UPDATE_NS = 250_000_000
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
FK_POSITION_ERROR_M = 0.0008
FK_ROTATION_ERROR_RAD = math.radians(0.3)


class ArmPlanRejected(RuntimeError):
    """Reject an unsafe or unsolved arm target without invalidating the body transport."""


class ArmFeedback(NamedTuple):
    """Validated whole-body joints, selected TCP, and physical torso reference."""

    whole_body: tuple
    pose: tuple
    torso_xyz: tuple


def measured_pose(transform, wall_ns):
    """Validate a fresh TCP pose and normalize its xyzw quaternion."""
    pose, stamp_ns = transform
    if len(pose) != 7 or not all(math.isfinite(component) for component in pose):
        raise RuntimeError("TCP 位姿必须包含七个有限数值")
    if not fresh_feedback(stamp_ns, wall_ns):
        raise RuntimeError("TCP 位姿反馈时间戳异常或过期")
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
    factor = math.sin(angle * 0.5) / norm
    dx, dy, dz = (value * factor for value in rates)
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
            raise RuntimeError(f"手臂关节 {name} 反馈时间戳异常或过期")
        lower, upper = limits[name]
        if not math.isfinite(state.position) or not lower <= state.position <= upper:
            raise RuntimeError(f"手臂关节 {name} 实测角度超出许可范围")
        positions[name] = state.position
    if set(positions) != set(limits):
        raise RuntimeError("手臂关节反馈缺失")
    return positions


def gripper_target(width, rate, lower, upper):
    """Bound each gripper target from measured aperture; do not integrate old goals."""
    if not lower <= width <= upper:
        raise RuntimeError("夹爪实测开度超出验证范围")
    target = max(lower, min(upper, width + rate * GRIPPER_STEP_SECONDS))
    return target if target != width else None


def pvt_joint_target(sdk, side, positions):
    """Encode a small S-curve joint-position override for exactly one native arm group."""
    config = sdk.TargetConfig()
    config.target_type = sdk.TARGET_TYPE_PROVERRIDE
    config.target_data = sdk.TARGET_DATA_JOINT_POSITION
    config.target_sampling = sdk.TargetSampling.TARGET_SAMPLING_S_CURVE_PROFILE
    command = sdk.GroupCommand()
    command.time_from_start_s = POSE_DURATION
    joints = []
    for position in positions:
        joint = sdk.JointCommand()
        joint.position = position
        joint.velocity = 0.0
        joints.append(joint)
    command.joint_commands = joints
    group = sdk.TargetGroupTrajectory()
    group.target_config = config
    group.joint_names = [f"{side}_joint{i}" for i in range(1, 8)]
    group.group_commands = [command]
    target = sdk.SingoriXTarget()
    target.target_group_trajectory_map = {side: group}
    return target


def pvt_clear_target(sdk, side):
    """Clear the native target for one arm group, without modifying other SDK groups."""
    config = sdk.TargetConfig()
    config.target_type = sdk.TARGET_TYPE_CLEAR
    group = sdk.TargetGroupTrajectory()
    group.target_config = config
    target = sdk.SingoriXTarget()
    target.target_group_trajectory_map = {side: group}
    return target


def check_candidate_joints(solution, arm, current):
    """Require exactly the selected chain, finite configured angles and a small joint step."""
    side = SIDE_NAMES[arm]
    if not isinstance(solution, dict) or set(solution) != {side}:
        raise RuntimeError("手臂逆解返回了错误的控制组")
    candidate = solution[side]
    if not isinstance(candidate, (list, tuple)) or len(candidate) != 7:
        raise RuntimeError("手臂逆解必须包含七个关节角度")
    for proposed, previous, limits in zip(candidate, current, ARM_LIMITS[arm]):
        if not limits[0] <= proposed <= limits[1] or abs(proposed - previous) > MAX_JOINT_STEP_RAD:
            raise ArmPlanRejected("手臂逆解超过关节限位或单步范围")
    return tuple(candidate)


def verify_pose_delta(first, second, max_translation, max_rotation, error):
    """Bound Euclidean position and shortest-angle errors between unit-quaternion poses."""
    distance = math.hypot(*(a - b for a, b in zip(first[:3], second[:3])))
    alignment = abs(sum(a * b for a, b in zip(first[3:], second[3:])))
    if distance > max_translation + 1e-9 or alignment < math.cos((max_rotation + 1e-8) / 2):
        raise ArmPlanRejected(error)


def verify_candidate_pose(pose, desired):
    """Validate a candidate FK, normalize its quaternion and require agreement with the intent."""
    if len(pose) != 7 or not all(math.isfinite(value) for value in pose):
        raise RuntimeError("手臂候选正解位姿不完整")
    norm = math.hypot(*pose[3:])
    if not 0.99 <= norm <= 1.01:
        raise RuntimeError("手臂候选正解姿态未归一化")
    normalized = (*pose[:3], *(value / norm for value in pose[3:]))
    verify_pose_delta(normalized, desired, FK_POSITION_ERROR_M, FK_ROTATION_ERROR_RAD,
                      "手臂逆解的正解校验超过位姿误差限制")
    return normalized


def verify_actual_pose_step(candidate, current):
    """Enforce the hard Cartesian step against a real TCP measurement."""
    verify_pose_delta(candidate, current, MAX_POSE_DELTA, MAX_ROTATION_DELTA,
                      "手臂候选末端相对实测位姿超过单步范围")


class IkPvtBackend:
    """Plan with collision checks from explicit feedback, then publish one arm's joint target."""

    def __init__(self, robot, sdk, wall_clock, grip_effort=GRIPPER_EFFORT):
        """Store bindings and track scopes without contacting physical controllers."""
        if not 0 < grip_effort <= GRIPPER_EFFORT:
            raise ValueError("夹爪力矩配置超出遥控许可范围")
        self._grip_effort = grip_effort
        self._robot = robot
        self._sdk = sdk
        self._wall_clock = wall_clock
        self._motion = None
        self._active = ARM_NONE
        self._needs_hold = ARM_NONE
        self._held = set()
        self._pending_cleanup = set()
        self._hold_failure = None
        self._opening = {}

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
        return measured_pose(transform, self._wall_clock())

    def _whole_body(self, arm, verify_current):
        """Read all 21 timestamped positions and validate the selected arm's limits."""
        limits = dict.fromkeys(WHOLE_BODY_NAMES, (-math.inf, math.inf))
        limits.update(zip(WHOLE_BODY_NAMES[ARM_SLICES[arm]], ARM_LIMITS[arm]))
        verify_current()
        states = self._robot.get_joint_states(joint_names=list(WHOLE_BODY_NAMES))
        verify_current()
        positions = checked_joint_feedback(states, limits, self._wall_clock())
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

    def _plan(self, arm, feedback, desired, verify_current):
        """Validate one-arm IK, candidate FK and sampled path collision without executing motion."""
        side = SIDE_NAMES[arm]
        arm_slice = ARM_SLICES[arm]
        whole_body = feedback.whole_body
        current_joints = whole_body[arm_slice]
        initial = self._robot_state(whole_body)
        params = self._sdk.Parameter()
        params.set_direct_execute(False)
        params.set_blocking(False)
        params.set_timeout(MOTION_TIMEOUT_S)
        params.set_check_collision(True)
        target_joints = self._solve(side, arm, desired, initial, current_joints, params,
                                    verify_current)
        mid_body = list(whole_body)
        mid_body[arm_slice] = [(a + b) * 0.5 for a, b in zip(current_joints, target_joints)]
        target_body = list(whole_body)
        target_body[arm_slice] = target_joints
        middle, final = self._robot_state(mid_body), self._robot_state(target_body)
        pose = self._checked_query(
            verify_current,
            lambda: self._motion.forward_kinematics_by_state(
                f"{side}_end_effector_mount_link", final, "base_link", params),
            "手臂候选正解", params,
        )
        candidate_pose = verify_candidate_pose(pose, desired)
        verify_actual_pose_step(candidate_pose, feedback.pose)
        collisions = self._checked_query(
            verify_current,
            lambda: self._motion.check_collision([initial, middle, final], True, params),
            "手臂路径碰撞检查", params,
        )
        if (not isinstance(collisions, (list, tuple)) or len(collisions) != 3 or
                any(type(collision) is not bool for collision in collisions)):
            raise RuntimeError("手臂路径碰撞检查返回的数据无效")
        if any(collisions):
            raise ArmPlanRejected("手臂当前点、中点或目标点存在模型碰撞")
        return target_joints, candidate_pose

    def _solve(self, side, arm, desired, initial, current, params, verify_current):
        """Retry at most once for no solution or an excessive step under the same deadline."""
        for attempt in range(2):
            try:
                solution = self._checked_query(
                    verify_current,
                    lambda: self._motion.inverse_kinematics_by_state(
                        list(desired), [side], target_frame="EndEffector", reference_frame="base_link",
                        reference_robot_states=initial, enable_collision_check=True, params=params),
                    "手臂逆解", params,
                    rejected_statuses=(self._sdk.MotionStatus.FAULT,),
                )
                return check_candidate_joints(solution, arm, current)
            except ArmPlanRejected:
                if attempt == 1:
                    raise

    def _activate(self, arm, verify_current):
        """Acquire scoped hold responsibility only after successful controller management."""
        side = SIDE_NAMES[arm]
        verify_current()
        if arm in self._held:
            self._held.remove(arm)
        else:
            self._check(self._robot.switch_controller(f"{side}_pvt_ctrl"),
                        f"{side} 控制器切换")
        self._active = arm
        self._needs_hold = arm
        verify_current()

    def send_pose(self, arm, current, linear, angular, verify_current):
        """Plan and validate an arm-only target before controller ownership and native output."""
        if self._pending_cleanup:
            raise RuntimeError("手臂故障清理未完成")
        if self._needs_hold not in (ARM_NONE, arm):
            raise RuntimeError("切换手臂前必须保持旧控制组的实测位置")
        target_pose = pose_target(current.pose, linear, angular)
        for pose in (current.pose, target_pose):
            xyz = (value - torso for value, torso in zip(pose[:3], current.torso_xyz))
            if math.hypot(*xyz) > MAX_TORSO_RADIUS_M:
                raise ArmPlanRejected("手臂末端超出相对躯干的工作范围")
        joints, candidate_pose = self._plan(arm, current, target_pose, verify_current)
        if self._active != arm:
            self._activate(arm, verify_current)
        side = SIDE_NAMES[arm]
        latest_pose = self._transform(f"{side}_end_effector_mount_link", verify_current)
        verify_actual_pose_step(candidate_pose, latest_pose)
        latest = self._whole_body(arm, verify_current)
        arm_slice = ARM_SLICES[arm]
        for i, (old, new) in enumerate(zip(current.whole_body, latest)):
            if arm_slice.start <= i < arm_slice.stop:
                if abs(old - new) > MAX_SELECTED_JOINT_DRIFT_RAD:
                    raise ArmPlanRejected("手臂实测起点已偏离通过碰撞检查的路径起点")
            elif abs(old - new) > MAX_OTHER_JOINT_DRIFT_RAD:
                raise RuntimeError("碰撞检查后非选中关节发生移动")
        if any(abs(goal - actual) > MAX_JOINT_STEP_RAD
               for goal, actual in zip(joints, latest[arm_slice])):
            raise ArmPlanRejected("手臂目标与最新实测关节的偏差超过单步范围")
        target = pvt_joint_target(self._sdk, side, joints)
        verify_current()
        self._check(self._robot.publish_target(target), "手臂关节目标发送")
        verify_current()

    def _retry_pose_cleanup(self, side):
        """Independently attempt unfinished stop and CLEAR operations for the failed group."""
        errors = []
        if "stop" in self._pending_cleanup:
            try:
                self._check(self._robot.stop_controller(side), f"{side} 控制器停止")
                self._pending_cleanup.remove("stop")
            except Exception as error:
                errors.append(str(error))
        if "clear" in self._pending_cleanup:
            try:
                status = self._robot.publish_target(pvt_clear_target(self._sdk, side))
                self._check(status, f"{side} 关节组目标清除")
                self._pending_cleanup.remove("clear")
            except Exception as error:
                errors.append(str(error))
        if errors:
            raise RuntimeError("。 ".join([self._hold_failure, *errors]))
        self._needs_hold = ARM_NONE
        self._hold_failure = None

    def _selected_joints(self, arm):
        """Read freshly measured positions for the exact arm allowed to receive a hold."""
        names = WHOLE_BODY_NAMES[ARM_SLICES[arm]]
        limits = dict(zip(names, ARM_LIMITS[arm]))
        states = self._robot.get_joint_states(joint_names=list(names))
        positions = checked_joint_feedback(states, limits, self._wall_clock())
        return tuple(positions[name] for name in names)

    def _hold_current_joints(self, arm, side):
        """Replace the owned PVT group's queue with a fresh measured zero-velocity hold."""
        positions = self._selected_joints(arm)
        target = pvt_joint_target(self._sdk, side, positions)
        self._check(self._robot.publish_target(target), f"{side} 实测关节保持发送")

    def hold_pose(self, arm):
        """Hold the owned controller in place or finish its scoped fallback after a failure."""
        if self._needs_hold != arm:
            return
        side = SIDE_NAMES[arm]
        if self._pending_cleanup:
            self._retry_pose_cleanup(side)
            return
        self._active = ARM_NONE
        try:
            self._hold_current_joints(arm, side)
        except Exception as error:
            self._hold_failure = str(error)
            self._pending_cleanup.update(("stop", "clear"))
            self._retry_pose_cleanup(side)
            raise
        self._held.add(arm)
        self._needs_hold = ARM_NONE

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
        """Send one small aperture step; pause an outstanding opening before reversing."""
        verify_current()
        if rate < 0 and arm in self._opening:
            self.hold_tool(arm)
            return
        tool, state = self._gripper_feedback(arm)
        verify_current()
        target = gripper_target(state.width, rate, *GRIPPER_LIMITS)
        if state.is_moving or target is None:
            return
        verify_current()
        if rate > 0:
            self._opening[arm] = (target, rate)
        self._send_gripper(tool, target, abs(rate))
        verify_current()

    def hold_tool(self, arm):
        """Freeze a locally commanded opening at live width; preserve existing closing goals."""
        if arm not in self._opening:
            return
        goal, speed = self._opening[arm]
        tool, state = self._gripper_feedback(arm)
        gripper_target(state.width, 0.0, *GRIPPER_LIMITS)
        if state.is_moving or abs(state.width - goal) > 1e-6:
            self._send_gripper(tool, state.width, speed)
        del self._opening[arm]


def _configured_backend(robot, sdk, wall_clock):
    """Enable collision-checked arm control only by explicit deployment selection."""
    name = os.environ.get("GALBOT_JOY_ARM_BACKEND", "disabled")
    if name == "disabled":
        return None
    if name != "ik_pvt":
        raise ValueError(f"未识别的手臂控制后端 {name!r}")
    effort = float(os.environ.get("GALBOT_JOY_GRIPPER_EFFORT", str(GRIPPER_EFFORT)))
    return IkPvtBackend(robot, sdk, wall_clock, effort)


class ArmController:
    """Apply rate-limited non-accumulating pose and tool goals behind SDK ownership."""

    def __init__(self, robot, sdk, clock=time.monotonic_ns, wall_clock=time.time_ns,
                 backend_factory=_configured_backend):
        """Initialize local arm control state without calling physical setters."""
        self._backend = backend_factory(robot, sdk, wall_clock) if backend_factory else None
        self._clock = clock
        self._pose_arm = ARM_NONE
        self._tool_arm = ARM_NONE
        self._next_pose_ns = 0
        self._next_tool_ns = 0

    def prepare(self):
        """Finish read-only planner startup before any motion command is accepted."""
        if self._backend is not None:
            self._backend.prepare()

    def drive(self, command, verify_current):
        """Stop each released arm axis and preserve the gripper's last grasp."""
        if not command.enabled or command.arm == ARM_NONE:
            self.stop()
            return
        moving_pose = any(command.linear) or any(command.angular)
        if not moving_pose:
            self._hold_pose()
        if not command.gripper:
            self._hold_tool()
        if not (moving_pose or command.gripper):
            return
        if self._backend is None:
            raise RuntimeError("当前没有已验证的单臂控制配置")
        now = self._clock()
        if moving_pose and now >= self._next_pose_ns:
            self._move_pose(command, verify_current)
        if command.gripper and now >= self._next_tool_ns:
            if self._tool_arm not in (ARM_NONE, command.arm):
                raise RuntimeError("切换手臂前必须结束上一个夹爪手动动作")
            self._next_tool_ns = self._clock() + GRIPPER_UPDATE_NS
            self._tool_arm = command.arm
            self._backend.move_tool(command.arm, command.gripper, verify_current)

    def _move_pose(self, command, verify_current):
        """Read fresh pose and joint state, then send just one small owned target."""
        if self._pose_arm not in (ARM_NONE, command.arm):
            raise RuntimeError("切换手臂前必须撤销上一个末端目标")
        current = self._backend.read_pose(command.arm, verify_current)
        self._next_pose_ns = self._clock() + ARM_UPDATE_NS
        verify_current()
        self._pose_arm = command.arm
        self._backend.send_pose(
            command.arm, current, command.linear, command.angular, verify_current
        )

    def _hold_pose(self):
        """Hold only the previously commanded arm; retry via outer cleanup if this fails."""
        if self._pose_arm != ARM_NONE:
            self._backend.hold_pose(self._pose_arm)
            self._pose_arm = ARM_NONE

    def _hold_tool(self):
        """Close the prior gripper action and leave its grasp in place."""
        if self._tool_arm != ARM_NONE:
            self._backend.hold_tool(self._tool_arm)
            self._tool_arm = ARM_NONE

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
