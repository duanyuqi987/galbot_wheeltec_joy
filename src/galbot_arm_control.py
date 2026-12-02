"""Bounded arm/TCP and gripper targets, independent of ROS and the physical SDK import."""

import math
import os
import time

from galbot_teleop_protocol import ARM_LEFT, ARM_NONE, ARM_RIGHT
from galbot_torso_control import fresh_feedback


POSE_STEP_SECONDS = 0.10
MAX_POSE_DELTA = 0.002
MAX_ROTATION_DELTA = math.radians(0.5)
POSE_DURATION = 0.15
ARM_UPDATE_NS = 50_000_000
GRIPPER_STEP_SECONDS = 0.25
GRIPPER_UPDATE_NS = 250_000_000
FEEDBACK_TIMEOUT_MS = 30
SIDE_NAMES = {ARM_LEFT: "left_arm", ARM_RIGHT: "right_arm"}
# G1 v2.2 limit_plb/limit_pub of the installed per-arm PvtPose controllers.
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
    angle = min(MAX_ROTATION_DELTA, norm * POSE_STEP_SECONDS)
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
    horizon = min(POSE_STEP_SECONDS, MAX_POSE_DELTA / norm) if norm else 0.0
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
        if not lower <= state.position <= upper:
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


def pvt_pose_target(sdk, side, pose):
    """Encode a short override for one arm's native base-frame FrameTriad task."""
    mount = f"{side}_end_effector_mount_link"
    header = sdk.Header()
    header.frame_id = "base_link"
    point = sdk.Point()
    point.x, point.y, point.z = pose[:3]
    quat = sdk.Quaternion()
    quat.x, quat.y, quat.z, quat.w = pose[3:]
    native_pose = sdk.Pose()
    native_pose.position = point
    native_pose.orientation = quat
    triad = sdk.FrameTriad()
    triad.header = header
    triad.pose = native_pose
    triad.body_frame_id = mount
    triad.reference_frame_id = "base_link"
    command = sdk.TaskCommand()
    command.time_from_start_s = POSE_DURATION
    command.subtask_commands = [triad]
    config = sdk.TargetConfig()
    config.target_type = sdk.TARGET_TYPE_PROVERRIDE
    config.target_data = sdk.TARGET_DATA_FRAME_POSE
    config.target_sampling = sdk.TargetSampling.TARGET_SAMPLING_S_CURVE_PROFILE
    task = sdk.TargetTaskTrajectory()
    task.target_config = config
    task.group_names = [side]
    task.subtask_names = [mount]
    task.task_commands = [command]
    target = sdk.SingoriXTarget()
    target.target_task_trajectory_map = {side: task}
    return target


def pvt_clear_target(sdk, side):
    """Remove only the owned arm task; the grippers and other groups stay outside its scope."""
    config = sdk.TargetConfig()
    config.target_type = sdk.TARGET_TYPE_CLEAR
    task = sdk.TargetTaskTrajectory()
    task.target_config = config
    task.group_names = [side]
    target = sdk.SingoriXTarget()
    target.target_task_trajectory_map = {side: task}
    return target


class PvtPoseBackend:
    """Send bounded native targets to one G1 v2.2 PvtPose controller."""

    def __init__(self, robot, sdk, wall_clock, grip_effort=GRIPPER_EFFORT):
        """Store bindings and track ownership without contacting physical controllers."""
        if not 0 < grip_effort <= GRIPPER_EFFORT:
            raise ValueError("夹爪力矩配置超出遥控许可范围")
        self._grip_effort = grip_effort
        self._robot = robot
        self._sdk = sdk
        self._wall_clock = wall_clock
        self._active = ARM_NONE
        self._needs_hold = ARM_NONE
        self._held = set()
        self._torso_xyz = None
        self._opening = {}

    def _check(self, status, operation):
        """Require SDK success for each individual write, including both hold steps."""
        if status != self._sdk.ControlStatus.SUCCESS:
            raise RuntimeError(f"{operation}失败 {status!r}")

    def _transform(self, frame):
        """Read a recent transform in base coordinates within a short native timeout."""
        transform = self._robot.get_transform("base_link", frame, 0, FEEDBACK_TIMEOUT_MS)
        return measured_pose(transform, self._wall_clock())

    def _check_workspace(self, pose):
        """Reject implausible positions relative to the torso before an override."""
        offset = (value - torso for value, torso in zip(pose[:3], self._torso_xyz))
        if math.hypot(*offset) > MAX_TORSO_RADIUS_M:
            raise RuntimeError("手臂末端超出相对躯干的工作范围")

    def read_pose(self, arm, verify_current):
        """Validate selected arm joints and both transforms without switching control modes."""
        verify_current()
        side = SIDE_NAMES[arm]
        joint_limits = {f"{side}_joint{i}": bounds
                        for i, bounds in enumerate(ARM_LIMITS[arm], 1)}
        states = self._robot.get_joint_states(joint_names=list(joint_limits))
        checked_joint_feedback(states, joint_limits, self._wall_clock())
        self._torso_xyz = self._transform("torso_base_link")[:3]
        pose = self._transform(f"{side}_end_effector_mount_link")
        self._check_workspace(pose)
        return pose

    def _activate(self, arm, verify_current):
        """Select the arm controller or restart a held arm after its old task was cleared."""
        side = SIDE_NAMES[arm]
        verify_current()
        self._needs_hold = arm
        if arm in self._held:
            self._held.remove(arm)
            self._check(self._robot.start_controller(side), f"{side} 控制器恢复")
        else:
            self._check(self._robot.switch_controller(f"{side}_pvt_pose_ctrl"),
                        f"{side} 控制器切换")
        self._active = arm
        verify_current()

    def send_pose(self, arm, current, linear, angular, verify_current):
        """Refresh feedback after management calls; publish at most one fresh small goal."""
        if self._needs_hold not in (ARM_NONE, arm):
            raise RuntimeError("切换手臂前必须停止旧控制器并撤销旧目标")
        if self._active != arm:
            self._activate(arm, verify_current)
            current = self.read_pose(arm, verify_current)
        target_pose = pose_target(current, linear, angular)
        self._check_workspace(target_pose)
        target = pvt_pose_target(self._sdk, SIDE_NAMES[arm], target_pose)
        verify_current()
        self._needs_hold = arm
        self._check(self._robot.publish_target(target), "手臂末端目标发送")

    def hold_pose(self, arm):
        """Request the selected MCU hold and task CLEAR independently; retain failures for retry."""
        if self._needs_hold != arm:
            return
        side = SIDE_NAMES[arm]
        errors = []
        for action, operation in (
                ("控制器持姿", lambda: self._robot.stop_controller(side)),
                ("末端目标清除", lambda: self._robot.publish_target(pvt_clear_target(self._sdk, side)))):
            try:
                self._check(operation(), f"{side} {action}")
            except Exception as error:
                errors.append(str(error))
        if errors:
            raise RuntimeError("。 ".join(errors))
        self._held.add(arm)
        self._active = ARM_NONE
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
        target = gripper_target(state.width, rate, *GRIPPER_LIMITS)
        if state.is_moving or target is None:
            return
        verify_current()
        if rate > 0:
            self._opening[arm] = (target, rate)
        self._send_gripper(tool, target, abs(rate))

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
    """Enable direct single-arm native commands only by explicit deployment selection."""
    name = os.environ.get("GALBOT_JOY_ARM_BACKEND", "disabled")
    if name == "disabled":
        return None
    if name != "pvt_pose":
        raise ValueError(f"未识别的手臂控制后端 {name!r}")
    effort = float(os.environ.get("GALBOT_JOY_GRIPPER_EFFORT", str(GRIPPER_EFFORT)))
    return PvtPoseBackend(robot, sdk, wall_clock, effort)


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
