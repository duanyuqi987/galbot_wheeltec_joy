"""Bounded G1 head targets and measured hold for the native head PVT group."""

import math
import time

from galbot_arm_control import pvt_clear_target
from galbot_teleop_protocol import MODE_HEAD, validate
from galbot_torso_control import fresh_feedback


HEAD_GROUP = "head"
HEAD_CONTROLLER = "head_pvt_ctrl"
HEAD_JOINTS = ("head_joint1", "head_joint2")
# G1 v2.2 URDF hard limits, with tighter soft limits for commanded motion.
HARD_LIMITS = ((-1.5208, 1.5208), (-0.2143461, 0.4935988))
SOFT_LIMITS = ((-1.40, 1.40), (-0.18, 0.45))
STEP_SECONDS = 0.05
TARGET_DURATION = 0.15
UPDATE_NS = 100_000_000


def head_joint_target(sdk, positions):
    """Build one native position target with two head joints and zero end velocities."""
    if len(positions) != len(HEAD_JOINTS) or not all(
            lower <= angle <= upper for angle, (lower, upper) in zip(positions, HARD_LIMITS)):
        raise ValueError("头部目标关节数量或角度超出硬限")
    config = sdk.TargetConfig()
    config.target_type = sdk.TARGET_TYPE_PROVERRIDE
    config.target_data = sdk.TARGET_DATA_JOINT_POSITION
    config.target_sampling = sdk.TargetSampling.TARGET_SAMPLING_S_CURVE_PROFILE
    command = sdk.GroupCommand()
    command.time_from_start_s = TARGET_DURATION
    joints = []
    for position in positions:
        joint = sdk.JointCommand()
        joint.position = position
        joint.velocity = 0.0
        joints.append(joint)
    command.joint_commands = joints
    group = sdk.TargetGroupTrajectory()
    group.target_config = config
    group.joint_names = list(HEAD_JOINTS)
    group.group_commands = [command]
    target = sdk.SingoriXTarget()
    target.target_group_trajectory_map = {HEAD_GROUP: group}
    return target


def head_position(states, wall_ns):
    """Return fresh head feedback in joint order, rejecting malformed or out-of-hard-limit data."""
    limits = dict(zip(HEAD_JOINTS, HARD_LIMITS))
    positions = {}
    for state in states:
        name = state.joint_name
        if name not in limits or name in positions:
            raise RuntimeError("头部反馈包含重复或非头部关节")
        if not fresh_feedback(state.timestamp_ns, wall_ns):
            raise RuntimeError(f"头部关节 {name} 反馈时间戳异常或过期")
        lower, upper = limits[name]
        if not math.isfinite(state.position) or not lower <= state.position <= upper:
            raise RuntimeError(f"头部关节 {name} 实测角度超出硬限")
        positions[name] = state.position
    if len(positions) != len(HEAD_JOINTS):
        raise RuntimeError("头部反馈关节缺失")
    return tuple(positions[name] for name in HEAD_JOINTS)


def _step_from(positions, rates):
    """Bound each step separately and only allow inward travel beyond a soft limit."""
    yaw, pitch = rates
    # Positive protocol pitch is upwards and the physical pitch joint turns negatively.
    return tuple(_step_axis(angle, rate, lower, upper)
                 for angle, rate, (lower, upper) in zip(positions, (yaw, -pitch), SOFT_LIMITS))


def _step_axis(angle, rate, lower, upper):
    """Advance a measured angle by at most one step, preserving an idle or outward axis."""
    if rate > 0.0 and angle < upper:
        return min(upper, angle + rate * STEP_SECONDS)
    if rate < 0.0 and angle > lower:
        return max(lower, angle + rate * STEP_SECONDS)
    return angle


class HeadController:
    """Own, update, and hold only the G1 head PVT controller after a live command."""

    def __init__(self, robot, sdk, clock=time.monotonic_ns, wall_clock=time.time_ns):
        """Store injected clocks and SDK references without taking controller ownership."""
        self._robot = robot
        self._sdk = sdk
        self._clock = clock
        self._wall_clock = wall_clock
        self._owned = False
        self._next_update_ns = 0

    def prepare(self):
        """Check live feedback and SDK message shape without sending an SDK request to move."""
        controller = self._robot.get_active_controller(HEAD_GROUP)
        if not isinstance(controller, str) or not controller:
            raise RuntimeError("头部原生控制器反馈无效")
        head_joint_target(self._sdk, self._feedback())
        pvt_clear_target(self._sdk, HEAD_GROUP)

    def _feedback(self, verify_current=lambda: None):
        """Read and validate exactly the two head joints, with optional source checkpoints."""
        verify_current()
        states = self._robot.get_joint_states(joint_names=list(HEAD_JOINTS))
        verify_current()
        return head_position(states, self._wall_clock())

    def _check(self, status, operation):
        """Require success for a single SDK motion or cleanup operation."""
        if status != self._sdk.ControlStatus.SUCCESS:
            raise RuntimeError(f"头部{operation}失败 {status!r}")

    def _require_controller(self, verify_current=lambda: None):
        """Check the SDK's controller cache after explicit head-scoped management."""
        verify_current()
        controller = self._robot.get_active_controller(HEAD_GROUP)
        verify_current()
        if controller != HEAD_CONTROLLER:
            raise RuntimeError(f"头部作用域控制器异常 {controller!r}")

    def _acquire(self, verify_current):
        """Switch only the head controller and establish cleanup responsibility on success."""
        verify_current()
        self._check(self._robot.switch_controller(HEAD_CONTROLLER), "控制器切换")
        self._owned = True
        verify_current()

    def drive(self, command, verify_current):
        """Validate a head-only command and issue at most one finite live target."""
        if validate(command).mode != MODE_HEAD:
            raise ValueError("头部控制器只接受头部模式")
        if not command.moving:
            self.stop()
            return
        verify_current()
        if self._clock() < self._next_update_ns:
            return
        if not self._owned:
            positions = self._feedback(verify_current)
            if positions == _step_from(positions, command.head):
                self._next_update_ns = self._clock() + UPDATE_NS
                return
            self._acquire(verify_current)
        self._send_step(command.head, verify_current)

    def _send_step(self, rates, verify_current):
        """Rebase the target on feedback after controller management and check before publishing."""
        self._require_controller(verify_current)
        positions = self._feedback(verify_current)
        goal = _step_from(positions, rates)
        if goal == positions:
            self.stop()
            self._next_update_ns = self._clock() + UPDATE_NS
            return
        target = head_joint_target(self._sdk, goal)
        verify_current()
        self._check(self._robot.publish_target(target), "关节目标发送")
        verify_current()
        self._next_update_ns = self._clock() + UPDATE_NS

    def _stop_and_clear(self):
        """Try both head-only cleanup operations independently and collect their failures."""
        errors = []
        for name, operation in (
                ("控制器停止", lambda: self._robot.stop_controller(HEAD_GROUP)),
                ("关节组目标清除", lambda: self._robot.publish_target(
                    pvt_clear_target(self._sdk, HEAD_GROUP)))):
            try:
                self._check(operation(), name)
            except Exception as error:
                errors.append(str(error))
        return errors

    def _hold(self):
        """Restart the cleared head controller and hold only its measured physical position."""
        self._feedback()
        self._check(self._robot.start_controller(HEAD_GROUP), "保持控制器启动")
        self._require_controller()
        target = head_joint_target(self._sdk, self._feedback())
        self._check(self._robot.publish_target(target), "实测关节保持发送")

    def stop(self):
        """Hold an acquired head group; a failed hold is followed by a scoped clear."""
        self._next_update_ns = 0
        if not self._owned:
            return
        errors = self._stop_and_clear()
        if not errors:
            try:
                self._hold()
            except Exception as error:
                errors.append(str(error))
                errors.extend(self._stop_and_clear())
        if errors:
            raise RuntimeError("。 ".join(errors))
        self._owned = False
