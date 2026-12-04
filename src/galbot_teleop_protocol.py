"""Validation and versioned IPC for the Galbot teleoperation command."""

from dataclasses import dataclass, replace
import math
import struct


MODE_BASE, MODE_ARM, MODE_HEAD, MODE_LEAN, MODE_LEAN_LOWER = 0, 1, 2, 3, 4
ARM_NONE, ARM_LEFT, ARM_RIGHT = 0, 1, 2
COMMAND_TIMEOUT_NS = 300_000_000
SDK_READY = b"galbot-teleop-ready/arms-head-lean-6"
ZERO2 = (0.0, 0.0)
ZERO3 = (0.0, 0.0, 0.0)
ZERO4 = (0.0, 0.0, 0.0, 0.0)
BODY_LIMITS = (0.35, 0.20, 0.02, 0.30)
HEAD_LIMITS = (0.12, 0.08)
LEAN_LIMIT = 0.04  # leg_joint3 radians per second
LOWER_LEAN_LIMIT = 0.02  # leg_joint2 radians per second
LEAN_LIMITS = {MODE_LEAN: LEAN_LIMIT, MODE_LEAN_LOWER: LOWER_LEAN_LIMIT}
# Cartesian and rotation rate norms in m/s and rad/s.
ARM_NORMAL_LIMITS = (0.030, math.radians(7.0))
ARM_FINE_LIMITS = (0.005, math.radians(1.0))
ROS_ARM_NORMAL_LIMITS = (0.020, math.radians(5.0))
GRIPPER_NORMAL_MPS = 0.020
GRIPPER_FINE_MPS = 0.005
ROS_GRIPPER_MAX_MPS = 0.010
# Source monotonic time, epoch, mode/arm/enabled/rotation/precision,
# then base X, waist, torso, base yaw, arm XYZ, arm RPY, gripper, head yaw/pitch, torso lean.
# Flags distinguish authorized source and physical neutral; the final uint64 identifies a point.
PACKET = struct.Struct("!QQ7B14dQ")
UINT64_MAX = (1 << 64) - 1


@dataclass(frozen=True)
class Command:
    """Validated mode and velocities with base channels in SDK bridge order."""

    epoch: int = 0
    mode: int = MODE_BASE
    arm: int = ARM_NONE
    enabled: bool = False
    rotation_mode: bool = False
    precision: bool = False
    body: tuple = ZERO4
    linear: tuple = ZERO3
    angular: tuple = ZERO3
    gripper: float = 0.0
    head: tuple = ZERO2
    lean: float = 0.0
    physical_neutral: bool = False
    point_id: int = 0

    @property
    def scope(self):
        """A mode, arm or rotation-layer change requires a new epoch."""
        return self.mode, self.arm, self.rotation_mode

    @property
    def speeds(self):
        """Flatten the independent velocity channels in the IPC wire order."""
        return (*self.body, *self.linear, *self.angular, self.gripper, *self.head, self.lean)

    def stopped(self):
        """Preserve route metadata in a zero, disabled cancellation."""
        return Command(self.epoch, self.mode, self.arm, False, self.rotation_mode, self.precision)

    @property
    def moving(self):
        """True if any channel actually requests movement."""
        return any(self.speeds)

    def with_speeds(self, values):
        """Return a command with the same authorization and replacement speeds."""
        return Command(
            self.epoch, self.mode, self.arm, self.enabled, self.rotation_mode, self.precision,
            tuple(values[:4]), tuple(values[4:7]), tuple(values[7:10]), values[10],
            tuple(values[11:13]), values[13], self.physical_neutral,
            self.point_id if any(values[4:10]) else 0,
        )


def _limit_vector(values, limit):
    """Allow representational roundoff at the limit and reduce it back to the limit."""
    norm = math.hypot(*values)
    if norm <= limit:
        return values
    if norm > limit * (1.0 + 1e-12) or not math.isfinite(norm):
        raise ValueError("手臂速度超限或包含非有限数值")
    scale = (limit / norm) * (1.0 - 1e-15)
    return tuple(value * scale for value in values)


def validate(command, *, legacy_ros=False):
    """Validate shared limits, using the original rate norms during ROS conversion."""
    if type(command.epoch) is not int or not 0 <= command.epoch <= UINT64_MAX:
        raise ValueError("遥控 epoch 超出范围")
    if type(command.point_id) is not int or not 0 <= command.point_id <= UINT64_MAX:
        raise ValueError("手臂点按编号超出范围")
    if (type(command.mode) is not int or command.mode not in (MODE_BASE, MODE_ARM, MODE_HEAD, *LEAN_LIMITS) or
            type(command.arm) is not int or command.arm not in (ARM_NONE, ARM_LEFT, ARM_RIGHT)):
        raise ValueError("遥控模式或选臂无效")
    if any(type(flag) is not bool for flag in
           (command.enabled, command.rotation_mode, command.precision, command.physical_neutral)):
        raise ValueError("遥控授权标志无效")
    if (len(command.body) != 4 or len(command.linear) != 3 or len(command.angular) != 3 or
            len(command.head) != 2):
        raise ValueError("遥控速度分量数量无效")
    if not all(math.isfinite(value) for value in command.speeds):
        raise ValueError("遥控速度包含非有限数值")
    if command.physical_neutral and (command.mode != MODE_ARM or command.enabled or command.moving):
        raise ValueError("只有真实机械臂中立零帧可以标记物理回中")
    if command.point_id and (legacy_ros or command.mode != MODE_ARM or not command.enabled or
                             command.arm == ARM_NONE or not any((*command.linear, *command.angular))):
        raise ValueError("点按必须来自已使能、选臂且方向有效的独立手臂指令")
    if not command.enabled and command.moving:
        raise ValueError("未使能的遥控指令包含运动")
    if command.mode in LEAN_LIMITS:
        if (legacy_ros or command.arm != ARM_NONE or command.rotation_mode or command.precision or
                any(command.speeds[:-1]) or abs(command.lean) > LEAN_LIMITS[command.mode]):
            raise ValueError("躯干俯仰作用域、来源或速度无效")
        return command
    if command.lean:
        raise ValueError("躯干俯仰动作必须独占执行")
    if command.mode == MODE_HEAD:
        return _validate_head(command)
    if any(command.head):
        raise ValueError("头部动作只能在头部模式下发送")
    if command.mode == MODE_BASE:
        if (command.arm != ARM_NONE or command.rotation_mode or
                any((*command.linear, *command.angular, command.gripper))):
            raise ValueError("底盘模式包含手臂动作")
        if any(abs(value) > limit for value, limit in zip(command.body, BODY_LIMITS)):
            raise ValueError("底盘或躯干速度超限")
        return command
    if any(command.body) or (command.arm == ARM_NONE and command.enabled):
        raise ValueError("手臂模式包含底盘动作，或在未选臂时使能")
    if any(command.linear if command.rotation_mode else command.angular):
        raise ValueError("手臂速度与当前平移或姿态层不符")
    normal_limits = ROS_ARM_NORMAL_LIMITS if legacy_ros else ARM_NORMAL_LIMITS
    linear_limit, angular_limit = ARM_FINE_LIMITS if command.precision else normal_limits
    if abs(command.gripper) > (GRIPPER_FINE_MPS if command.precision else GRIPPER_NORMAL_MPS):
        raise ValueError("夹爪速度超限")
    linear = _limit_vector(command.linear, linear_limit)
    angular = _limit_vector(command.angular, angular_limit)
    return command.with_speeds((*command.body, *linear, *angular, command.gripper, *ZERO2, 0.0))


def _validate_head(command):
    """Require an isolated yaw/pitch request and the native head speed limits."""
    if (command.arm != ARM_NONE or command.rotation_mode or command.precision or
            any((*command.body, *command.linear, *command.angular, command.gripper))):
        raise ValueError("头部模式包含其他执行器或手臂配置")
    if any(abs(value) > limit for value, limit in zip(command.head, HEAD_LIMITS)):
        raise ValueError("头部速度超限")
    return command


def validate_ros_source(command):
    """Enforce original ROS arm and tool limits on the already validated SDK packet."""
    if command.mode not in (MODE_BASE, MODE_ARM) or command.physical_neutral or command.point_id:
        raise ValueError("ROS 遥控消息只支持底盘与手臂模式")
    linear_limit, angular_limit = ARM_FINE_LIMITS if command.precision else ROS_ARM_NORMAL_LIMITS
    if math.hypot(*command.linear) > linear_limit or math.hypot(*command.angular) > angular_limit:
        raise ValueError("ROS 手臂速度超限")
    if abs(command.gripper) > ROS_GRIPPER_MAX_MPS:
        raise ValueError("ROS 夹爪速度超限")
    return command


def from_ros(message):
    """Convert the frozen ROS fields and apply the legacy source limit."""
    linear = message.arm_velocity.linear
    angular = message.arm_velocity.angular
    command = validate(Command(
        message.epoch, message.mode, message.arm, message.enabled, message.rotation_mode,
        message.precision, (message.base_linear, message.waist_rate, message.torso_rate,
                            message.base_yaw),
        (linear.x, linear.y, linear.z), (angular.x, angular.y, angular.z), message.gripper_rate,
    ), legacy_ros=True)
    return validate_ros_source(command)


def source_stamp_ns(stamp):
    """Return the original Joy epoch nanoseconds, including zero for an idle startup frame."""
    if (type(stamp.sec) is not int or type(stamp.nanosec) is not int or stamp.sec < 0 or
            not 0 <= stamp.nanosec < 1_000_000_000):
        raise ValueError("遥控采样时间戳格式无效")
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def pack(sample_ns, command, live=True):
    """Encode qualified source time or an explicit cancel-only heartbeat."""
    return PACKET.pack(
        sample_ns, command.epoch, command.mode, command.arm, command.enabled,
        command.rotation_mode, command.precision, live, command.physical_neutral,
        *command.speeds, command.point_id,
    )


def unpack(packet):
    """Decode and revalidate the entire packet in the independent SDK process."""
    sent_ns, epoch, mode, arm, enabled, rotation, precision, live, neutral, *values, point_id = PACKET.unpack(packet)
    if any(flag not in (0, 1) for flag in (enabled, rotation, precision, live, neutral)):
        raise ValueError("SDK 遥控授权标志无效")
    base = Command(epoch, mode, arm, bool(enabled), bool(rotation), bool(precision),
                   physical_neutral=bool(neutral)).with_speeds(values)
    cmd = validate(replace(base, point_id=point_id))
    if point_id > sent_ns:
        raise ValueError("手臂点按编号晚于原始采样")
    if not live and (sent_ns != 0 or cmd.enabled or cmd.physical_neutral):
        raise ValueError("仅取消的 SDK 心跳不能包含来源时间或授权")
    return sent_ns, cmd, bool(live)


def verify_order(previous, command):
    """Reject epoch rollback or reuse with inconsistent control metadata."""
    if previous is None:
        return
    if command.epoch < previous.epoch:
        raise ValueError("遥控 epoch 倒退")
    if command.epoch != previous.epoch:
        return
    if command.scope != previous.scope:
        raise ValueError("遥控模式、选臂或姿态层变化时必须更新 epoch")
    if previous.point_id and command.point_id:
        if command.point_id < previous.point_id or command.precision != previous.precision:
            raise ValueError("手臂点按编号倒退或未经重授权切换档位")
        if (command.point_id == previous.point_id and
                (command.linear, command.angular) != (previous.linear, previous.angular)):
            raise ValueError("同一手臂点按编号的方向发生改变")


def _crosses_motion_epoch(previous, command):
    """Preserve independent BASE shoulders, but require a barrier around scoped motion."""
    return (previous is not None and previous.epoch != command.epoch and
            (previous.mode != MODE_BASE or command.mode != MODE_BASE))


class CommandGate:
    """Stop across scoped motion epochs and require a fresh source zero before resuming."""

    def __init__(self):
        """Start unarmed even if the SDK process is already initialized."""
        self.last = None
        self.armed = False

    def observe(self, command):
        """Update route metadata and report transitions that must stop prior SDK goals."""
        verify_order(self.last, command)
        boundary = _crosses_motion_epoch(self.last, command)
        self.last = command
        if boundary:
            self.armed = False
        return boundary

    def allow(self, observed_zero):
        """Only an actually received valid zero frame can open an unarmed generation."""
        self.armed = self.armed or observed_zero
        return self.armed


class PacketBatch:
    """Coalesce packets without losing cancellation, partial releases, or fresh zero evidence."""

    def __init__(self, previous=None, active_command=None):
        """Track route order and revocations of the active scoped command."""
        self.previous = previous
        self._active_command = active_command
        self.scope_revoked = False
        self.tool_revoked = False
        self._point_blocked = False
        self.latest = None
        self.zero_ns = None
        self.physical_neutral_ns = None
        self.oldest_arm_motion_ns = None
        self.last_sample_ns = None
        self.stopped = None
        self.cancel = False
        self.crossed_scope_boundary = False

    def _revokes_active(self, command, live):
        """Recognize a partial release or reversal before later packets can cover it."""
        active = self._active_command
        if active is None:
            return False
        if (not live or not command.enabled or command.epoch != active.epoch or
                command.scope != active.scope):
            return True
        if active.point_id:
            if not command.point_id:
                return True
            before, after = active.gripper, command.gripper
            if before and (not after or (before < 0) != (after < 0)):
                self.tool_revoked = True
            return False
        return any(before and (not after or (before < 0) != (after < 0))
                   for before, after in zip(active.speeds, command.speeds))

    def add(self, sample_ns, command, live):
        """Keep cancellation across epochs, plus zero axes across compatible BASE epochs."""
        verify_order(self.previous, command)
        self.scope_revoked = self.scope_revoked or self._revokes_active(command, live)
        if self.previous is not None and command.epoch != self.previous.epoch:
            if _crosses_motion_epoch(self.previous, command):
                self.crossed_scope_boundary = True
                self.stopped = None
                self._point_blocked = False
            self.zero_ns = None
            self.physical_neutral_ns = None
        self.previous = command
        if live:
            if self.last_sample_ns is not None and sample_ns < self.last_sample_ns:
                raise ValueError("SDK 遥控采样时间倒退")
            self.last_sample_ns = sample_ns
            if command.mode == MODE_ARM and not command.point_id:
                self._point_blocked = True
            if command.mode == MODE_ARM and command.moving and self.oldest_arm_motion_ns is None:
                self.oldest_arm_motion_ns = sample_ns
            if command.physical_neutral:
                self.physical_neutral_ns = sample_ns
        else:
            self.cancel = True
        self.latest = (sample_ns, command)
        zeros = tuple(value == 0.0 for value in command.speeds)
        self.stopped = zeros if self.stopped is None else tuple(
            seen or zero for seen, zero in zip(self.stopped, zeros)
        )
        if live and not command.moving:
            self.zero_ns = sample_ns

    def result(self):
        """Use the latest route and speeds behind latched cancellation and partial stops."""
        if self.latest is None:
            return None
        sample_ns, command = self.latest
        if self.cancel:
            return 0, command.stopped(), None, False, self.crossed_scope_boundary
        speeds = [0.0 if stopped else value
                  for stopped, value in zip(self.stopped, command.speeds)]
        if command.point_id:
            # A point is indivisible. Per-axis zeroes from another point cannot bend its direction.
            speeds[4:10] = (*ZERO3, *ZERO3) if self._point_blocked else command.speeds[4:10]
        if self.tool_revoked:
            speeds[10] = 0.0
        return sample_ns, command.with_speeds(speeds), self.zero_ns, True, self.crossed_scope_boundary
