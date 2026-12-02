"""Bounded arm/TCP and gripper targets, independent of ROS and the physical SDK import."""

import math
import time

from galbot_teleop_protocol import ARM_NONE
from galbot_torso_control import fresh_feedback


POSE_STEP_SECONDS = 0.25
MAX_POSE_DELTA = 0.005
MAX_ROTATION_DELTA = math.radians(1.25)
GRIPPER_STEP_SECONDS = 0.25
ARM_UPDATE_NS = 250_000_000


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


class ArmController:
    """Apply rate-limited non-accumulating pose and tool goals behind SDK ownership."""

    def __init__(self, robot, sdk, clock=time.monotonic_ns, wall_clock=time.time_ns,
                 backend_factory=None):
        """Initialize local arm control state without calling physical setters."""
        self._backend = backend_factory(robot, sdk, wall_clock) if backend_factory else None
        self._clock = clock
        self._pose_arm = ARM_NONE
        self._next_pose_ns = 0
        self._next_tool_ns = 0

    def drive(self, command, verify_current):
        """Stop pose movement at zero while preserving the gripper's last grasp."""
        if not command.enabled or command.arm == ARM_NONE:
            self.stop()
            return
        moving_pose = any(command.linear) or any(command.angular)
        if not moving_pose:
            self._hold_pose()
        if not (moving_pose or command.gripper):
            return
        if self._backend is None:
            raise RuntimeError("当前没有已验证的单臂控制配置")
        now = self._clock()
        if moving_pose and now >= self._next_pose_ns:
            self._move_pose(command, verify_current)
        if command.gripper and now >= self._next_tool_ns:
            self._next_tool_ns = self._clock() + ARM_UPDATE_NS
            self._backend.move_tool(command.arm, command.gripper, verify_current)

    def _move_pose(self, command, verify_current):
        """Read fresh pose and joint state, then send just one small owned target."""
        if self._pose_arm not in (ARM_NONE, command.arm):
            raise RuntimeError("切换手臂前必须撤销上一个末端目标")
        current = self._backend.read_pose(command.arm, verify_current)
        target = pose_target(current, command.linear, command.angular)
        self._next_pose_ns = self._clock() + ARM_UPDATE_NS
        verify_current()
        self._pose_arm = command.arm
        self._backend.send_pose(command.arm, target, verify_current)

    def _hold_pose(self):
        """Hold only the previously commanded arm; retry via outer cleanup if this fails."""
        if self._pose_arm != ARM_NONE:
            self._backend.hold_pose(self._pose_arm)
            self._pose_arm = ARM_NONE

    def stop(self):
        """Clear temporary arm references and request hold without touching either gripper."""
        self._hold_pose()
        self._next_pose_ns = 0
        self._next_tool_ns = 0
