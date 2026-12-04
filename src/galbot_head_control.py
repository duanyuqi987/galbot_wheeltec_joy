"""Bounded G1 head targets and measured hold for the native head PVT group."""

import math
import time

from galbot_joint_trajectory import (TRAVEL_SECONDS, ScopedJointTrajectory, joint_trajectory,
                                     pvt_clear_target, pvt_hold_target)
from galbot_teleop_protocol import HEAD_LIMITS, MODE_HEAD, validate
from galbot_torso_control import fresh_feedback


HEAD_GROUP = "head"
HEAD_CONTROLLER = "head_pvt_ctrl"
HEAD_JOINTS = ("head_joint1", "head_joint2")
# G1 v2.2 URDF hard limits, with tighter soft limits for commanded motion.
HARD_LIMITS = ((-1.5208, 1.5208), (-0.2143461, 0.4935988))
SOFT_LIMITS = ((-1.40, 1.40), (-0.18, 0.45))
STEP_SECONDS = TRAVEL_SECONDS
UPDATE_NS = 40_000_000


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
        self._trajectory = ScopedJointTrajectory(robot, sdk, clock, HEAD_GROUP,
                                                 HEAD_CONTROLLER, HEAD_JOINTS,
                                                 rate_limits=HEAD_LIMITS)
        self._next_update_ns = 0

    def prepare(self):
        """Check live feedback and SDK message shape without sending an SDK request to move."""
        controller = self._robot.get_active_controller(HEAD_GROUP)
        if not isinstance(controller, str) or not controller:
            raise RuntimeError("头部原生控制器反馈无效")
        positions = self._feedback()
        joint_trajectory(self._sdk, HEAD_JOINTS, positions, positions)
        pvt_hold_target(self._sdk, HEAD_GROUP, HEAD_JOINTS, positions)
        pvt_clear_target(self._sdk, HEAD_GROUP)

    def _feedback(self, verify_current=lambda: None):
        """Read and validate exactly the two head joints, with optional source checkpoints."""
        verify_current()
        states = self._robot.get_joint_states(joint_names=list(HEAD_JOINTS))
        verify_current()
        return head_position(states, self._wall_clock())

    def _require_controller(self, verify_current=lambda: None):
        """Check the SDK's controller cache after explicit head-scoped management."""
        verify_current()
        controller = self._robot.get_active_controller(HEAD_GROUP)
        verify_current()
        if controller != HEAD_CONTROLLER:
            raise RuntimeError(f"头部作用域控制器异常 {controller!r}")

    def drive(self, command, verify_current):
        """Validate a head-only command and issue at most one finite live target."""
        if validate(command).mode != MODE_HEAD:
            raise ValueError("头部控制器只接受头部模式")
        if not command.moving:
            self.stop()
            return
        verify_current()
        now_ns = self._clock()
        if now_ns < self._next_update_ns or not self._trajectory.ready(verify_current):
            return
        self._next_update_ns = now_ns + UPDATE_NS
        if not self._trajectory.owned:
            positions = self._feedback(verify_current)
            if positions == _step_from(positions, command.head):
                return
            self._trajectory.acquire(verify_current)
            verify_current()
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
        self._trajectory.send(positions, goal, verify_current)

    def stop(self):
        """Immediately hold the owned head angles or retry only unresolved cleanup."""
        self._next_update_ns = 0
        self._trajectory.hold(self._feedback)
