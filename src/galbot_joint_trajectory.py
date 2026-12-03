"""Sample one validated joint segment and manage only its native SDK group."""

import math


POINT_SPACING_S = 0.008
POINT_COUNT = 25
TRAJECTORY_NS = 200_000_000
STATUS_GRACE_NS = 150_000_000
# Match the native set_joint_commands_batch encoder when overriding its queued targets.
BATCH_TARGET_PRIORITY = 1


def _check_positions(names, positions):
    """Reject a malformed joint vector before constructing any native SDK object."""
    if not names or len(positions) != len(names) or not all(map(math.isfinite, positions)):
        raise ValueError("关节轨迹的关节数或位置无效")


def _sample_commands(sdk, start, goal, index):
    """Evaluate the quintic profile along the checked line, with zero endpoint velocities."""
    unit = index / (POINT_COUNT - 1)
    progress = unit**3 * (10.0 + unit * (-15.0 + 6.0 * unit))
    rate = 30.0 * unit**2 * (1.0 - unit)**2 / ((POINT_COUNT - 1) * POINT_SPACING_S)
    commands = []
    for origin, target in zip(start, goal):
        joint = sdk.JointCommand()
        joint.position = float(target if index == POINT_COUNT - 1 else
                               origin + (target - origin) * progress)
        joint.velocity = float((target - origin) * rate)
        commands.append(joint)
    return commands


def joint_trajectory(sdk, names, start, goal):
    """Build 25 native 8 ms points for explicit joints, with no SDK group expansion."""
    _check_positions(names, start)
    _check_positions(names, goal)
    trajectory = sdk.Trajectory()
    trajectory.joint_names = list(names)
    points = []
    for index in range(POINT_COUNT):
        point = sdk.TrajectoryPoint()
        point.time_from_start_second = (index + 1) * POINT_SPACING_S
        point.joint_command_vec = _sample_commands(sdk, start, goal, index)
        points.append(point)
    trajectory.points = points
    return trajectory


def _group_target(sdk, group, trajectory):
    """Wrap one native target descriptor without including any other group or task."""
    target = sdk.SingoriXTarget()
    target.target_group_trajectory_map = {group: trajectory}
    return target


def pvt_hold_target(sdk, group, names, positions):
    """Encode one immediate, zero-velocity override at the group's measured positions."""
    _check_positions(names, positions)
    config = sdk.TargetConfig()
    config.target_type = sdk.TARGET_TYPE_PROVERRIDE
    config.target_priority = BATCH_TARGET_PRIORITY
    config.target_data = sdk.TARGET_DATA_JOINT_POSITION
    config.target_sampling = sdk.TargetSampling.TARGET_SAMPLING_DIRECT_PASS
    command = sdk.GroupCommand()
    command.time_from_start_s = 0.0
    joints = []
    for position in positions:
        joint = sdk.JointCommand()
        joint.position = float(position)
        joint.velocity = 0.0
        joints.append(joint)
    command.joint_commands = joints
    trajectory = sdk.TargetGroupTrajectory()
    trajectory.target_config = config
    trajectory.joint_names = list(names)
    trajectory.group_commands = [command]
    return _group_target(sdk, group, trajectory)


def pvt_clear_target(sdk, group):
    """Clear only the failed PVT group's queued goals."""
    config = sdk.TargetConfig()
    config.target_type = sdk.TARGET_TYPE_CLEAR
    config.target_priority = BATCH_TARGET_PRIORITY
    trajectory = sdk.TargetGroupTrajectory()
    trajectory.target_config = config
    return _group_target(sdk, group, trajectory)


class ScopedJointTrajectory:
    """Submit one segment at a time and retain scoped cleanup after partial native failures."""

    def __init__(self, robot, sdk, clock, group, controller, names):
        """Bind a fixed scope and monotonic clock without contacting a controller."""
        self._robot = robot
        self._sdk = sdk
        self._clock = clock
        self._group = group
        self._controller = controller
        self._names = names
        self.owned = False
        self._held = False
        self._submitted_ns = None
        self._hold_failure = None
        self._pending_cleanup = set()

    def _check(self, status, operation):
        """Raise a scoped error unless the SDK accepts the requested write."""
        if status != self._sdk.ControlStatus.SUCCESS:
            raise RuntimeError(f"{self._group} {operation}失败 {status!r}")

    def acquire(self, verify_current):
        """Claim stop responsibility after a successful switch or reuse our last hold."""
        verify_current()
        if not self._held:
            self._check(self._robot.switch_controller(self._controller), "控制器切换")
        self.owned = True
        self._held = False

    def ready(self, verify_current):
        """Poll only this group's executor after the segment horizon without blocking."""
        if self._pending_cleanup:
            raise RuntimeError(f"{self._group} 轨迹故障清理未完成")
        if self._submitted_ns is None:
            return True
        end_ns = self._submitted_ns + TRAJECTORY_NS
        if self._clock() < end_ns:
            return False
        verify_current()
        statuses = self._robot.check_trajectory_execution_status([self._group])
        verify_current()
        native = self._sdk.TrajectoryControlStatus
        if isinstance(statuses, (list, tuple)) and len(statuses) == 1:
            if statuses[0] == native.COMPLETED:
                self._submitted_ns = None
                return True
            if statuses[0] == native.RUNNING:
                if self._clock() < end_ns + STATUS_GRACE_NS:
                    return False
                raise RuntimeError(f"{self._group} 关节轨迹执行超时")
        raise RuntimeError(f"{self._group} 关节轨迹执行状态异常 {statuses!r}")

    def send(self, start, goal, verify_current):
        """Submit a nonblocking segment with authorization checked on both SDK boundaries."""
        if not self.owned or self._submitted_ns is not None or self._pending_cleanup:
            raise RuntimeError(f"{self._group} 关节轨迹未取得新的执行许可")
        trajectory = joint_trajectory(self._sdk, self._names, start, goal)
        verify_current()
        # The SDK uses the same timed trajectory encoder as execute_joint_trajectory,
        # but publishes the batch without the latter's synchronous target RPC.
        status = self._robot.set_joint_commands_batch(trajectory)
        self._submitted_ns = self._clock()
        try:
            verify_current()
        except Exception:
            self._check(status, "关节轨迹发送")
            raise
        self._check(status, "关节轨迹发送")

    def _retry_cleanup(self):
        """Try any unresolved group stop and CLEAR independently, retaining the hold error."""
        operations = (
            ("stop", "控制器停止", lambda: self._robot.stop_controller(self._group)),
            ("clear", "关节组目标清除", lambda: self._robot.publish_target(
                pvt_clear_target(self._sdk, self._group))),
        )
        errors = []
        for key, description, operation in operations:
            if key in self._pending_cleanup:
                try:
                    self._check(operation(), description)
                    self._pending_cleanup.remove(key)
                except Exception as error:
                    errors.append(str(error))
        if errors:
            raise RuntimeError("。 ".join([self._hold_failure, *errors]))
        self._hold_failure = None
        self.owned = False

    def hold(self, feedback):
        """Override the owned group at fresh measured angles, or finish its scoped fallback."""
        if not self.owned:
            return
        self._submitted_ns = None
        if self._pending_cleanup:
            self._retry_cleanup()
            return
        try:
            target = pvt_hold_target(self._sdk, self._group, self._names, feedback())
            self._check(self._robot.publish_target(target), "实测关节保持发送")
        except Exception as error:
            self._hold_failure = str(error)
            self._pending_cleanup.update(("stop", "clear"))
            self._retry_cleanup()
            raise
        self.owned = False
        self._held = True
