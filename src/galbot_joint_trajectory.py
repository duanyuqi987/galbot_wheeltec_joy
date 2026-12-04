"""Sample one validated joint segment and manage only its native SDK group."""

import math
from typing import NamedTuple, Optional


POINT_SPACING_NS = 8_000_000
POINT_SPACING_S = 0.008
POINT_COUNT = 13
MAX_POINT_COUNT = 25
MAX_FIXED_POINT_COUNT = 100
POINT_END_TOLERANCE_RAD = 0.00025
TRAJECTORY_NS = POINT_COUNT * POINT_SPACING_NS
# A 50 ms input period leaves about 34–43 ms after measured native planning latency.
REFRESH_NS = 32_000_000
REFRESH_CUTOFF_NS = 88_000_000
STATUS_GRACE_NS = 150_000_000
PROGRESS_DEADLINE_NS = 300_000_000
MAX_SPLICE_LEAD_RAD = 0.003
MIN_PROGRESS_RAD = 0.00002
MIN_ARM_TAIL_POINTS = 8
RAMP_FRACTION = 0.25
# At zero entry velocity the two ramps jointly remove one quarter of the travel time.
TRAVEL_SECONDS = (POINT_COUNT - 1) * POINT_SPACING_S * (1.0 - RAMP_FRACTION)
# Match the native set_joint_commands_batch encoder when overriding its queued targets.
BATCH_TARGET_PRIORITY = 1


def _check_positions(names, positions):
    """Reject a malformed joint vector before constructing any native SDK object."""
    if not names or len(positions) != len(names) or not all(map(math.isfinite, positions)):
        raise ValueError("关节轨迹的关节数或位置无效")


def _ramp_area(unit):
    """Integrate cubic smoothstep speed between normalized ramp times zero and one."""
    return unit**3 * (1.0 - 0.5 * unit)


def _progress(elapsed_ns, entry, point_count):
    """Evaluate a normalized speed ramp, cruise, and finite terminal deceleration."""
    if entry is None:
        elapsed_ns -= POINT_SPACING_NS
        duration = (point_count - 1) * POINT_SPACING_NS
        entry = 0.0
    else:
        duration = point_count * POINT_SPACING_NS
    unit = max(0.0, min(1.0, elapsed_ns / duration))
    ramp = RAMP_FRACTION
    distance = 1.0 - ramp + entry * ramp * 0.5
    if unit < ramp:
        return (entry * unit + (1.0 - entry) * ramp * _ramp_area(unit / ramp)) / distance
    if unit <= 1.0 - ramp:
        return (unit - ramp * (1.0 - entry) * 0.5) / distance
    return 1.0 - ramp * _ramp_area((1.0 - unit) / ramp) / distance


def _positions_at(start, goal, elapsed_ns, offset, entry, point_count=POINT_COUNT):
    """Evaluate only points on the validated line, optionally skipping a safe prefix."""
    progress = offset + (1.0 - offset) * _progress(elapsed_ns, entry, point_count)
    if progress >= 1.0:
        return goal
    return tuple(origin + (target - origin) * progress for origin, target in zip(start, goal))


def _sample_commands(sdk, positions):
    """Encode the sampled position; the native standard-joint path consumes positions."""
    commands = []
    for position in positions:
        joint = sdk.JointCommand()
        joint.position = float(position)
        joint.velocity = 0.0
        commands.append(joint)
    return commands


def joint_positions(start, goal, *, offset=0.0, entry=None, point_count=POINT_COUNT):
    """Return the exact position samples at 8 ms boundaries before native encoding."""
    return tuple(_positions_at(start, goal, index * POINT_SPACING_NS, offset, entry, point_count)
                 for index in range(1, point_count + 1))


def _encode_path(sdk, names, positions):
    """Encode already scheduled points, leaving unrelated SDK groups empty."""
    trajectory = sdk.Trajectory()
    trajectory.joint_names = list(names)
    points = []
    for index, position in enumerate(positions, start=1):
        point = sdk.TrajectoryPoint()
        point.time_from_start_second = index * POINT_SPACING_S
        point.joint_command_vec = _sample_commands(sdk, position)
        points.append(point)
    trajectory.points = points
    return trajectory


def joint_trajectory(sdk, names, start, goal):
    """Build a short finite line sampled every 8 ms for only the explicit joints."""
    _check_positions(names, start)
    _check_positions(names, goal)
    return _encode_path(sdk, names, joint_positions(start, goal))


class CheckedPath(NamedTuple):
    """Positions and their forward-kinematic TCP poses on the same 8 ms grid."""

    positions: tuple
    poses: tuple


class FixedPointExecutionError(RuntimeError):
    """A finite point path failed within its own native controller group."""


class _Segment(NamedTuple):
    """Remember the submitted line and measured splice origin on the monotonic clock."""

    sent_ns: int
    start: tuple
    goal: tuple
    measured: tuple
    positions: tuple
    poses: Optional[tuple]

    @property
    def duration_ns(self):
        """Report when the final scheduled position of this segment is due."""
        return len(self.positions) * POINT_SPACING_NS


def _difference(end, start):
    """Return a joint-space displacement between two matching vectors."""
    return tuple(target - origin for target, origin in zip(end, start))


def _dot(first, second):
    """Project one joint-space vector onto the other without normalization."""
    return sum(value * step for value, step in zip(first, second))


def _forward_progress(segment, baseline, measured):
    """Detect advance along the previous checked path beyond a small noise allowance."""
    direction = _difference(segment.goal, segment.start)
    length = math.hypot(*direction)
    forward = _dot(direction, _difference(measured, baseline))
    return length > 0.0 and forward >= length * min(MIN_PROGRESS_RAD, length * 0.02)


def _sample_interval(segment, elapsed_ns):
    """Locate the two sent points that bound the elapsed reference time."""
    slot = max(0.0, min(len(segment.positions) - 1, elapsed_ns / POINT_SPACING_NS - 1.0))
    lower = min(int(slot), len(segment.positions) - 2)
    return lower, slot - lower


def _reference(segment, elapsed_ns):
    """Interpolate the command reference from the positions actually sent to the SDK."""
    lower, fraction = _sample_interval(segment, elapsed_ns)
    return tuple(origin + (goal - origin) * fraction
                 for origin, goal in zip(segment.positions[lower], segment.positions[lower + 1]))


def _continuation(segment, start, goal, measured, elapsed_ns):
    """Splice from forward recent feedback and the old reference within a bounded lead."""
    direction = _difference(goal, start)
    length_sq = _dot(direction, direction)
    old_direction = _difference(segment.goal, segment.start)
    alignment = _dot(direction, old_direction)
    if length_sq == 0.0 or alignment <= 0.0:
        return None
    displacement = _difference(measured, segment.measured)
    reference = _reference(segment, elapsed_ns)
    current = _dot(direction, _difference(measured, start))
    previous = _dot(direction, _difference(reference, start))
    offset = max(0.0, current / length_sq, previous / length_sq)
    if offset >= 1.0:
        return None
    splice = _positions_at(start, goal, 0, offset, 0.0)
    if any(abs(next_angle - actual) > MAX_SPLICE_LEAD_RAD
           for next_angle, actual in zip(splice, measured)):
        return None
    projected = _dot(direction, displacement)
    slope = projected * TRAJECTORY_NS / (length_sq * (1.0 - offset) * elapsed_ns)
    return offset, max(0.0, min(1.0, slope * (1.0 - RAMP_FRACTION)))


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
    """Replace one finite live segment in its own controller and retain scoped cleanup."""

    def __init__(self, robot, sdk, clock, group, controller, names, *, rate_limits=None,
                 plan_ahead=False):
        """Bind one scope and any physical axis rate limits without contacting a controller."""
        self._robot = robot
        self._sdk = sdk
        self._clock = clock
        self._group = group
        self._controller = controller
        self._names = names
        self._rate_limits = rate_limits
        self._plan_ahead = plan_ahead
        self.owned = False
        self._held = False
        self._segment = None
        self._permission = None
        self._progress_anchor = None
        self._deferred_start_ns = None
        self._hold_failure = None
        self._pending_cleanup = set()

    def _check(self, status, operation, error_type=RuntimeError):
        """Raise a scoped error unless the SDK accepts the requested write."""
        if status != self._sdk.ControlStatus.SUCCESS:
            raise error_type(f"{self._group} {operation}失败 {status!r}")

    def acquire(self, verify_current, *, error_type=RuntimeError):
        """Claim stop responsibility after a successful switch or reuse our last hold."""
        verify_current()
        if not self._held:
            self._check(self._robot.switch_controller(self._controller), "控制器切换", error_type)
        self.owned = True
        self._held = False

    def ready(self, verify_current):
        """Permit planning inside the replacement window or after scoped completion."""
        self._permission = None
        if self._pending_cleanup:
            raise RuntimeError(f"{self._group} 轨迹故障清理未完成")
        if self._segment is None:
            self._permission = "start"
            return True
        sent_ns = self._segment.sent_ns
        age_ns = self._clock() - sent_ns
        if self._plan_ahead and POINT_SPACING_NS <= age_ns < REFRESH_NS:
            self._permission = "replace"
            return True
        if age_ns < REFRESH_NS:
            return False
        running = self._running(verify_current)
        age_ns = self._clock() - sent_ns
        duration = self._segment.duration_ns
        if running and age_ns >= duration + STATUS_GRACE_NS:
            raise RuntimeError(f"{self._group} 关节轨迹执行超时")
        if running and age_ns < REFRESH_CUTOFF_NS:
            self._permission = "replace"
        elif not running and age_ns >= duration:
            self._permission = "start"
        return self._permission is not None

    @property
    def replacing(self):
        """Expose whether this command may prepare a moving entry rather than a start ramp."""
        return self._permission == "replace"

    def defer(self, measured, verify_current, *, start_failure=True):
        """Discard this frame; count bad starts, but not native no-ops below resolution."""
        replacing = self.replacing
        self._permission = None
        verify_current()
        now_ns = self._clock()
        if replacing and self._segment is not None:
            self._track_progress(measured, now_ns)
        elif not start_failure:
            return True
        elif self._deferred_start_ns is None:
            self._deferred_start_ns = now_ns
        elif now_ns - self._deferred_start_ns >= PROGRESS_DEADLINE_NS:
            return False
        return True

    def _running(self, verify_current, error_type=RuntimeError):
        """Verify the current source around an exact-group native status read."""
        verify_current()
        statuses = self._robot.check_trajectory_execution_status([self._group])
        verify_current()
        native = self._sdk.TrajectoryControlStatus
        if isinstance(statuses, (list, tuple)) and len(statuses) == 1:
            if statuses[0] == native.COMPLETED:
                return False
            if statuses[0] == native.RUNNING:
                return True
        raise error_type(f"{self._group} 关节轨迹执行状态异常 {statuses!r}")

    def _track_progress(self, measured, now_ns, error_type=RuntimeError):
        """Retain the last actual forward advance and its deadline across replacements."""
        if self._progress_anchor is None:
            self._progress_anchor = (measured, now_ns)
            return
        anchor, anchor_ns = self._progress_anchor
        if _forward_progress(self._segment, anchor, measured):
            self._progress_anchor = (measured, now_ns)
        elif now_ns - anchor_ns >= PROGRESS_DEADLINE_NS:
            raise error_type(f"{self._group} 关节轨迹实测位置未推进")

    def fixed_point_ready(self, verify_current, read_positions):
        """Observe a finite path without replacements; clear it only at its measured goal."""
        if self._pending_cleanup:
            raise FixedPointExecutionError(f"{self._group} 轨迹故障清理未完成")
        segment = self._segment
        if segment is None:
            return True
        running = self._running(verify_current, FixedPointExecutionError)
        elapsed = self._clock() - segment.sent_ns
        if running and elapsed >= segment.duration_ns + STATUS_GRACE_NS:
            raise FixedPointExecutionError(f"{self._group} 单次关节轨迹执行超时")
        measured = read_positions()
        now_ns = self._clock()
        elapsed = now_ns - segment.sent_ns
        distance = max(map(abs, _difference(segment.goal, segment.start)))
        tolerance = min(POINT_END_TOLERANCE_RAD, distance * 0.1)
        at_goal = all(abs(goal - actual) <= tolerance for goal, actual in zip(segment.goal, measured))
        if not at_goal:
            self._track_progress(measured, now_ns, FixedPointExecutionError)
        if elapsed < segment.duration_ns or running:
            return False
        if not at_goal:
            if elapsed >= segment.duration_ns + STATUS_GRACE_NS:
                raise FixedPointExecutionError(f"{self._group} 单次轨迹结束但实测未到达目标")
            return False
        self._segment = None
        self._progress_anchor = None
        return True

    def send_fixed_point(self, path, measured, verify_current, verify_after):
        """Publish exactly one previously checked finite path with no running predecessor."""
        positions = path.positions
        if (not self.owned or self._segment is not None or self._pending_cleanup or
                not 2 <= len(positions) <= MAX_FIXED_POINT_COUNT or len(positions) != len(path.poses)):
            raise FixedPointExecutionError(f"{self._group} 单次关节轨迹未取得执行许可")
        _check_positions(self._names, measured)
        for point in positions:
            _check_positions(self._names, point)
        trajectory = _encode_path(self._sdk, self._names, positions)
        verify_current()
        self._publish(trajectory, positions[0], positions[-1], measured, positions, path.poses,
                      verify_after, error_type=FixedPointExecutionError)
        self._progress_anchor = (measured, self._segment.sent_ns)
        return self._segment.sent_ns + self._segment.duration_ns

    def _splice_still_valid(self, first, direction):
        """Recheck the live position seam and optional axis rates immediately before publishing."""
        segment = self._segment
        age_ns = self._clock() - segment.sent_ns
        if age_ns >= REFRESH_CUTOFF_NS:
            return False
        ref = _reference(segment, age_ns)
        change = _difference(first, ref)
        if _dot(change, _difference(segment.goal, segment.start)) < -1e-12:
            return False
        if self._rate_limits is not None:
            for delta, step, rate in zip(change, direction, self._rate_limits):
                if abs(delta) > rate * POINT_SPACING_S + 1e-12 or delta * step < -1e-12:
                    return False
        return True

    def send(self, start, goal, verify_current, *, measured=None, checked=None, seam_safe=None,
             suffix_safe=None):
        """Submit only a checked, live segment; a missed splice leaves the old finite tail."""
        if not self.owned or self._permission is None or self._pending_cleanup:
            raise RuntimeError(f"{self._group} 关节轨迹未取得新的执行许可")
        replacing = self._permission == "replace"
        self._permission = None
        if start == goal:
            return
        if measured is None:
            measured = start
        _check_positions(self._names, measured)
        verify_current()
        now_ns = self._clock()
        self._track_progress(measured, now_ns)
        if self._segment and not _forward_progress(self._segment, self._segment.measured, measured):
            return
        if checked is not None:
            if replacing and not self._running(verify_current):
                return
            self._send_checked(start, goal, measured, checked, replacing, seam_safe, suffix_safe,
                               verify_current)
            return
        offset, entry = 0.0, None
        if replacing:
            age_ns = now_ns - self._segment.sent_ns
            if age_ns >= REFRESH_CUTOFF_NS:
                return
            splice = _continuation(self._segment, start, goal, measured, age_ns)
            if splice is None:
                return
            offset, entry = splice
        _check_positions(self._names, start)
        _check_positions(self._names, goal)
        samples = joint_positions(start, goal, offset=offset, entry=entry)
        trajectory = _encode_path(self._sdk, self._names, samples)
        verify_current()
        if replacing:
            first = _positions_at(start, goal, POINT_SPACING_NS, offset, entry)
            if not self._splice_still_valid(first, _difference(goal, start)):
                return
        self._publish(trajectory, start, goal, measured, samples, None, verify_current)

    def _send_checked(self, start, goal, measured, path, replacing, seam_safe, suffix_safe,
                      verify_current):
        """Select only validated position points at publication, after expensive native FK reads."""
        verify_current()
        index = 0
        if replacing:
            index = self._checked_suffix(start, goal, measured, path, seam_safe, suffix_safe)
            if index is None:
                return
        samples, poses = path.positions[index:], path.poses[index:]
        # Prepare the native payload, then ensure its prevalidated first waypoint still fits
        # the live seam before publishing the exact same set of points.
        trajectory = _encode_path(self._sdk, self._names, samples)
        verify_current()
        if replacing and not self._arm_seam(path, index, measured, seam_safe):
            return
        self._publish(trajectory, start, goal, measured, samples, poses, verify_current)

    def _checked_suffix(self, start, goal, measured, path, seam_safe, suffix_safe):
        """Pick a safe live suffix and retain a finite brake tail."""
        segment = self._segment
        if _dot(_difference(goal, start), _difference(segment.goal, segment.start)) <= 0.0:
            return None
        for index in range(len(path.positions) - MIN_ARM_TAIL_POINTS + 1):
            if (self._arm_seam(path, index, measured, seam_safe) and
                    (suffix_safe is None or suffix_safe(path.poses[index:]))):
                return index
        return None

    def _arm_seam(self, path, index, measured, seam_safe):
        """Check every joint at the live seam, then apply the arm's Cartesian velocity check."""
        segment = self._segment
        age_ns = self._clock() - segment.sent_ns
        if age_ns < REFRESH_NS or age_ns >= min(REFRESH_CUTOFF_NS,
                                               segment.duration_ns - POINT_SPACING_NS):
            return False
        ref = _reference(segment, age_ns)
        change = _difference(path.positions[index], ref)
        old_step = _difference(_reference(segment, age_ns + POINT_SPACING_NS), ref)
        new_step = _difference(path.positions[index + 1], path.positions[index])
        for angle, actual, delta, previous, following in zip(path.positions[index], measured,
                                                              change, old_step, new_step):
            if (abs(angle - actual) > MAX_SPLICE_LEAD_RAD or
                    abs(delta) > max(abs(previous), abs(following)) + MIN_PROGRESS_RAD or
                    delta * previous < -1e-9 or delta * following < -1e-9 or
                    (abs(previous) >= MIN_PROGRESS_RAD and abs(following) >= MIN_PROGRESS_RAD and
                     previous * following < 0.0)):
                return False
        lower, fraction = _sample_interval(segment, age_ns)
        return seam_safe(segment.poses[lower:lower + 2], fraction, path.poses[index])

    def _publish(self, trajectory, start, goal, measured, samples, poses, verify_current, *,
                 error_type=RuntimeError):
        """Publish one batch without the manufacturer's synchronous trajectory target RPC."""
        status = self._robot.set_joint_commands_batch(trajectory)
        self._deferred_start_ns = None
        self._segment = _Segment(self._clock(), start, goal, measured, samples, poses)
        try:
            verify_current()
        except Exception:
            self._check(status, "关节轨迹发送", error_type)
            raise
        self._check(status, "关节轨迹发送", error_type)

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
        self._segment = None
        self._permission = None
        self._progress_anchor = None
        self._deferred_start_ns = None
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
