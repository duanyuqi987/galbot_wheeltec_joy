"""Check scoped native head control and the shared worker without physical actuators."""

from collections import deque
from dataclasses import replace
import socket
import sys
from types import SimpleNamespace
import unittest

from test_galbot_base_bridge import FakeConnection, FakeRobot
import galbot_base_bridge as bridge
import galbot_head_control as head
import galbot_joint_trajectory as motion
import galbot_teleop_protocol as protocol


BASE_STAMP = 1_000_000_000
HEAD_MOVE = protocol.Command(1, protocol.MODE_HEAD, enabled=True, head=protocol.HEAD_LIMITS)
HEAD_GOAL = (0.25 + 0.00864, 0.19 - 0.00576)


class HeadRobot(FakeRobot):
    """Provide head feedback and record exactly which controller and target scopes are written."""

    def __init__(self):
        """Start with a nonzero physical pose so a mistaken reference hold is observable."""
        super().__init__()
        self.joints.update(zip(head.HEAD_JOINTS, (0.25, 0.19)))
        self.on_switch = lambda: None
        self.on_feedback = lambda: None
        self.head_hold_status = 0
        self.execution_status = ["completed"]

    def get_active_controller(self, group):
        """Return the SDK's cached controller name for the exact head scope."""
        self.calls.append(("status", group))
        return head.HEAD_CONTROLLER

    def switch_controller(self, name):
        """Allow the tests to queue input during SDK controller management."""
        status = super().switch_controller(name)
        if name == head.HEAD_CONTROLLER:
            self.on_switch()
        return status

    def get_joint_states(self, joint_names):
        """Allow the tests to queue input while the head feedback read is in flight."""
        if tuple(joint_names) == head.HEAD_JOINTS:
            self.on_feedback()
        return super().get_joint_states(joint_names)

    def start_controller(self, group):
        """Expose the OEM fault that originally interrupted normal scoped hold."""
        self.calls.append(("start", group))
        return 7

    def set_joint_commands_batch(self, trajectory):
        """Capture a native timed segment with its joint names and point vectors."""
        self.calls.append(("head_trajectory", trajectory))
        return 0

    def check_trajectory_execution_status(self, groups):
        """Record each status request with its exact scope."""
        self.calls.append(("trajectory_status", groups))
        return self.execution_status

    def publish_target(self, target):
        """Record head-only PROVERRIDE with shape intact, and route CLEAR to the shared fake."""
        group = target.target_group_trajectory_map.get(head.HEAD_GROUP)
        if group is not None and group.target_config.target_type != self.sdk().TARGET_TYPE_CLEAR:
            self.calls.append(("head", target))
            return self.head_hold_status
        return super().publish_target(target)


def positions_from(target):
    """Extract the single expected head position command from a captured target."""
    return tuple(joint.position for joint in
                 target.target_group_trajectory_map["head"].group_commands[0].joint_commands)


def trajectory_positions(trajectory, index=-1):
    """Extract the ordered head joint angles at one sampled point."""
    return tuple(joint.position for joint in trajectory.points[index].joint_command_vec)


def wire(command, stamp=BASE_STAMP, live=True):
    """Pack a live sample or cancel-only frame with the correct absent source timestamp."""
    return protocol.pack(stamp if live else 0, command, live)


class QueuedConnection(FakeConnection):
    """Script per-read batches and optionally use a real Linux packet socket for pending reads."""

    def __init__(self, packets, pending_socket=None):
        """Share one deterministic scenario between portable and native socket tests."""
        super().__init__(packets)
        self.pending = deque()
        self.pending_socket = pending_socket

    def enqueue(self, packets):
        """Make packets available to the next nonblocking drain."""
        if self.pending_socket is None:
            self.pending.extend(packets)
            return
        sender, _ = self.pending_socket
        for packet in packets:
            sender.send(packet)

    def recv(self, maximum):
        """Read pending packets first, then the next scripted frame or batch during idle waits."""
        if self.pending_socket is None:
            if self.pending:
                return self.pending.popleft()
        else:
            _, receiver = self.pending_socket
            try:
                return receiver.recv(maximum)
            except BlockingIOError:
                pass
        packet = super().recv(maximum)
        if isinstance(packet, tuple):
            first, *rest = packet
            self.enqueue(rest)
            return first
        return packet


class NativeHeadTest(unittest.TestCase):
    """Exercise native shape, discipline of motion authority, and scoped cleanup."""

    def setUp(self):
        """Use predictable clocks and a fake SDK sharing the program's production API shape."""
        self.robot = HeadRobot()
        self.sdk = self.robot.sdk()
        self.now = BASE_STAMP
        self.controller = head.HeadController(self.robot, self.sdk, lambda: self.now)

    def session(self, arm_factory=bridge.ArmController, *, head_enabled=True):
        """Create either an opt-in SDK session or its default-disabled counterpart."""
        return bridge.SdkSession(lambda: self.sdk, lambda: self.now, log=lambda _: None,
                                 arm_factory=arm_factory, head_enabled=head_enabled)

    def targets(self):
        """Return measured head hold targets without movement batches or CLEAR frames."""
        return [target for op, *args in self.robot.calls if op == "head" for target in args]

    def trajectories(self):
        """Return only the head's native motion batches."""
        return [target for op, *args in self.robot.calls if op == "head_trajectory" for target in args]

    def commanded_positions(self):
        """Record chronological segment endpoints and measured holds."""
        readers = {"head": positions_from, "head_trajectory": trajectory_positions}
        return [readers[op](args[0]) for op, *args in self.robot.calls if op in readers]

    def test_read_only_prepare_and_head_position_target_shape(self):
        """READY is read-only and the first live step rebases after the explicit group switch."""
        self.controller.prepare()
        self.assertEqual(self.robot.calls, [("status", "head"), ("joints", head.HEAD_JOINTS)])
        self.robot.on_switch = lambda: self.robot.joints.update(zip(head.HEAD_JOINTS, (0.3, 0.2)))
        self.controller.drive(HEAD_MOVE, lambda: None)
        self.controller.drive(HEAD_MOVE, lambda: None)
        trajectory, = self.trajectories()
        self.assertEqual(trajectory.joint_names, list(head.HEAD_JOINTS))
        self.assertEqual(trajectory.joint_groups, [])
        self.assertEqual(len(trajectory.points), 13)
        self.assertEqual(trajectory_positions(trajectory, 0), (0.3, 0.2))
        self.assertEqual(trajectory_positions(trajectory), (0.3 + 0.00864, 0.2 - 0.00576))
        self.robot.joints.update(zip(head.HEAD_JOINTS, (0.301, 0.197)))
        self.controller.stop()
        self.controller.stop()
        target, = self.targets()
        self.assertEqual(list(target.target_group_trajectory_map), ["head"])
        self.assertEqual(target.target_task_trajectory_map, {})
        group = target.target_group_trajectory_map["head"]
        self.assertEqual(group.joint_names, list(head.HEAD_JOINTS))
        self.assertEqual(group.target_config.target_type, self.sdk.TARGET_TYPE_PROVERRIDE)
        self.assertEqual(group.target_config.target_data, self.sdk.TARGET_DATA_JOINT_POSITION)
        self.assertEqual(group.target_config.target_sampling, "direct")
        command, = group.group_commands
        self.assertEqual(command.time_from_start_s, 0.0)
        self.assertEqual([joint.velocity for joint in command.joint_commands], [0.0, 0.0])
        self.assertEqual(positions_from(target), (0.301, 0.197))
        self.assertEqual([item for item in self.robot.calls if item[0] in
                          ("switch", "fallback", "start", "clear")],
                         [("switch", "head_pvt_ctrl")])

    def test_soft_limit_step_is_clamped_and_hard_limit_violation_prevents_activation(self):
        """A target cannot cross soft limits, and impossible feedback cannot obtain ownership."""
        self.robot.joints.update(zip(head.HEAD_JOINTS, (1.398, -0.178)))
        self.controller.drive(HEAD_MOVE, lambda: None)
        self.assertEqual(trajectory_positions(self.trajectories()[0]), (1.40, -0.18))
        self.controller.stop()
        self.robot.calls.clear()
        self.robot.joints[head.HEAD_JOINTS[0]] = 1.5209
        with self.assertRaisesRegex(RuntimeError, "硬限"):
            self.controller.drive(HEAD_MOVE, lambda: None)
        self.assertTrue(all(op == "joints" for op, *_ in self.robot.calls))

    def test_soft_limit_recovery_is_inward_only_and_other_axis_remains_independent(self):
        """Outside a soft limit, never snap to it or force the other axis to remain still."""
        self.robot.joints.update(zip(head.HEAD_JOINTS, (1.45, 0.19)))
        self.controller.drive(HEAD_MOVE, lambda: None)
        self.assertEqual(trajectory_positions(self.trajectories()[0]), (1.45, HEAD_GOAL[1]))
        self.controller.stop()
        self.now += motion.TRAJECTORY_NS
        self.controller.drive(replace(HEAD_MOVE, head=(-0.12, 0.0)), lambda: None)
        self.assertEqual(trajectory_positions(self.trajectories()[1]), (1.45 - 0.00864, 0.19))

    def test_invalid_feedback_or_cross_scope_command_is_rejected(self):
        """Head input and feedback must contain only the configured axes and fresh finite positions."""
        good = [SimpleNamespace(joint_name=name, position=0.0, timestamp_ns=self.now)
                for name in head.HEAD_JOINTS]
        invalid = (
            [good[0], good[0]], [good[0]],
            [good[0], SimpleNamespace(joint_name="leg_joint1", position=0.0, timestamp_ns=self.now)],
            [good[0], SimpleNamespace(joint_name=head.HEAD_JOINTS[1], position=float("nan"),
                                     timestamp_ns=self.now)],
            [good[0], SimpleNamespace(joint_name=head.HEAD_JOINTS[1], position=0.0,
                                     timestamp_ns=self.now - 300_000_000)],
        )
        for states in invalid:
            with self.subTest(states=states), self.assertRaises(RuntimeError):
                head.head_position(states, self.now)
        for command in (protocol.Command(), replace(HEAD_MOVE, gripper=0.005),
                        replace(HEAD_MOVE, head=(0.0, float("inf")))):
            with self.subTest(command=command), self.assertRaises(ValueError):
                self.controller.drive(command, lambda: None)
        self.assertEqual(self.robot.calls, [])

    def test_failed_hold_falls_back_and_only_retries_unfinished_head_clear(self):
        """A failed native hold tries scoped stop and CLEAR without starting any controller."""
        self.controller.drive(HEAD_MOVE, lambda: None)
        self.robot.head_hold_status = 7
        self.robot.clear_status = 8
        with self.assertRaisesRegex(RuntimeError, "实测关节保持发送失败.*关节组目标清除失败"):
            self.controller.stop()
        self.robot.clear_status = 0
        self.controller.stop()
        self.controller.stop()
        self.assertEqual([item for item in self.robot.calls if item[0] in
                          ("fallback", "start", "clear")],
                         [("fallback", "head"), ("clear", {}, {"head": 2}),
                          ("clear", {}, {"head": 2})])
        self.assertEqual(len(self.targets()), 1)

    def test_running_head_segment_does_not_resend_and_release_holds_immediately(self):
        """A zero frame while RUNNING cancels to measured angles and permits later reuse."""
        self.controller.drive(HEAD_MOVE, lambda: None)
        self.now += motion.TRAJECTORY_NS
        self.robot.execution_status = ["running"]
        self.controller.drive(HEAD_MOVE, lambda: None)
        self.assertEqual(len(self.trajectories()), 1)
        self.assertIn(("trajectory_status", ["head"]), self.robot.calls)
        self.controller.drive(HEAD_MOVE.stopped(), lambda: None)
        self.assertEqual(self.commanded_positions(), [HEAD_GOAL, (0.25, 0.19)])
        self.controller.drive(HEAD_MOVE, lambda: None)
        self.assertEqual(len(self.trajectories()), 2)
        self.assertEqual(self.robot.calls.count(("switch", head.HEAD_CONTROLLER)), 1)

    def test_head_continuation_position_points_obey_both_axis_speed_limits(self):
        """Real 8 ms positions respect the two angle rates during initial and ongoing movement."""
        self.controller.drive(HEAD_MOVE, lambda: None)
        first, = self.trajectories()
        self.robot.execution_status = ["running"]
        measured = trajectory_positions(first, 4)
        self.robot.joints.update(zip(head.HEAD_JOINTS, measured))
        self.now += 50_000_000
        self.controller.drive(HEAD_MOVE, lambda: None)
        first, second = self.trajectories()
        self.assertGreater(trajectory_positions(second, 0)[0], measured[0])
        self.assertLess(trajectory_positions(second, 0)[1], measured[1])
        before = trajectory_positions(first, 5)
        after = trajectory_positions(first, 6)
        seam = tuple(start + 0.25 * (end - start) for start, end in zip(before, after))
        for speed, left, right in zip(protocol.HEAD_LIMITS, seam, trajectory_positions(second, 0)):
            self.assertLessEqual(abs(right - left), speed * 0.008 + 1e-12)
        for trajectory in (first, second):
            samples = [tuple(joint.position for joint in point.joint_command_vec)
                       for point in trajectory.points]
            for before, after in zip(samples, samples[1:]):
                for speed, left, right in zip(protocol.HEAD_LIMITS, before, after):
                    self.assertLessEqual(abs(right - left), speed * 0.008 + 1e-12)
        self.controller.drive(HEAD_MOVE.stopped(), lambda: None)
        self.assertEqual(positions_from(self.targets()[-1]), measured)

    def test_disabled_head_rejects_even_an_idle_head_packet(self):
        """The default worker neither prepares HEAD nor allows a forged HEAD packet."""
        connection = FakeConnection([wire(HEAD_MOVE.stopped()), b""])
        with self.assertRaisesRegex(ValueError, "未启用头部"):
            bridge.serve_sdk(connection, self.session(head_enabled=False), lambda: self.now)
        self.assertEqual(connection.sent, [bridge.SDK_READY])
        self.assertEqual(self.robot.calls,
                         [("instance", "G1"), ("init", set()), ("shutdown",), ("wait",), ("destroy",)])

    def test_modes_stop_owned_groups_before_routing_and_require_new_live_zero(self):
        """BASE uses only its callback and HEAD/ARM wait for each epoch's real neutral packet."""
        robot = self.robot

        class Arms:
            """Record only motion and real cleanup of a simulated acquired arm."""

            def __init__(self, *_):
                self.active = False

            def prepare(self):
                pass

            def drive(self, command, verify_current):
                verify_current()
                self.active = True
                robot.calls.append(("arm", command.arm))

            def stop(self):
                if self.active:
                    robot.calls.append(("arm_hold",))
                self.active = False

        session = self.session(Arms)

        def apply_body(_connection, command, stamp, _ready, _buffered):
            self.assertEqual(command.mode, protocol.MODE_BASE)
            self.assertTrue(session.apply(command, stamp))
            return ()

        base = protocol.Command(enabled=True, body=(0.05, 0.0, 0.0, 0.0))
        arm = protocol.Command(2, protocol.MODE_ARM, protocol.ARM_LEFT, True, linear=(0.005, 0, 0))
        final_base = replace(base, epoch=3)
        commands = (base.stopped(), base, HEAD_MOVE, HEAD_MOVE, HEAD_MOVE.stopped(), HEAD_MOVE,
                    arm, arm, arm.stopped(), arm, final_base.stopped(), final_base)
        def frames():
            """Assign different source stamps to successive real samples."""
            for offset, command in enumerate(commands):
                self.now = BASE_STAMP + offset
                yield wire(command, self.now)
            yield b""

        connection = FakeConnection(frames())
        bridge.serve_sdk(connection, session, lambda: self.now, apply_body=apply_body)
        names = [call[0] for call in self.robot.calls]
        self.assertEqual([name for name in names if name in ("velocity", "stop", "switch", "head",
                                                            "head_trajectory", "arm", "arm_hold")],
                         ["velocity", "stop", "switch", "head_trajectory", "head", "arm",
                          "arm_hold", "velocity", "stop"])

    def _check_pending_reversal(self, pending_socket=None):
        """Inject a short reversal during feedback after switch and inspect the real hold shape."""
        reversed_axis = replace(HEAD_MOVE, head=(-HEAD_MOVE.head[0], HEAD_MOVE.head[1]))
        connection = QueuedConnection([wire(HEAD_MOVE.stopped()), wire(HEAD_MOVE), b""],
                                      pending_socket)

        def inject():
            self.robot.on_feedback = lambda: None
            connection.enqueue([wire(reversed_axis), wire(HEAD_MOVE)])

        self.robot.on_switch = lambda: setattr(self.robot, "on_feedback", inject)
        bridge.serve_sdk(connection, self.session(), lambda: self.now)
        self.assertEqual([positions_from(target) for target in self.targets()], [(0.25, 0.19)])
        self.assertEqual(self.trajectories(), [])
        self.assertNotIn(("clear", {}, {"head": 2}), self.robot.calls)

    def test_release_during_running_segment_refresh_preempts_next_head_batch(self):
        """RB release queued during the continuation feedback read produces only a measured hold."""
        def frames():
            """Start one batch, then simulate lagged feedback and live input 50 ms later."""
            yield wire(HEAD_MOVE.stopped())
            yield wire(HEAD_MOVE)
            self.now += 50_000_000
            self.robot.execution_status = ["running"]
            measured = trajectory_positions(self.trajectories()[0], 4)
            self.robot.joints.update(zip(head.HEAD_JOINTS, measured))
            self.robot.on_feedback = inject
            yield wire(HEAD_MOVE, self.now)
            yield b""

        def inject():
            """Queue an authentic release while native feedback is in progress."""
            self.robot.on_feedback = lambda: None
            connection.enqueue([wire(HEAD_MOVE.stopped(), self.now)])

        connection = QueuedConnection(frames())
        bridge.serve_sdk(connection, self.session(), lambda: self.now)
        first, = self.trajectories()
        hold, = self.targets()
        self.assertEqual(positions_from(hold), trajectory_positions(first, 4))

    def test_feedback_pending_partial_reversal_has_priority(self):
        """An opposite yaw packet followed by the old command cannot send an old movement."""
        self._check_pending_reversal()

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_feedback_pending_partial_reversal_over_native_seqpacket(self):
        """Exercise the same revocation using real Linux atomic packet reads."""
        sender, receiver = socket.socketpair(type=socket.SOCK_SEQPACKET)
        with sender, receiver:
            receiver.setblocking(False)
            self._check_pending_reversal((sender, receiver))

    def test_accepted_vector_reversal_in_first_drain_latches_stop(self):
        """A transient partial release or reversal stops any previous movement before this batch."""
        for new_yaw in (0.0, -0.12):
            with self.subTest(new_yaw=new_yaw):
                self.robot.calls.clear()
                changed = replace(HEAD_MOVE, head=(new_yaw, HEAD_MOVE.head[1]))
                frames = [wire(HEAD_MOVE.stopped()), wire(HEAD_MOVE),
                          (wire(HEAD_MOVE), wire(changed), wire(HEAD_MOVE)), b""]
                bridge.serve_sdk(QueuedConnection(frames), self.session(), lambda: self.now)
                self.assertEqual(self.commanded_positions(), [HEAD_GOAL, (0.25, 0.19)])
                self.assertNotIn(("clear", {}, {"head": 2}), self.robot.calls)

    def test_compatible_update_does_not_renew_original_sample(self):
        """Moving feedback that returns on the 300 ms boundary can only perform scoped hold."""
        connection = QueuedConnection([wire(HEAD_MOVE.stopped()), wire(HEAD_MOVE), b""])

        def delay():
            self.now += protocol.COMMAND_TIMEOUT_NS
            connection.enqueue([wire(HEAD_MOVE, self.now)])

        self.robot.on_switch = delay
        with self.assertRaisesRegex(RuntimeError, "发送前指令已超时"):
            bridge.serve_sdk(connection, self.session(), lambda: self.now)
        self.assertEqual([positions_from(target) for target in self.targets()], [(0.25, 0.19)])

    def test_cancel_only_cannot_rearm_from_later_same_batch_motion(self):
        """After source loss a later batch must include real neutral before HEAD can reacquire."""
        again = replace(HEAD_MOVE, epoch=2)
        def frames():
            """Advance source time around the cancelled batch and the next real neutral."""
            yield wire(HEAD_MOVE.stopped())
            yield wire(HEAD_MOVE)
            self.now += 1
            yield (wire(HEAD_MOVE.stopped(), live=False), wire(again.stopped(), self.now),
                   wire(again, self.now))
            self.now += 1
            yield wire(again, self.now)
            yield wire(again.stopped(), self.now)
            self.now += 1
            yield wire(again, self.now)
            yield b""

        bridge.serve_sdk(QueuedConnection(frames()), self.session(), lambda: self.now)
        self.assertEqual(self.commanded_positions(),
                         [HEAD_GOAL, (0.25, 0.19), HEAD_GOAL, (0.25, 0.19)])
        self.assertEqual(self.robot.calls.count(("switch", head.HEAD_CONTROLLER)), 1)


if __name__ == "__main__":
    unittest.main()
