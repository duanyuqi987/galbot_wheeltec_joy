"""Exercise small Cartesian steps and the motion/grasp state independently of ROS."""

import math
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import galbot_arm_control as arms  # noqa: E402
import galbot_joint_trajectory as motion  # noqa: E402
import galbot_teleop_protocol as protocol  # noqa: E402
from test_galbot_joint_trajectory import trajectory_sdk  # noqa: E402


class FakeBackend:
    """Expose the same arm ownership interface without physical setters."""

    def __init__(self):
        """Keep an unchanging actual pose and record all attempted native actions."""
        self.events = []
        self.pose = (0.4, 0.2, 0.8, 0.0, 0.0, 0.0, 1.0)
        self.fail_send = False

    def ready(self, arm, verify_current):
        """Allow an arm step without simulating an SDK trajectory in flight."""
        return True

    def read_pose(self, arm, verify_current):
        """Verify authorization and return a snapshot from the selected arm."""
        verify_current()
        self.events.append(("read", arm))
        return self.pose

    def send_pose(self, arm, current, linear, angular, verify_current):
        """Capture only the current bounded target and optionally fail the native write."""
        verify_current()
        self.events.append(("pose", arm, arms.pose_target(current, linear, angular)))
        if self.fail_send:
            raise RuntimeError("native pose failure")

    def hold_pose(self, arm):
        """Record a hold for the owned arm."""
        self.events.append(("hold", arm))

    def move_tool(self, arm, rate, verify_current):
        """Record the selected tool change without affecting arm targets."""
        verify_current()
        self.events.append(("tool", arm, rate))

    def hold_tool(self, arm):
        """Simulate releasing a closing trigger, which needs no new command."""


class ArmTest(unittest.TestCase):
    """Check pose math, feedback validity, small steps, hold, and grasp preservation."""

    def test_cartesian_and_local_rotation_are_independent(self):
        """XYZ is in the parent frame and RPY composes on the right in the tool frame."""
        root_half = math.sqrt(0.5)
        pose = (0.4, 0.2, 0.8, 0, 0, root_half, root_half)
        moved = arms.pose_target(pose, (0.02, 0, 0), protocol.ZERO3)
        self.assertAlmostEqual(moved[0], 0.401296)
        self.assertEqual(moved[1:], pose[1:])
        rotated = arms.pose_target(pose, protocol.ZERO3, (math.radians(5), 0, 0))
        self.assertEqual(rotated[:3], pose[:3])
        half = math.radians(0.324) / 2
        self.assertAlmostEqual(rotated[3], root_half * math.sin(half))
        self.assertAlmostEqual(rotated[4], root_half * math.sin(half))
        self.assertAlmostEqual(math.hypot(*rotated[3:]), 1.0)

    def test_fast_standalone_requests_stay_inside_the_physical_step_limits(self):
        """Higher normal rates request more travel with the same TCP and joint bounds."""
        pose = (0.4, 0.2, 0.8, 0, 0, 0, 1)
        translated = protocol.validate(protocol.Command(
            mode=protocol.MODE_ARM, arm=protocol.ARM_LEFT, enabled=True, linear=(0.03, 0, 0),
        ))
        rotated = protocol.validate(protocol.Command(
            mode=protocol.MODE_ARM, arm=protocol.ARM_LEFT, enabled=True,
            rotation_mode=True, angular=(math.radians(7), 0, 0),
        ))
        xyz = arms.pose_target(pose, translated.linear, translated.angular)
        rpy = arms.pose_target(pose, rotated.linear, rotated.angular)
        distance = math.hypot(*(a - b for a, b in zip(xyz[:3], pose[:3])))
        angle = math.degrees(2.0 * math.atan2(math.hypot(*rpy[3:6]), rpy[6]))
        self.assertAlmostEqual(distance, 0.0018)
        self.assertAlmostEqual(angle, 0.45)
        self.assertLessEqual(distance, 0.002)
        self.assertLessEqual(angle, 0.5)
        arms.verify_actual_pose_step(xyz, pose)
        arms.verify_actual_pose_step(rpy, pose)
        with self.assertRaises(arms.ArmPlanRejected):
            arms.check_candidate_joints({"left_arm": [0.0201] + [0] * 6},
                                        translated.arm, (0,) * 7)

    def test_actual_step_accepts_exact_limit_and_quaternion_sign_flip(self):
        """The hard Cartesian limit tolerates roundoff and equivalent quaternion signs."""
        before = (0.4, 0.1, 1.0, 0, 0, 0, 1)
        half = arms.MAX_ROTATION_DELTA / 2
        at_limit = (before[0] + arms.MAX_POSE_DELTA, *before[1:3],
                    0, 0, -math.sin(half), -math.cos(half))
        arms.verify_actual_pose_step(at_limit, before)

    def test_feedback_rejects_stale_bad_pose_and_bad_joint_state(self):
        """All TCP components and every expected joint must be verified."""
        ns = 2_000_000_000
        pose = (0.4, 0.2, 0.8, 0.0, 0.0, 0.0, 1.0)
        self.assertEqual(arms.measured_pose((pose, ns), ns), pose)
        for bad in ((pose, ns - 300_000_000), ((*pose[:6], 0.5), ns),
                    ((float("nan"), *pose[1:]), ns)):
            with self.assertRaises(RuntimeError):
                arms.measured_pose(bad, ns)
        good = SimpleNamespace(joint_name="arm_1", position=0.002, timestamp_ns=ns)
        limits = {"arm_1": (-0.5, 0.5)}
        self.assertEqual(arms.checked_joint_feedback([good], limits, ns), {"arm_1": 0.002})
        with self.assertRaises(RuntimeError):
            arms.checked_joint_feedback([good, good], limits, ns)
        good.position = float("inf")
        with self.assertRaises(RuntimeError):
            arms.checked_joint_feedback([good], limits, ns)

    def test_repeated_targets_use_actual_pose_and_release_preserves_grasp(self):
        """Neither a lagging TCP nor repeated gripper frames accumulate unexecuted motion."""
        fake = FakeBackend()
        steady = [0]
        driver = arms.ArmController(None, None, lambda: steady[0],
                                    backend_factory=lambda *_: fake)
        self.assertEqual(fake.events, [])
        cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True,
                               linear=(0.02, 0, 0), gripper=-0.01)
        driver.drive(cmd, lambda: None)
        steady[0] = min(arms.ARM_UPDATE_NS, arms.GRIPPER_UPDATE_NS) - 1
        driver.drive(cmd, lambda: None)
        self.assertEqual([event[0] for event in fake.events], ["read", "pose", "tool"])
        steady[0] = arms.ARM_UPDATE_NS
        driver.drive(cmd, lambda: None)
        poses = [event for event in fake.events if event[0] == "pose"]
        self.assertEqual(poses, [poses[0], poses[0]])
        tool_count = 1 + (arms.ARM_UPDATE_NS >= arms.GRIPPER_UPDATE_NS)
        self.assertEqual([event[0] for event in fake.events].count("tool"), tool_count)
        steady[0] += arms.GRIPPER_UPDATE_NS
        driver.drive(cmd, lambda: None)
        driver.drive(cmd.stopped(), lambda: None)
        driver.stop()
        self.assertEqual(fake.events[-1], ("hold", protocol.ARM_RIGHT))
        self.assertEqual([event[2] for event in fake.events if event[0] == "tool"],
                         [-0.01] * (tool_count + 1))

    def test_feedback_latency_cannot_create_an_owned_goal(self):
        """Feedback that arrives after the original sample deadline sends no new pose or hold."""
        fake = FakeBackend()
        steady = [0]
        base_read = fake.read_pose

        def slow_read(arm, verify_current):
            """Advance time after reading a valid pose."""
            pose = base_read(arm, verify_current)
            steady[0] += protocol.COMMAND_TIMEOUT_NS
            return pose

        def verify():
            """Fail at the exact source age limit."""
            if steady[0] >= protocol.COMMAND_TIMEOUT_NS:
                raise RuntimeError("expired")

        fake.read_pose = slow_read
        driver = arms.ArmController(None, None, clock=lambda: steady[0],
                                    backend_factory=lambda *_: fake)
        cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                               linear=(0.005, 0, 0))
        with self.assertRaisesRegex(RuntimeError, "expired"):
            driver.drive(cmd, verify)
        driver.stop()
        self.assertEqual(fake.events, [("read", protocol.ARM_LEFT)])

    def test_failed_pose_attempt_is_held_and_new_arm_requires_separate_epoch(self):
        """A native failure can partly apply, so it still marks exactly one owned goal."""
        fake = FakeBackend()
        fake.fail_send = True
        driver = arms.ArmController(None, None, backend_factory=lambda *_: fake)
        cmd = protocol.Command(4, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                               linear=(0.005, 0, 0))
        with self.assertRaisesRegex(RuntimeError, "native pose failure"):
            driver.drive(cmd, lambda: None)
        driver.stop()
        self.assertEqual(fake.events[-1], ("hold", protocol.ARM_LEFT))

    def test_tool_width_bounds_leave_existing_grasp_untouched_at_limit(self):
        """A small signed position step saturates at itself without a reset command."""
        self.assertAlmostEqual(arms.gripper_target(0.05, 0.01, 0.0, 0.1), 0.0525)
        self.assertAlmostEqual(arms.gripper_target(0.05, 0.020, 0.0, 0.1), 0.0525)
        self.assertAlmostEqual(arms.gripper_target(0.05, -0.020, 0.0, 0.1), 0.0475)
        self.assertAlmostEqual(arms.gripper_target(0.05, 0.005, 0.0, 0.1), 0.05125)
        self.assertAlmostEqual(arms.gripper_target(0.001, -0.01, 0.0, 0.1), 0.0)
        self.assertIsNone(arms.gripper_target(0.0, -0.01, 0.0, 0.1))
        with self.assertRaises(RuntimeError):
            arms.gripper_target(float("nan"), 0.01, 0.0, 0.1)

    def test_measured_gripper_endpoint_tolerance_keeps_command_limits(self):
        """Quantized endpoint feedback permits inward travel and leaves outward travel saturated."""
        self.assertAlmostEqual(arms.gripper_target(0.100001, -0.01, 0.0, 0.1), 0.0975)
        self.assertIsNone(arms.gripper_target(0.100001, 0.01, 0.0, 0.1))
        self.assertAlmostEqual(arms.gripper_target(-0.000001, 0.01, 0.0, 0.1), 0.0025)
        self.assertIsNone(arms.gripper_target(-0.000001, -0.01, 0.0, 0.1))
        for width in (0.100101, -0.000101, float("inf"), float("nan")):
            with self.subTest(width=width), self.assertRaisesRegex(RuntimeError, "开度"):
                arms.gripper_target(width, -0.01, 0.0, 0.1)


class NativeArmRobot:
    """Expose the native SDK's selected-arm methods and capture exact attempted writes."""

    def __init__(self):
        """Keep deterministic, fresh readings with no movement requested by construction."""
        self.writes = []
        self.joint_names = []
        self.ns = 2_000_000_000
        self.pose = (0.4, 0.2, 1.0, 0, 0, 0, 1)
        self.torso = (0.1, 0, 0.9, 0, 0, 0, 1)
        self.position = 0.0
        self.transform_age = 0
        self.joint_age = 0
        self.joint_hook = lambda name: self.position
        self.gripper = SimpleNamespace(timestamp_ns=self.ns, width=0.05, is_moving=False)
        self.fail = set()
        self.switch_hook = lambda: None
        self.submit_hook = lambda: None
        self.execution_hook = lambda: None
        self.execution_checks = []
        self.execution_status = ["completed"]

    def switch_controller(self, controller):
        """Trace a scoped switch and allow a slow-management clock simulation."""
        self.writes.append(("switch", controller))
        self.switch_hook()
        return "fault" if "switch" in self.fail else "ok"

    def start_controller(self, group):
        """Trace a restart for exactly the selected arm."""
        self.writes.append(("start", group))
        return "fault" if "start" in self.fail else "ok"

    def set_joint_commands_batch(self, trajectory):
        """Capture the native batch and permit injected changes during its submission."""
        self.writes.append(("trajectory", trajectory))
        self.submit_hook()
        return "fault" if "trajectory" in self.fail else "ok"

    def check_trajectory_execution_status(self, groups):
        """Trace the SDK's exact list of requested groups and return its trajectory state."""
        self.execution_checks.append(groups)
        self.execution_hook()
        return self.execution_status

    def stop_controller(self, group):
        """Trace the MCU hold separately from task cancellation."""
        self.writes.append(("stop", group))
        return "fault" if "stop" in self.fail else "ok"

    def publish_target(self, native):
        """Record the raw task map, with a per-action failure status."""
        group = next(iter(native.target_group_trajectory_map.values()))
        action = "clear" if group.target_config.target_type == 2 else "pose"
        self.writes.append((action, native))
        return "fault" if action in self.fail else "ok"

    def get_joint_states(self, joint_names):
        """Return each requested joint and a fresh timestamp."""
        self.joint_names.append(joint_names)
        return [SimpleNamespace(joint_name=name, position=self.joint_hook(name),
                                timestamp_ns=self.ns - self.joint_age)
                for name in reversed(joint_names)]

    def get_transform(self, source, frame, when, timeout):
        """Return torso or TCP feedback in the expected physical base reference."""
        if (source, when, timeout) != ("base_link", 0, arms.FEEDBACK_TIMEOUT_MS):
            raise AssertionError("wrong transform reference")
        return (self.torso if frame == "torso_base_link" else self.pose,
                self.ns - self.transform_age)

    def get_gripper_state(self, end_effector):
        """Check tool scope and return fresh measured aperture."""
        if end_effector not in ("left_gripper", "right_gripper"):
            raise AssertionError(end_effector)
        return self.gripper

    def set_gripper_command(self, end_effector, width, velocity, effort, is_blocking):
        """Trace the selected aperture, rate, effort and native blocking argument."""
        self.writes.append(("grip", end_effector, width, velocity, effort, is_blocking))
        return "fault" if "grip" in self.fail else "ok"


class FakeParameter:
    """Capture the required planning-only safety flags on the native SDK parameter."""

    def set_direct_execute(self, enabled):
        """Record whether a query can command the robot directly."""
        self.execute = enabled

    def set_blocking(self, enabled):
        """Capture the behavior requested from the motion planner."""
        self.blocking = enabled

    def set_timeout(self, seconds):
        """Stash the requested planning budget."""
        self.timeout = seconds

    def set_check_collision(self, enabled):
        """Record the collision policy alongside the explicit query switch."""
        self.collision = enabled


class NativePlanner:
    """Fake the read-only planner with inspectable explicit state, commands, and failures."""

    def __init__(self):
        """Start with successful checks and expose one override for each planning step."""
        self.calls = []
        self.fail = set()
        self.result_override = None
        self.ik_targets = []
        self.ik_hook = lambda: None
        self.collision_result = [False, False, False]
        self.fk_offset = (0, 0, 0, 0, 0, 0, 0)
        self.fk_origin_offset = (0, 0, 0, 0, 0, 0, 0)
        self.fk_hook = lambda: None
        self.fk_curve = lambda _: 0.0
        self.fk_state_yaw = lambda _: 0.0
        self.actual_pose = lambda: (0.4, 0.2, 1.0, 0, 0, 0, 1)
        self.collision_hook = lambda: None
        self.desired = None
        self.origin_params = None
        self.ik_params = None

    def init(self):
        """Expose deferred planner startup without commanding any motion."""
        self.calls.append(("init",))
        return "init" not in self.fail

    def inverse_kinematics_by_state(self, pose, chains, *, target_frame, reference_frame,
                                    reference_robot_states, enable_collision_check, params):
        """Check the exact flags and return bounded selected-arm joint positions."""
        state = reference_robot_states
        self.calls.append(("ik", chains, target_frame, reference_frame, state,
                           enable_collision_check, params))
        self.ik_targets.append(tuple(pose))
        current = state.whole_body_joint[7:14] if chains == ["left_arm"] else state.whole_body_joint[14:]
        result = {chains[0]: [position + 0.005 for position in current]}
        if callable(self.result_override):
            result = self.result_override(pose, chains[0], current)
        elif self.result_override is not None:
            result = self.result_override
        if self.ik_params is params:
            self.start_pose = tuple(self.pose_from(current))
        else:
            self.start_pose = (self.model_origin if self.origin_params is params
                               else self.origin_from_feedback())
        self.desired = pose
        self.ik_params = params
        self.start_joints = current
        self.goal_joints = result.get(chains[0])
        self.ik_hook()
        return "fault" if "ik" in self.fail else "ok", result

    def origin_from_feedback(self):
        """Simulate an independent stable FK zero offset from the live TF origin."""
        return tuple(actual + bias for actual, bias in zip(self.actual_pose(), self.fk_origin_offset))

    def pose_from(self, joints):
        """Map the checked joint line to a deterministic FK curve for each test request."""
        fraction = next(((value - start) / (goal - start)
                         for value, start, goal in zip(joints, self.start_joints, self.goal_joints)
                         if goal != start), 0.0)
        target = tuple(value + offset for value, offset in zip(self.desired, self.fk_offset))
        pose = [start + (goal - start) * fraction for start, goal in zip(self.start_pose, target)]
        pose[0] += self.fk_curve(fraction)
        return pose

    def forward_kinematics_by_state(self, frame, state, reference_frame, params):
        """Record each native FK request and interpolate its simulated Cartesian position."""
        self.calls.append(("fk", frame, state, reference_frame, params))
        self.fk_hook()
        if self.ik_params is not params:
            self.origin_params = params
            self.model_origin = self.origin_from_feedback()
            return "fault" if "fk" in self.fail else "ok", self.model_origin
        segment = slice(7, 14) if frame.startswith("left") else slice(14, 21)
        pose = self.pose_from(state.whole_body_joint[segment])
        pose[5] += math.sin(self.fk_state_yaw(state.whole_body_joint) / 2)
        return "fault" if "fk" in self.fail else "ok", pose

    def check_collision(self, path, enable_collision_check, params):
        """Report all simulated collision states and optionally advance the test clock."""
        self.calls.append(("collision", path, enable_collision_check, params))
        self.collision_hook()
        return "fault" if "collision" in self.fail else "ok", self.collision_result


def fake_sdk(planner):
    """Construct the SDK mirrors needed for planning and scoped PVT output."""
    names = ("GroupCommand", "JointCommand", "TargetConfig", "TargetGroupTrajectory",
             "RobotStates", "SingoriXTarget")
    types = {name: SimpleNamespace for name in names}
    return SimpleNamespace(**types, **trajectory_sdk(), ControlStatus=SimpleNamespace(SUCCESS="ok"),
                           MotionStatus=SimpleNamespace(SUCCESS="ok", FAULT="fault"),
                           GalbotMotion=SimpleNamespace(get_instance=lambda _: planner),
                           MachineType=SimpleNamespace(G1=0), Parameter=FakeParameter,
                           TARGET_TYPE_CLEAR=2, TARGET_TYPE_PROVERRIDE=14,
                           TARGET_DATA_JOINT_POSITION=1,
                           TargetSampling=SimpleNamespace(TARGET_SAMPLING_DIRECT_PASS=1))


class IkPvtBackendTest(unittest.TestCase):
    """Exercise collision checks and exact SDK scope with conservative simulated feedback."""

    def setUp(self):
        """Build a motion-less adapter; no SDK calls occur until deliberate input."""
        self.robot = NativeArmRobot()
        self.planner = NativePlanner()
        self.planner.actual_pose = lambda: self.robot.pose
        self.sdk = fake_sdk(self.planner)
        self.now = 0
        self.backend = arms.IkPvtBackend(self.robot, self.sdk, lambda: self.robot.ns,
                                         clock=lambda: self.now)
        self.driver = arms.ArmController(
            self.robot, self.sdk, lambda: self.now, backend_factory=lambda *_: self.backend
        )

    def move(self, arm, gripper=0.0):
        """Apply a deliberate positive base-X arm request or optional trigger."""
        self.driver.drive(protocol.Command(
            1, protocol.MODE_ARM, arm, True, linear=(0.02, 0, 0), gripper=gripper
        ), lambda: None)

    def test_target_contains_only_selected_native_joint_group(self):
        """Explicit whole-body checks culminate in one exact, bounded seven-joint group."""
        self.assertEqual(self.robot.writes, [])
        self.assertEqual(self.planner.calls, [])
        samples = {name: index * 0.001 for index, name in enumerate(arms.WHOLE_BODY_NAMES)}
        self.robot.joint_hook = samples.__getitem__
        for arm, side in arms.SIDE_NAMES.items():
            with self.subTest(side=side):
                self.robot.writes.clear()
                self.move(arm)
                self.assertEqual(self.robot.writes[0], ("switch", f"{side}_pvt_ctrl"))
                op, native = self.robot.writes[1]
                self.assertEqual(op, "trajectory")
                self.assertEqual(native.joint_names, [f"{side}_joint{i}" for i in range(1, 8)])
                self.assertEqual(native.joint_groups, [])
                self.assertEqual(len(native.points), 13)
                first, last = native.points[0], native.points[-1]
                self.assertEqual(first.time_from_start_second, 0.008)
                self.assertAlmostEqual(last.time_from_start_second, 0.104)
                self.assertEqual([joint.position for joint in first.joint_command_vec],
                                 [samples[name] for name in native.joint_names])
                q = [joint.position for joint in last.joint_command_vec]
                self.assertEqual(q, [samples[name] + 0.005 for name in native.joint_names])
                self.assertEqual(self.robot.joint_names[-1], list(arms.WHOLE_BODY_NAMES))
                _, chains, tool_frame, ref, initial, enabled, params = next(
                    call for call in reversed(self.planner.calls) if call[0] == "ik"
                )
                self.assertEqual((chains, tool_frame, ref), ([side], "EndEffector", "base_link"))
                self.assertEqual(initial.base_state, list(arms.BASE_IDENTITY))
                self.assertEqual(initial.whole_body_joint, list(samples.values()))
                self.assertTrue(enabled)
                self.assertTrue(params.collision)
                self.assertFalse(params.execute or params.blocking)
                self.assertEqual(params.timeout, 0.2)
                _, path, checked, _ = next(
                    call for call in reversed(self.planner.calls) if call[0] == "collision"
                )
                self.assertTrue(checked)
                self.assertEqual(len(path), 3)
                for state in path:
                    self.assertEqual(state.base_state, list(arms.BASE_IDENTITY))
                    for index, name in enumerate(arms.WHOLE_BODY_NAMES):
                        if name not in native.joint_names:
                            self.assertEqual(state.whole_body_joint[index], samples[name])
                part = arms.ARM_SLICES[arm]
                self.assertEqual(path[2].whole_body_joint[part], q)
                self.assertEqual(path[1].whole_body_joint[part],
                                 [(samples[name] + goal) * 0.5
                                  for name, goal in zip(native.joint_names, q)])
                self.driver.stop()
                op, target = self.robot.writes[-1]
                self.assertEqual(op, "pose")
                groups = target.target_group_trajectory_map
                self.assertEqual(tuple(groups), (side,))
                hold = groups[side]
                self.assertEqual(hold.target_config.target_type, self.sdk.TARGET_TYPE_PROVERRIDE)
                self.assertEqual(hold.target_config.target_sampling,
                                 self.sdk.TargetSampling.TARGET_SAMPLING_DIRECT_PASS)
                self.assertEqual(hold.group_commands[0].time_from_start_s, 0.0)
                held_joints = hold.group_commands[0].joint_commands
                self.assertEqual([joint.position for joint in held_joints],
                                 [samples[name] for name in native.joint_names])
                self.assertEqual([joint.velocity for joint in held_joints], [0] * 7)

    def test_release_with_native_restart_fault_keeps_both_arms_available(self):
        """Replace stale goals with measured holds without touching the faulting restart API."""
        self.robot.fail = {"start"}
        self.move(protocol.ARM_LEFT)
        for index, measured in enumerate((0.002, 0.003)):
            self.robot.position = measured
            self.driver.stop()
            self.driver.stop()
            groups = self.robot.writes[-1][1].target_group_trajectory_map
            self.assertEqual(tuple(groups), ("left_arm",))
            hold = groups["left_arm"]
            self.assertEqual(hold.target_config.target_type, self.sdk.TARGET_TYPE_PROVERRIDE)
            self.assertEqual(self.robot.joint_names[-1], hold.joint_names)
            joints = hold.group_commands[0].joint_commands
            self.assertEqual([(joint.position, joint.velocity) for joint in joints],
                             [(measured, 0.0)] * 7)
            if index == 0:
                self.move(protocol.ARM_LEFT)
        self.move(protocol.ARM_RIGHT)
        self.driver.stop()
        self.driver.stop()
        self.assertEqual([event[0] for event in self.robot.writes],
                         ["switch", "trajectory", "pose", "trajectory", "pose",
                          "switch", "trajectory", "pose"])
        self.assertEqual(self.robot.writes[-3], ("switch", "right_arm_pvt_ctrl"))
        self.assertEqual(tuple(self.robot.writes[-1][1].target_group_trajectory_map),
                         ("right_arm",))

    def test_in_flight_status_is_scoped_and_wait_without_progress_does_not_send(self):
        """Measure the window from return and require progress to replace a running segment."""
        self.robot.submit_hook = lambda: setattr(self, "now", self.now + 30_000_000)
        self.move(protocol.ARM_LEFT)
        planner_entries = len(self.planner.calls)
        self.robot.execution_status = ["running"]
        self.now = 30_000_000 + motion.POINT_SPACING_NS - 1
        self.move(protocol.ARM_LEFT)
        self.assertEqual(self.robot.execution_checks, [])
        self.assertEqual(len(self.planner.calls), planner_entries)
        self.now = 30_000_000 + motion.REFRESH_NS
        self.move(protocol.ARM_LEFT)
        self.assertEqual(self.robot.execution_checks, [["left_arm"]])
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
        self.robot.execution_status = ["completed"]
        self.robot.position = 0.004
        self.now += motion.STATUS_GRACE_NS
        self.move(protocol.ARM_LEFT)
        self.assertEqual([op for op, *_ in self.robot.writes],
                         ["switch", "trajectory", "trajectory"])
        new = self.robot.writes[-1][1].points[0]
        self.assertEqual([joint.position for joint in new.joint_command_vec], [0.004] * 7)

    def test_noncompleted_abnormal_statuses_require_stop_without_another_segment(self):
        """Fail closed on a running timeout, malformed return, or rejected native state."""
        for statuses, message in ((["running"], "执行超时"), (["fault"], "状态异常"),
                                  (None, "状态异常"), ([], "状态异常"),
                                  (["completed", "completed"], "状态异常")):
            with self.subTest(statuses=statuses):
                self.move(protocol.ARM_RIGHT)
                self.robot.writes.clear()
                self.robot.execution_status = statuses
                self.now += motion.TRAJECTORY_NS + motion.STATUS_GRACE_NS
                with self.assertRaisesRegex(RuntimeError, message):
                    self.move(protocol.ARM_RIGHT)
                self.driver.stop()
                self.assertEqual([op for op, *_ in self.robot.writes], ["pose"])
                self.assertEqual(tuple(self.robot.writes[0][1].target_group_trajectory_map),
                                 ("right_arm",))

    def test_nominal_frame_cadence_with_lag_keeps_progressing_without_restarting(self):
        """Sample old positions after a lag and confirm the next real position points continue."""
        self.robot.execution_status = ["running"]
        self.planner.collision_hook = lambda: setattr(self, "now", self.now + 7_000_000)
        self.move(protocol.ARM_LEFT)
        last_sample = 0.0
        for frame_ms in (50, 103, 149, 201, 251):
            with self.subTest(frame_ms=frame_ms):
                prior = self.robot.writes[-1][1]
                lagged = tuple(joint.position for joint in prior.points[3].joint_command_vec)
                self.robot.position = lagged[0]
                self.robot.pose = tuple(self.planner.pose_from(lagged))
                self.now = frame_ms * 1_000_000
                self.move(protocol.ARM_LEFT)
                latest = self.robot.writes[-1][1]
                self.assertIsNot(latest, prior)
                positions = [sample.joint_command_vec[0].position for sample in latest.points]
                self.assertGreater(positions[0], prior.points[4].joint_command_vec[0].position)
                self.assertGreater(positions[0], last_sample)
                self.assertGreater(positions[1] - positions[0], 0.0001)
                self.assertLess(positions[-1] - positions[-2], positions[3] - positions[2])
                self.assertLessEqual(positions[-1] - self.robot.position, arms.MAX_JOINT_STEP_RAD)
                last_sample = positions[0]
        self.assertEqual([op for op, *_ in self.robot.writes].count("switch"), 1)
        self.assertGreaterEqual(len(self.robot.execution_checks), 5)
        self.assertTrue(all(check == ["left_arm"] for check in self.robot.execution_checks))
        self.driver.stop()
        self.assertEqual(tuple(self.robot.writes[-1][1].target_group_trajectory_map), ("left_arm",))

    def test_planner_delay_past_replacement_cutoff_leaves_only_the_original_tail(self):
        """An eligible refresh whose planning overshoots the window must not publish."""
        self.robot.execution_status = ["running"]
        self.move(protocol.ARM_RIGHT)
        self.now = 50_000_000
        self.robot.position = 0.001
        self.planner.collision_hook = lambda: setattr(self, "now", motion.REFRESH_CUTOFF_NS)
        self.move(protocol.ARM_RIGHT)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
        self.robot.execution_status = ["completed"]
        self.planner.collision_hook = lambda: None
        self.now = motion.TRAJECTORY_NS
        self.move(protocol.ARM_RIGHT)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory", "trajectory"])

    def test_continuation_with_fk_latency_up_to_35_ms_preserves_live_refresh(self):
        """Start planning early enough for actual FK workload on 20 Hz source input."""
        fk_ns = [2_000_000]
        self.robot.execution_status = ["running"]
        self.planner.collision_hook = lambda: setattr(self, "now", self.now + 6_000_000)
        self.planner.fk_hook = lambda: setattr(self, "now", self.now + fk_ns[0])
        self.move(protocol.ARM_LEFT)
        sent_ns = self.now
        for frame_ms, latency_ns in zip((50, 100, 150, 200, 250),
                                       (1_300_000, 2_100_000, 1_700_000, 2_100_000, 1_300_000)):
            self.now = frame_ms * 1_000_000
            fk_ns[0] = latency_ns
            previous = self.robot.writes[-1][1]
            # Model an 8 ms feedback lag at input arrival, before the entire read-only plan.
            elapsed_ns = max(0, self.now - sent_ns - 8_000_000)
            index = min(len(previous.points) - 2, max(0, elapsed_ns // 8_000_000 - 1))
            fraction = max(0.0, min(1.0, elapsed_ns / 8_000_000 - (index + 1)))
            lagged = tuple(before.position + (after.position - before.position) * fraction
                           for before, after in zip(previous.points[index].joint_command_vec,
                                                     previous.points[index + 1].joint_command_vec))
            self.robot.position = lagged[0]
            self.robot.pose = tuple(self.planner.pose_from(lagged))
            self.move(protocol.ARM_LEFT)
            current = self.robot.writes[-1][1]
            self.assertTrue(current is not previous, f"no live continuation at {frame_ms} ms")
            self.assertGreater(current.points[0].joint_command_vec[0].position, lagged[0])
            sent_ns = self.now

    def test_full_request_fits_measured_headroom_without_relaxing_hard_limits(self):
        """A valid FK/TF offset must not turn a 30 mm/s or 7 degree/s request into a lockout."""
        for arm, rotation in ((protocol.ARM_LEFT, False), (protocol.ARM_RIGHT, True)):
            with self.subTest(arm=arm, rotation=rotation):
                self.setUp()
                if rotation:
                    self.planner.fk_origin_offset = (0, 0, 0, math.sin(math.radians(0.065) / 2), 0, 0, 0)
                else:
                    self.planner.fk_origin_offset = (0.00025, 0, 0, 0, 0, 0, 0)
                motion_kw = ({"angular": (math.radians(7), 0, 0)} if rotation
                             else {"linear": (0.03, 0, 0)})
                command = protocol.Command(1, protocol.MODE_ARM, arm, True,
                                           rotation_mode=rotation, **motion_kw)
                self.driver.drive(command, lambda: None)
                self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
                planned_tcp = arms._normalized_fk(self.planner.desired)
                arms.verify_actual_pose_step(planned_tcp, self.robot.pose)
                linear, angular = arms._tcp_delta(self.planner.start_pose, planned_tcp)
                self.assertGreater(math.hypot(*(angular if rotation else linear)), 0.0)

    def test_actual_ik_residual_replans_once_inside_measured_limit(self):
        """Recheck a shortened request when nominal geometry fits but the solved endpoint does not."""
        for direction, rotation in ((1.0, False), (1.0, True), (-1.0, True)):
            with self.subTest(direction=direction, rotation=rotation):
                self.setUp()
                if rotation:
                    bias = math.sin(direction * math.radians(0.038) / 2)
                    excess = math.sin(direction * math.radians(0.03) / 2)
                    self.planner.fk_origin_offset = (0, 0, 0, bias, 0, 0, 0)
                    self.planner.fk_offset = (0, 0, 0, excess, 0, 0, 0)
                else:
                    self.planner.fk_origin_offset = (0.0001, 0, 0, 0, 0, 0, 0)
                    self.planner.fk_offset = (0.00015, 0, 0, 0, 0, 0, 0)
                rates = ({"angular": (direction * math.radians(7), 0, 0)} if rotation
                         else {"linear": (0.03, 0, 0)})
                cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                       rotation_mode=rotation, **rates)
                self.driver.drive(cmd, lambda: None)
                self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
                self.assertEqual(sum(call[0] == "ik" for call in self.planner.calls), 2)
                self.assertEqual(sum(call[0] == "collision" for call in self.planner.calls), 2)
                path = self.robot.writes[-1][1]
                goal = tuple(j.position for j in path.points[-1].joint_command_vec)
                solved = arms._normalized_fk(self.planner.pose_from(goal))
                arms.verify_actual_pose_step(solved, self.robot.pose)

    def test_finite_redundant_joint_branch_tries_one_same_snapshot_half_step(self):
        """A real branch jump has valid joints and an invalid distance from the seed."""
        for direction in (1.0, -1.0):
            with self.subTest(direction=direction):
                self.setUp()

                def branch(pose, group, seed):
                    """Use the distant IK branch at full roll and a nearby one at half roll."""
                    _, rotation = arms._tcp_delta(self.robot.pose, pose)
                    first, third = (0.11, 0.05) if math.hypot(*rotation) > math.radians(0.3) else (0.00699, 0.003)
                    delta = (direction * first, 0.0, direction * third, 0.0, 0.0, 0.0, 0.0)
                    return {group: [position + step for position, step in zip(seed, delta)]}

                self.planner.result_override = branch
                turn = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True, True,
                                        angular=(direction * math.radians(7.0), 0, 0))
                self.driver.drive(turn, lambda: None)
                paths = [call for call in self.planner.calls if call[0] == "ik"]
                self.assertEqual(len(paths), 2)
                self.assertEqual(paths[0][4].whole_body_joint, paths[1][4].whole_body_joint)
                full, half = (arms._tcp_delta(self.robot.pose, pose)[1][0]
                              for pose in self.planner.ik_targets)
                self.assertAlmostEqual(half, full * 0.5)
                self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
                final = self.robot.writes[-1][1].points[-1].joint_command_vec
                self.assertAlmostEqual(final[0].position, direction * 0.00699)
                self.assertEqual(sum(call[0] == "collision" for call in self.planner.calls), 1)
                self.driver.stop()
                self.assertEqual(tuple(self.robot.writes[-1][1].target_group_trajectory_map), ("left_arm",))

    def test_bad_ik_limit_or_shape_never_uses_a_shorter_request(self):
        """A large but finite first axis cannot hide a hard failure in a later joint."""
        low, high = arms.ARM_LIMITS[protocol.ARM_LEFT][-1]
        cases = ((high - 0.0001, high + 0.0001), (low + 0.0001, low - 0.0001),
                 (0.0, float("nan")))
        for seed, value in cases:
            with self.subTest(value=value):
                self.setUp()
                self.robot.joint_hook = lambda name: seed if name == "left_arm_joint7" else 0.0
                self.planner.result_override = {"left_arm": [0.095, 0, 0, 0, 0, 0, value]}
                with self.assertRaises(RuntimeError):
                    self.move(protocol.ARM_LEFT)
                self.assertEqual(len(self.planner.ik_targets), 1)
                self.assertEqual(self.robot.writes, [])

    def test_native_ik_fault_is_not_a_recoverable_joint_branch(self):
        """A native motion failure must not consume the geometry retry budget."""
        self.planner.fail = {"ik"}
        with self.assertRaisesRegex(arms.ArmPlanRejected, "逆解拒绝本次目标"):
            self.move(protocol.ARM_LEFT)
        self.assertEqual(len(self.planner.ik_targets), 1)
        self.assertEqual(self.robot.writes, [])

    def test_reanchor_does_not_expand_shortened_intent_or_retry_a_second_jump(self):
        """Refreshing the noise-level snapshot preserves one shrink budget for the source frame."""
        self.robot.switch_hook = lambda: setattr(
            self.robot, "joint_hook", lambda name: 0.0001 if name == "right_arm_joint1" else 0.0
        )

        def branch(pose, group, seed):
            """Jump on the full request and again after reanchoring, outside the only retry."""
            _, rotation = arms._tcp_delta(self.robot.pose, pose)
            step = 0.095 if math.hypot(*rotation) > math.radians(0.3) or len(self.planner.ik_targets) >= 3 else 0.005
            return {group: [seed[0] + step, *seed[1:]]}

        self.planner.result_override = branch
        turn = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True, True,
                                angular=(math.radians(7), 0, 0))
        with self.assertRaisesRegex(arms.ArmPlanRejected, "关节单步范围"):
            self.driver.drive(turn, lambda: None)
        self.assertEqual(len(self.planner.ik_targets), 3)
        full, half, rebased = (arms._tcp_delta(self.robot.pose, pose)[1][0]
                               for pose in self.planner.ik_targets)
        self.assertAlmostEqual(half, full * 0.5)
        self.assertAlmostEqual(rebased, half)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch"])

    def test_cancel_returning_from_branch_jump_preserves_owned_arm_hold(self):
        """A release queued during the native query prevents even the read-only half-step retry."""
        self.move(protocol.ARM_LEFT)
        segment = self.robot.writes[-1][1]
        measured = tuple(j.position for j in segment.points[-1].joint_command_vec)
        self.robot.pose = tuple(self.planner.pose_from(measured))
        self.robot.position = measured[0]
        self.now = motion.TRAJECTORY_NS
        self.planner.result_override = {"left_arm": [0.095] * 7}
        canceled = [False]
        self.planner.ik_hook = lambda: canceled.__setitem__(0, True)

        def verify():
            """Fail the post-query authorization check as soon as release is available."""
            if canceled[0]:
                raise RuntimeError("queued release")

        command = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                   linear=(0.02, 0, 0))
        with self.assertRaisesRegex(RuntimeError, "queued release"):
            self.driver.drive(command, verify)
        self.assertEqual(len(self.planner.ik_targets), 2)
        self.driver.stop()
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory", "pose"])
        hold = self.robot.writes[-1][1].target_group_trajectory_map
        self.assertEqual(tuple(hold), ("left_arm",))
        self.assertEqual(tuple(j.position for j in hold["left_arm"].group_commands[0].joint_commands),
                         measured)

    def test_shortened_live_candidate_still_requires_a_new_collision_check(self):
        """A smaller inverse solution must not inherit the earlier path's collision result."""
        self.planner.fk_origin_offset = (0.0001, 0, 0, 0, 0, 0, 0)
        self.planner.fk_offset = (0.00015, 0, 0, 0, 0, 0, 0)

        def collide_on_recheck():
            """Reject the midpoint of the second independently planned joint line."""
            if sum(call[0] == "collision" for call in self.planner.calls) == 2:
                self.planner.collision_result = [False, True, False]

        self.planner.collision_hook = collide_on_recheck
        cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True, linear=(0.03, 0, 0))
        with self.assertRaisesRegex(arms.ArmPlanRejected, "存在模型碰撞"):
            self.driver.drive(cmd, lambda: None)
        self.assertEqual(self.robot.writes, [])

    def test_full_stick_late_tcp_change_defers_only_the_overlapping_frame(self):
        """A newer but lagged TF may make one replacement unsafe without invalidating the next."""
        for arm in (protocol.ARM_LEFT, protocol.ARM_RIGHT):
            with self.subTest(arm=arm):
                self.setUp()
                command = protocol.Command(1, protocol.MODE_ARM, arm, True, linear=(0.03, 0, 0))
                self.driver.drive(command, lambda: None)
                previous = self.robot.writes[-1][1]
                selected = arms.SIDE_NAMES[arm]
                current = tuple(j.position for j in previous.points[4].joint_command_vec)
                live_pose = tuple(self.planner.pose_from(current))
                self.robot.pose = live_pose
                self.robot.joint_hook = lambda name: current[0] if name.startswith(selected) else 0.0

                def lagged_recency():
                    """A different fresh stamp can refer to a slightly older physical trajectory pose."""
                    self.robot.pose = (live_pose[0] - 0.00025, *live_pose[1:])

                self.planner.collision_hook = lagged_recency
                self.robot.execution_status = ["running"]
                self.now = 50_000_000
                self.driver.drive(command, lambda: None)
                self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
                self.planner.collision_hook = lambda: None
                self.robot.execution_status = ["completed"]
                self.robot.pose = live_pose
                self.now = motion.TRAJECTORY_NS
                self.driver.drive(command, lambda: None)
                self.assertEqual([op for op, *_ in self.robot.writes],
                                 ["switch", "trajectory", "trajectory"])
                self.driver.stop()
                self.assertEqual(tuple(self.robot.writes[-1][1].target_group_trajectory_map),
                                 (selected,))

    def test_both_arms_sustain_full_input_and_freeze_only_the_selected_arm(self):
        """Run each scope at 20 Hz and keep real planned positions inside the hard span."""
        for arm, direction in ((protocol.ARM_LEFT, 1.0), (protocol.ARM_RIGHT, -1.0)):
            with self.subTest(arm=arm):
                self.setUp()
                self.robot.execution_status = ["running"]
                self.planner.fk_hook = lambda: setattr(self, "now", self.now + 1_400_000)
                self.planner.collision_hook = lambda: setattr(self, "now", self.now + 6_000_000)
                cmd = protocol.Command(1, protocol.MODE_ARM, arm, True, linear=(direction * 0.03, 0, 0))
                self.driver.drive(cmd, lambda: None)
                last_sent = self.now
                for stamp_ms in (50, 100, 150, 200, 250, 300, 350, 400):
                    self.now = stamp_ms * 1_000_000
                    previous = self.robot.writes[-1][1]
                    age_ns = max(8_000_000, self.now - last_sent - 8_000_000)
                    slot = min(len(previous.points) - 2, age_ns // 8_000_000 - 1)
                    lagged = tuple(j.position for j in previous.points[slot].joint_command_vec)
                    self.robot.position = lagged[0]
                    self.robot.pose = tuple(self.planner.pose_from(lagged))
                    self.driver.drive(cmd, lambda: None)
                    latest = self.robot.writes[-1][1]
                    self.assertTrue(latest is not previous, f"no continuing target at {stamp_ms} ms")
                    end = self.planner.pose_from(tuple(j.position for j in latest.points[-1].joint_command_vec))
                    arms.verify_actual_pose_step(arms._normalized_fk(end), self.robot.pose)
                    last_sent = self.now
                self.driver.drive(cmd.stopped(), lambda: None)
                group, = self.robot.writes[-1][1].target_group_trajectory_map
                self.assertEqual(group, arms.SIDE_NAMES[arm])

    def test_full_stick_at_workspace_limit_still_rejects_before_ownership(self):
        """The measured work radius still rejects an outward request near its boundary."""
        self.robot.torso = (0.1, 0.2, 1.0, 0, 0, 0, 1)
        self.robot.pose = (1.0993, 0.2, 1.0, 0, 0, 0, 1)
        command = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                   linear=(0.03, 0, 0))
        with self.assertRaisesRegex(arms.ArmPlanRejected, "工作范围"):
            self.driver.drive(command, lambda: None)
        self.assertEqual(self.robot.writes, [])

    def test_positive_joint_space_alignment_does_not_hide_single_axis_reversal(self):
        """An IK branch that reverses a significant joint must wait for the old finite tail."""
        self.robot.execution_status = ["running"]
        self.planner.result_override = {"left_arm": [0.02, 0.02] + [0.0] * 5}
        self.move(protocol.ARM_LEFT)
        original = self.robot.writes[-1][1]
        measured = tuple(joint.position for joint in original.points[4].joint_command_vec)
        self.robot.pose = tuple(self.planner.pose_from(measured))
        names = arms.WHOLE_BODY_NAMES[arms.ARM_SLICES[protocol.ARM_LEFT]]
        positions = dict(zip(names, measured))
        self.robot.joint_hook = lambda name: positions.get(name, 0.0)
        self.planner.result_override = {
            "left_arm": [measured[0] - 0.01, measured[1] + 0.02, *measured[2:]],
        }
        self.now = 50_000_000
        self.move(protocol.ARM_LEFT)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
        self.robot.execution_status = ["completed"]
        self.now = 110_000_000
        self.move(protocol.ARM_LEFT)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory", "trajectory"])

    def test_false_completion_with_stationary_feedback_never_restarts_motion(self):
        """An SDK completion report cannot renew the progress deadline without physical movement."""
        self.move(protocol.ARM_RIGHT)
        for self.now in (104_000_000, 160_000_000, 210_000_000, 260_000_000):
            self.move(protocol.ARM_RIGHT)
        self.now = motion.PROGRESS_DEADLINE_NS
        with self.assertRaisesRegex(RuntimeError, "实测位置未推进"):
            self.move(protocol.ARM_RIGHT)
        self.driver.stop()
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory", "pose"])

    def test_rejected_native_batch_reports_failure_and_holds_owned_arm(self):
        """A rejected submission never progresses to closing the gripper or a new segment."""
        self.robot.fail = {"trajectory"}
        with self.assertRaisesRegex(RuntimeError, "关节轨迹发送失败"):
            self.move(protocol.ARM_RIGHT, gripper=-0.01)
        self.driver.stop()
        self.assertEqual([op for op, *_ in self.robot.writes],
                         ["switch", "trajectory", "pose"])

    def test_management_deadline_expires_before_target_publish(self):
        """A switch that consumes the source-time budget can only lead to measured hold."""
        self.robot.switch_hook = lambda: setattr(self, "now", protocol.COMMAND_TIMEOUT_NS)

        def verify_current():
            """Use a controlled elapsed clock to enforce the original input deadline."""
            if self.now >= protocol.COMMAND_TIMEOUT_NS:
                raise RuntimeError("expired")

        cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True,
                               linear=(0.02, 0, 0))
        with self.assertRaisesRegex(RuntimeError, "expired"):
            self.driver.drive(cmd, verify_current)
        self.driver.stop()
        self.assertEqual([event[0] for event in self.robot.writes], ["switch", "pose"])

    def test_bad_feedback_stops_before_switch_and_rejected_target_is_never_sent(self):
        """Old, out-of-bound, or implausible feedback is rejected without commands."""
        invalid = (
            ("position", 4.0),
            ("transform_age", protocol.COMMAND_TIMEOUT_NS),
            ("joint_age", protocol.COMMAND_TIMEOUT_NS),
            ("pose", (1.2, 0, 0.9, 0, 0, 0, 1)),
        )
        for field, value in invalid:
            with self.subTest(field=field):
                previous = getattr(self.robot, field)
                setattr(self.robot, field, value)
                with self.assertRaises(RuntimeError):
                    self.move(protocol.ARM_LEFT)
                self.driver.stop()
                setattr(self.robot, field, previous)
        self.assertEqual(self.robot.writes, [])

    def test_failed_switch_never_holds_or_clears_unacquired_group(self):
        """A rejected management call gives no permission to stop pre-existing arm work."""
        self.robot.fail = {"switch"}
        with self.assertRaisesRegex(RuntimeError, "控制器切换"):
            self.move(protocol.ARM_LEFT)
        self.driver.stop()
        self.assertEqual(self.robot.writes, [("switch", "left_arm_pvt_ctrl")])

    def test_invalid_ik_and_fk_are_rejected_before_controller_ownership(self):
        """Reject other groups, missing joints, nonfinite or large steps and wrong FK."""
        for result in ({"right_arm": [0] * 7}, {"left_arm": [0] * 6},
                       {"left_arm": [0] * 6 + [float("nan")]},
                       {"left_arm": [0] * 6 + [0.021]}):
            with self.subTest(result=result):
                self.planner.result_override = result
                with self.assertRaises(RuntimeError):
                    self.move(protocol.ARM_LEFT)
                self.driver.stop()
        self.planner.result_override = None
        self.planner.fk_offset = (0.001, 0, 0, 0, 0, 0, 0)
        with self.assertRaisesRegex(RuntimeError, "正解"):
            self.move(protocol.ARM_LEFT)
        self.driver.stop()
        self.assertEqual(self.robot.writes, [])

    def test_unavailable_or_positive_collision_is_not_allowed(self):
        """Fail closed for missing, malformed, or colliding sampled points."""
        cases = (({"collision"}, [False] * 3), (set(), [False, True, False]),
                 (set(), [False, False]))
        for failed, collision in cases:
            with self.subTest(collision=collision, failed=failed):
                self.planner.fail = failed
                self.planner.collision_result = collision
                with self.assertRaisesRegex(RuntimeError, "碰撞"):
                    self.move(protocol.ARM_LEFT)
                self.driver.stop()
        self.assertEqual(self.robot.writes, [])

    def test_stale_command_during_collision_check_cannot_switch_or_send(self):
        """Native read-only call latency cannot renew the command or claim an unowned arm."""
        self.planner.collision_hook = lambda: setattr(self, "now", protocol.COMMAND_TIMEOUT_NS)

        def verify_current():
            """Simulate the same source deadline used before native output."""
            if self.now >= protocol.COMMAND_TIMEOUT_NS:
                raise RuntimeError("expired")

        cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True, linear=(0.02, 0, 0))
        with self.assertRaisesRegex(RuntimeError, "expired"):
            self.driver.drive(cmd, verify_current)
        self.driver.stop()
        self.assertEqual(self.robot.writes, [])

    def test_actual_motion_during_planning_cannot_expand_joint_step(self):
        """Stop if the candidate no longer matches latest selected or nonselected feedback."""
        self.robot.switch_hook = lambda: setattr(self.robot, "position", -0.03)
        with self.assertRaisesRegex(RuntimeError, "非选中关节"):
            self.move(protocol.ARM_LEFT)
        self.driver.stop()
        self.assertEqual([entry[0] for entry in self.robot.writes], ["switch", "pose"])

    def test_path_origin_cannot_cross_the_checked_endpoint_before_publish(self):
        """A fresh joint within 0.02 rad of the goal can still lie outside the checked path."""
        self.planner.result_override = {"left_arm": [0.018] * 7}

        def cross_target():
            """Simulate the selected arm moving from zero past the validated joint target."""
            self.robot.joint_hook = lambda name: 0.037 if name.startswith("left_arm") else 0.0

        self.robot.switch_hook = cross_target
        self.move(protocol.ARM_LEFT)
        self.assertEqual(self.robot.writes, [("switch", "left_arm_pvt_ctrl")])

    def test_fk_agreement_with_intent_cannot_exceed_actual_cartesian_range(self):
        """A small FK residual never extends the actual position or rotation ceiling."""
        self.planner.fk_offset = (0.00075, 0, 0, 0, 0, 0, 0)
        with self.assertRaisesRegex(arms.ArmPlanRejected, "末端相对实测位姿"):
            self.move(protocol.ARM_LEFT)
        self.driver.stop()
        extra = math.sin(math.radians(0.19) / 2)
        self.planner.fk_offset = (0, 0, 0, extra, 0, 0, 0)
        rotate = protocol.Command(
            1, protocol.MODE_ARM, protocol.ARM_LEFT, True, True,
            angular=(math.radians(5.0), 0, 0)
        )
        with self.assertRaisesRegex(arms.ArmPlanRejected, "末端相对实测位姿"):
            self.driver.drive(rotate, lambda: None)
        self.assertEqual(self.robot.writes, [])

    def test_fk_translation_within_step_cap_still_retimes_for_requested_speed(self):
        """A forward FK residual may require more time even below the hard 2 mm step cap."""
        self.planner.fk_offset = (0.0004, 0, 0, 0, 0, 0, 0)
        self.move(protocol.ARM_LEFT)
        trajectory = self.robot.writes[-1][1]
        self.assertGreater(len(trajectory.points), 13)
        self.assertLessEqual(trajectory.points[-1].time_from_start_second, 0.2)

    def test_fine_fk_step_in_opposite_direction_is_rejected(self):
        """A loose positional IK tolerance cannot authorize an opposite fine step."""
        self.planner.fk_offset = (-0.00072, 0, 0, 0, 0, 0, 0)
        cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                               linear=(0.005, 0, 0))
        with self.assertRaisesRegex(arms.ArmPlanRejected, "方向"):
            self.driver.drive(cmd, lambda: None)
        self.assertEqual(self.robot.writes, [])

    def test_tiny_fk_reversal_within_seed_and_model_noise_is_only_dropped(self):
        """A sub-micrometer solver wobble must not lock the session's steering epoch."""
        rate = 0.000227
        self.planner.result_override = {"left_arm": [0.000002] * 7}
        self.planner.fk_offset = (-rate * 0.0648 - 0.0000005, 0, 0, 0, 0, 0, 0)
        cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                               linear=(rate, 0.0, 0.0))
        self.driver.drive(cmd, lambda: None)
        self.assertEqual(self.robot.writes, [])
        self.planner.result_override = None
        self.planner.fk_offset = (0, 0, 0, 0, 0, 0, 0)
        self.now = arms.ARM_UPDATE_NS
        self.move(protocol.ARM_LEFT)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])

    def test_native_zero_solution_does_not_replace_or_extend_a_running_segment(self):
        """A smaller same-direction frame leaves an already submitted segment's finite tail."""
        self.move(protocol.ARM_LEFT)
        scope = self.backend._trajectories[protocol.ARM_LEFT]
        submitted = scope._segment
        self.robot.execution_status = ["running"]
        self.planner.result_override = {"left_arm": [0.0] * 7}
        self.now = 50_000_000
        cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                               linear=(0.000227, 0.0, 0.0))
        self.driver.drive(cmd, lambda: None)
        self.assertIs(scope._segment, submitted)
        self.driver.stop()
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory", "pose"])

    def test_fine_multi_axis_fk_rotation_retimes_using_shortest_angle(self):
        """The fine rate limit applies to the requested local rotation vector's total norm."""
        half_error = math.sin(math.radians(0.05) / 2) / math.sqrt(2.0)
        self.planner.fk_offset = (0, 0, 0, half_error, half_error, 0, 0)
        rate = math.radians(1.0) / math.sqrt(2.0)
        cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True, True,
                               angular=(rate, rate, 0.0))
        self.driver.drive(cmd, lambda: None)
        path = self.robot.writes[-1][1]
        self.assertGreater(len(path.points), 13)
        poses = [arms._normalized_fk(self.planner.pose_from(
            tuple(joint.position for joint in point.joint_command_vec)
        )) for point in path.points]
        for before, after in zip(poses, poses[1:]):
            _, angular = arms._tcp_delta(before, after)
            self.assertLessEqual(math.hypot(*angular), math.radians(1.0) * 0.008 + 1e-10)

    def test_fk_position_drift_in_rotation_only_request_is_bounded(self):
        """Uncommanded translation gets only its explicit small measurement allowance."""
        rotation = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True, True,
                                    angular=(0.0, math.radians(1.0), 0.0))
        self.planner.fk_offset = (0.0002, 0.0, 0.0, 0, 0, 0, 0)
        with self.assertRaisesRegex(arms.ArmPlanRejected, "分量发生漂移"):
            self.driver.drive(rotation, lambda: None)
        self.assertEqual(self.robot.writes, [])

    def test_fk_curvature_checks_interior_intervals_even_if_final_pose_agrees(self):
        """A nonlinear TCP path consumes an adjusted 8 ms budget though the endpoint is exact."""
        self.planner.fk_curve = lambda fraction: 0.001 * fraction * (1.0 - fraction)
        self.move(protocol.ARM_LEFT)
        trajectory = self.robot.writes[-1][1]
        positions = [self.planner.pose_from(tuple(j.position for j in pt.joint_command_vec))[0]
                     for pt in trajectory.points]
        self.assertGreater(len(trajectory.points), 13)
        self.assertTrue(all(abs(end - start) <= 0.02 * 0.008 + 1e-10
                            for start, end in zip(positions, positions[1:])))

    def test_latest_tcp_after_switch_still_bounds_the_actual_step(self):
        """Feedback drift at controller handover cannot push a previously valid FK over its cap."""
        original = self.robot.pose
        self.robot.switch_hook = lambda: setattr(
            self.robot, "pose", (original[0] - 0.00075, *original[1:])
        )
        with self.assertRaisesRegex(arms.ArmPlanRejected, "末端相对实测位姿"):
            self.move(protocol.ARM_LEFT)
        self.assertEqual(self.robot.writes, [("switch", "left_arm_pvt_ctrl")])

    def test_recent_fine_origin_change_leaves_same_scope_available_for_a_fresh_plan(self):
        """An actual origin shift beyond stationary feedback noise requires a new plan."""
        original = self.robot.pose

        def drift():
            """Move TF and matching selected joints while switching the controller."""
            self.robot.pose = (original[0] - 0.000037, *original[1:])
            self.robot.joint_hook = lambda name: -0.000571 if name.startswith("left_arm") else 0.0

        self.robot.switch_hook = drift
        fine = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                linear=(0.005, 0, 0))
        self.driver.drive(fine, lambda: None)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch"])
        self.now += arms.ARM_UPDATE_NS
        self.driver.drive(fine, lambda: None)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])

    def test_stationary_tf_and_fk_zero_bias_is_not_motion_at_first_waypoint(self):
        """Static TF/FK offset across the first point must not consume 8 ms of motion budget."""
        self.planner.fk_origin_offset = (0.00012, 0.0, 0.0, 0, math.sin(math.radians(0.006) / 2), 0, 0)
        arm = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                               linear=(0.005, 0, 0))
        self.driver.drive(arm, lambda: None)
        _, path = self.robot.writes[-1]
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
        self.assertEqual([joint.position for joint in path.points[0].joint_command_vec], [0.0] * 7)

    def test_final_feedback_keeps_one_checked_snapshot_but_rejects_real_drift(self):
        """Keep the fully checked grid for micro-noise and reject significant late movement."""
        for drift in (0.0001, 0.0028):
            with self.subTest(drift=drift):
                self.setUp()
                original = self.robot.pose

                def move_during_grid():
                    """Change the measured position after the start grid has already been prepared."""
                    self.planner.fk_hook = lambda: None
                    self.robot.joint_hook = lambda name: drift if name.startswith("left_arm") else 0.0
                    self.robot.pose = (original[0] + drift * 0.2592, *original[1:])

                self.robot.switch_hook = lambda: setattr(self.planner, "fk_hook", move_during_grid)
                self.move(protocol.ARM_LEFT)
                if drift > arms.MAX_REBASE_DRIFT_RAD:
                    self.assertEqual([op for op, *_ in self.robot.writes], ["switch"])
                else:
                    self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
                    path = self.robot.writes[-1][1]
                    self.assertEqual([j.position for j in path.points[0].joint_command_vec], [0.0] * 7)

    def test_other_arm_readback_jitter_cannot_mix_two_fk_models_in_a_fine_rotation(self):
        """A late nonselected-arm sample may differ while the checked 8 ms grid stays coherent."""
        self.planner.fk_state_yaw = lambda joints: math.radians(0.02) if joints[14] else 0.0

        def jitter():
            """Refresh the inactive right arm while evaluating left-arm waypoints."""
            self.planner.fk_hook = lambda: None
            self.robot.joint_hook = lambda name: 0.0001 if name == "right_arm_joint1" else 0.0

        self.robot.switch_hook = lambda: setattr(self.planner, "fk_hook", jitter)
        turn = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True, True,
                                angular=(0.0, 0.0, math.radians(1.0)))
        self.driver.drive(turn, lambda: None)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
        fk_states = [call[2].whole_body_joint for call in self.planner.calls if call[0] == "fk"]
        self.assertTrue(all(body[14] == 0.0 for body in fk_states))

    def test_final_nonselected_drift_is_measured_from_snapshot_used_for_collision(self):
        """A 3.8 mrad change after replanning cannot hide behind the older initial zero."""
        def final_drift():
            """Move the unscheduled joint across zero while the rebuilt grid is evaluated."""
            self.planner.fk_hook = lambda: None
            self.robot.joint_hook = lambda name: -0.0019 if name == "right_arm_joint1" else 0.0

        def switching():
            """Make the rebuilt collision path start with a positive opposite-arm sample."""
            self.robot.joint_hook = lambda name: 0.0019 if name == "right_arm_joint1" else 0.0
            self.planner.collision_hook = lambda: setattr(self.planner, "fk_hook", final_drift)

        self.robot.switch_hook = switching
        with self.assertRaisesRegex(RuntimeError, "非选中关节"):
            self.move(protocol.ARM_LEFT)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch"])

    def test_final_tcp_motion_outside_noise_does_not_pull_back_to_the_checked_start(self):
        """Small per-joint changes cannot hide a substantive net translation or rotation."""
        cases = ((0.00009, math.radians(0.01), ["switch", "trajectory"]),
                 (0.00021, 0.0, ["switch"]),
                 (0.0, math.radians(0.04), ["switch"]))
        for translation, angle, writes in cases:
            with self.subTest(translation=translation, angle=angle):
                self.setUp()
                original = self.robot.pose

                def drift():
                    """Move the live TCP beyond static noise after its path snapshot."""
                    self.planner.fk_hook = lambda: None
                    self.robot.joint_hook = lambda name: 0.0001 if name.startswith("left_arm") else 0.0
                    self.robot.pose = (original[0] + translation, *original[1:3],
                                       0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))

                self.robot.switch_hook = lambda: setattr(self.planner, "fk_hook", drift)
                self.move(protocol.ARM_LEFT)
                self.assertEqual([op for op, *_ in self.robot.writes], writes)

    def test_unstable_restart_after_completed_segment_rejects_only_the_arm(self):
        """A completed segment cannot turn a later bad start into an SDK execution fault."""
        self.move(protocol.ARM_RIGHT)

        def drift():
            """Keep producing an unstable next start without actual forward progress."""
            self.robot.joint_hook = lambda name: -0.0002 if name.startswith("right_arm") else 0.0

        self.planner.collision_hook = drift
        for self.now in range(104_000_000, 404_000_000, 50_000_000):
            self.robot.joint_hook = lambda _: 0.0
            self.move(protocol.ARM_RIGHT)
        self.now = 404_000_000
        self.robot.joint_hook = lambda _: 0.0
        with self.assertRaisesRegex(arms.ArmPlanRejected, "实测起点持续无法匹配"):
            self.move(protocol.ARM_RIGHT)
        self.driver.stop()
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory", "pose"])

    def test_speed_deferrals_cannot_keep_a_stationary_submitted_segment_alive(self):
        """A completed native segment with no feedback advance retains its original deadline."""
        fine = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True,
                                linear=(0.005, 0, 0))
        self.driver.drive(fine, lambda: None)
        original = self.robot.pose
        self.planner.collision_hook = lambda: setattr(self.robot, "pose",
                                                     (original[0] - 0.000037, *original[1:]))
        for self.now in (104_000_000, 154_000_000, 204_000_000, 254_000_000):
            self.robot.pose = original
            self.driver.drive(fine, lambda: None)
        self.now = motion.PROGRESS_DEADLINE_NS
        self.robot.pose = original
        with self.assertRaisesRegex(RuntimeError, "实测位置未推进"):
            self.driver.drive(fine, lambda: None)
        self.driver.stop()
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory", "pose"])

    def test_persistently_incompatible_first_origin_expires_without_submitting(self):
        """Time bound retries even when no arm segment has ever made measurable progress."""
        fine = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True,
                                linear=(0.005, 0, 0))
        original = self.robot.pose
        def drift():
            """Simulate a physical movement during every planned first segment."""
            self.robot.pose = (original[0] - 0.000037, *original[1:])
            self.robot.joint_hook = lambda name: -0.000571 if name.startswith("right_arm") else 0.0

        self.planner.collision_hook = drift
        for self.now in range(0, motion.PROGRESS_DEADLINE_NS, 50_000_000):
            self.robot.pose = original
            self.robot.joint_hook = lambda _: 0.0
            self.driver.drive(fine, lambda: None)
        self.now = motion.PROGRESS_DEADLINE_NS
        self.robot.pose = original
        self.robot.joint_hook = lambda _: 0.0
        with self.assertRaisesRegex(arms.ArmPlanRejected, "实测起点持续无法匹配"):
            self.driver.drive(fine, lambda: None)
        self.driver.stop()
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "pose"])

    def test_first_checked_point_cannot_pull_back_after_controller_switch(self):
        """A permissible feedback drift can still make the first 8 ms command unsafe."""
        original = self.robot.pose

        def drift():
            """Simulate a forward change within both existing hard start-drift limits."""
            self.robot.joint_hook = lambda name: 0.0028 if name.startswith("left_arm") else 0.0
            self.robot.pose = (original[0] + 0.00056, *original[1:])

        self.robot.switch_hook = drift
        self.move(protocol.ARM_LEFT)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch"])
        scope = self.backend._trajectories[protocol.ARM_LEFT]
        self.assertIsNone(scope._progress_anchor)
        self.now += arms.ARM_UPDATE_NS
        self.move(protocol.ARM_LEFT)
        _, path = self.robot.writes[-1]
        self.assertEqual(path.points[0].joint_command_vec[0].position, 0.0028)

    def test_completed_restart_cannot_pull_back_after_fresh_planning(self):
        """A completed segment does not authorize an unsafe first point on the next segment."""
        self.move(protocol.ARM_RIGHT)
        completed = self.robot.writes[-1][1]
        final = tuple(joint.position for joint in completed.points[-1].joint_command_vec)
        reached = tuple(self.planner.pose_from(final))
        self.robot.joint_hook = lambda name: 0.005 if name.startswith("right_arm") else 0.0
        self.robot.pose = reached

        def drift():
            """Advance again during the read-only plan, after it latched its old origin."""
            self.robot.joint_hook = lambda name: 0.0078 if name.startswith("right_arm") else 0.0
            self.robot.pose = (reached[0] + 0.00056, *reached[1:])

        self.now += motion.TRAJECTORY_NS
        self.planner.collision_hook = drift
        self.move(protocol.ARM_RIGHT)
        self.assertIs(self.robot.writes[-1][1], completed)
        self.planner.collision_hook = lambda: None
        self.now += arms.ARM_UPDATE_NS
        self.move(protocol.ARM_RIGHT)
        self.assertEqual(self.robot.writes[-1][1].points[0].joint_command_vec[0].position, 0.0078)

    def test_first_waypoint_allows_feedback_noise_but_checks_each_joint(self):
        """A static TCP cannot hide an unsafe joint correction and small jitter is benign."""
        original = self.robot.pose

        def drift():
            """Move just one joint in the fake feedback without a corresponding TCP change."""
            self.robot.joint_hook = lambda name: 0.0028 if name == "left_arm_joint3" else 0.0

        self.robot.switch_hook = drift
        self.move(protocol.ARM_LEFT)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch"])
        self.driver.stop()
        self.robot.joint_hook = lambda _: 0.0
        self.robot.pose = original

        def noise():
            """Inject a sub-micrometer TCP shift and ten microradians during planning."""
            self.robot.joint_hook = lambda name: 0.00001 if name.startswith("left_arm") else 0.0
            self.robot.pose = (original[0] + 0.0000005, *original[1:])

        self.planner.collision_hook = noise
        self.move(protocol.ARM_LEFT)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "pose", "trajectory"])

    def test_fallback_retries_only_the_failed_operations_and_preserves_original_error(self):
        """Attempt stop and CLEAR independently, then retry only their unfinished subset."""
        for failed in (("stop",), ("clear",), ("stop", "clear")):
            with self.subTest(failed=failed):
                self.move(protocol.ARM_RIGHT)
                self.robot.writes.clear()
                self.robot.fail = {"pose", *failed}
                with self.assertRaisesRegex(RuntimeError, "实测关节保持"):
                    self.driver.stop()
                self.assertEqual([op for op, *_ in self.robot.writes],
                                 ["pose", "stop", "clear"])
                self.assertEqual(self.robot.writes[1], ("stop", "right_arm"))
                clear = self.robot.writes[2][1].target_group_trajectory_map
                self.assertEqual(tuple(clear), ("right_arm",))
                self.robot.writes.clear()
                self.robot.fail = set(failed)
                with self.assertRaisesRegex(RuntimeError, "实测关节保持"):
                    self.driver.stop()
                self.assertEqual([op for op, *_ in self.robot.writes], list(failed))
                self.robot.writes.clear()
                self.robot.fail.clear()
                self.driver.stop()
                self.driver.stop()
                self.assertEqual([op for op, *_ in self.robot.writes], list(failed))

    def test_failed_hold_write_falls_back_once_without_resending_on_close(self):
        """A rejected hold triggers only scoped fallback, and close does not send motion."""
        self.move(protocol.ARM_RIGHT)
        self.robot.writes.clear()
        self.robot.fail = {"pose"}
        with self.assertRaisesRegex(RuntimeError, "实测关节保持"):
            self.driver.stop()
        self.robot.fail.clear()
        self.driver.stop()
        self.assertEqual([op for op, *_ in self.robot.writes], ["pose", "stop", "clear"])

    def test_stale_hold_feedback_falls_back_without_publishing_a_hold(self):
        """Never reuse old feedback or issue a motion after fallback has stopped the group."""
        self.move(protocol.ARM_LEFT)
        self.robot.writes.clear()
        self.robot.joint_age = protocol.COMMAND_TIMEOUT_NS
        with self.assertRaisesRegex(RuntimeError, "反馈时间戳异常或过期"):
            self.driver.stop()
        self.robot.joint_age = 0
        self.driver.stop()
        self.assertEqual([op for op, *_ in self.robot.writes], ["stop", "clear"])
        self.assertEqual(self.robot.writes[0], ("stop", "left_arm"))
        clear = self.robot.writes[1][1].target_group_trajectory_map
        self.assertEqual(tuple(clear), ("left_arm",))
        self.assertEqual(clear["left_arm"].target_config.target_type, self.sdk.TARGET_TYPE_CLEAR)

    def test_read_only_prepare_never_touches_a_controller_or_tool(self):
        """Motion client startup finishes before command readiness and issues zero writes."""
        self.driver.prepare()
        self.driver.prepare()
        self.assertEqual(self.planner.calls, [("init",)])
        self.assertEqual(self.robot.writes, [])

    def test_ik_rechecks_one_jump_and_obeys_one_absolute_time_budget(self):
        """A second read-only solve is allowed, with the same source deadline."""
        self.planner.result_override = {"left_arm": [0.021] * 7}
        cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True, linear=(0.02, 0, 0))
        with self.assertRaises(arms.ArmPlanRejected):
            self.driver.drive(cmd, lambda: 0.08)
        calls = [call for call in self.planner.calls if call[0] == "ik"]
        self.assertEqual(len(calls), 2)
        initial, shortened = (pose[0] - self.robot.pose[0] for pose in self.planner.ik_targets)
        self.assertAlmostEqual(shortened, initial * 0.5)
        self.assertEqual(calls[-1][-1].timeout, 0.08)
        self.assertEqual(self.robot.writes, [])

    def _timestamp_gripper_feedback(self, elapsed_ns):
        """Advance the SDK wall clock and supply a newly timestamped aperture measurement."""
        self.robot.ns += elapsed_ns
        self.robot.gripper.timestamp_ns = self.robot.ns

    def test_gripper_open_freezes_measured_width_but_closing_and_idle_preserve_grasp(self):
        """Release freezes only our opening and does not reset existing effort or close goals."""
        self.robot.gripper.width = 0.1
        self.robot.gripper.effort = 100.0
        self.driver.stop()
        self.assertEqual(self.robot.writes, [])
        self.robot.gripper.width = 0.05
        cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True, gripper=0.01)
        self.driver.drive(cmd, lambda: None)
        _, endpoint, target, velocity, effort, blocking = self.robot.writes[-1]
        self.assertEqual((endpoint, velocity, effort, blocking),
                         ("right_gripper", 0.01, arms.GRIPPER_EFFORT, False))
        self.assertAlmostEqual(target, 0.0525)
        self.robot.gripper.width = 0.051
        self.robot.gripper.is_moving = True
        self.driver.stop()
        self.assertEqual(self.robot.writes[-1],
                         ("grip", "right_gripper", 0.051, 0.01, arms.GRIPPER_EFFORT, False))
        self.robot.gripper.is_moving = False
        self._timestamp_gripper_feedback(50_000_000)
        close = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True, gripper=-0.01)
        self.driver.drive(close, lambda: None)
        self.assertAlmostEqual(self.robot.writes[-1][2], 0.0485)
        self.driver.stop()
        self.assertEqual(len(self.robot.writes), 3)

    def test_fast_gripper_refreshes_owned_motion_from_actual_width_without_windup(self):
        """Moving jaws get 50 ms rolling goals; neither stalled nor delayed feedback adds distance."""
        left = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True, gripper=0.020)
        self.driver.drive(left, lambda: None)
        self.assertEqual(len(self.robot.writes), 1)
        kind, tool, target, speed, effort, blocking = self.robot.writes[0]
        self.assertEqual((kind, tool, speed, effort, blocking),
                         ("grip", "left_gripper", 0.020, arms.GRIPPER_EFFORT, False))
        self.assertAlmostEqual(target, 0.0525)
        self.robot.gripper.width = 0.051
        self.robot.gripper.is_moving = True
        self.now = 49_999_999
        self.driver.drive(left, lambda: None)
        self.assertEqual(len(self.robot.writes), 1)
        self.now = 50_000_000
        self._timestamp_gripper_feedback(50_000_000)
        self.driver.drive(left, lambda: None)
        self.assertAlmostEqual(self.robot.writes[-1][2], 0.0535)
        self.assertEqual(len(self.robot.writes), 2)
        self.now += 190_000_000
        self._timestamp_gripper_feedback(190_000_000)
        self.driver.drive(left, lambda: None)
        self.assertEqual(len(self.robot.writes), 2)
        self.robot.gripper.width = 0.0515
        self.now += 350_000_000
        self._timestamp_gripper_feedback(350_000_000)
        self.driver.drive(left, lambda: None)
        self.assertAlmostEqual(self.robot.writes[-1][2], 0.054)
        self.robot.gripper.width = 0.052
        self.driver.drive(left.stopped(), lambda: None)
        self.assertEqual(self.robot.writes[-1],
                         ("grip", "left_gripper", 0.052, 0.020, arms.GRIPPER_EFFORT, False))

        right = protocol.Command(2, protocol.MODE_ARM, protocol.ARM_RIGHT, True, gripper=-0.020)
        self.robot.gripper.width = 0.05
        # Motion outside this controller's scope may not be retargeted.
        count = len(self.robot.writes)
        self.driver.drive(right, lambda: None)
        self.assertEqual(len(self.robot.writes), count)
        self.robot.gripper.is_moving = False
        self.now += 50_000_000
        self.driver.drive(right, lambda: None)
        kind, tool, target, speed, effort, blocking = self.robot.writes[-1]
        self.assertEqual((kind, tool, speed, effort, blocking),
                         ("grip", "right_gripper", 0.020, arms.GRIPPER_EFFORT, False))
        self.assertAlmostEqual(target, 0.0475)
        self.robot.gripper.width = 0.049
        self.robot.gripper.is_moving = True
        self.now += 60_000_000
        self._timestamp_gripper_feedback(60_000_000)
        self.driver.drive(right, lambda: None)
        self.assertAlmostEqual(self.robot.writes[-1][2], 0.0465)
        count = len(self.robot.writes)
        self.driver.stop()
        self.assertEqual(len(self.robot.writes), count)

    def test_gripper_pressure_drop_cannot_reverse_a_goal_on_delayed_feedback(self):
        """Fresh-but-delayed width must not make reduced trigger pressure move the jaws backward."""
        for arm, direction in ((protocol.ARM_LEFT, -1), (protocol.ARM_RIGHT, 1)):
            with self.subTest(arm=arm):
                robot = NativeArmRobot()
                steady_ns = [0]
                clock = lambda: steady_ns[0]
                backend = arms.IkPvtBackend(robot, self.sdk, lambda: robot.ns, clock=clock)
                driver = arms.ArmController(robot, self.sdk, clock,
                                            backend_factory=lambda *_: backend)
                feedback = robot.gripper
                feedback.width = 0.050
                feedback.is_moving = False
                feedback.timestamp_ns = robot.ns
                full = protocol.Command(1, protocol.MODE_ARM, arm, True,
                                        gripper=direction * 0.020)
                reduced = protocol.Command(1, protocol.MODE_ARM, arm, True,
                                           gripper=direction * 0.005)
                driver.drive(full, lambda: None)
                first = robot.writes[-1]
                self.assertAlmostEqual(first[2], 0.050 + direction * 0.0025)

                # Under the age limit, but physical aperture may already have moved.
                steady_ns[0] += 100_000_000
                robot.ns += 100_000_000
                feedback.is_moving = True
                count = len(robot.writes)
                driver.drive(reduced, lambda: None)
                self.assertEqual(robot.writes[-1], first)
                self.assertEqual(len(robot.writes), count)

                steady_ns[0] += 50_000_000
                robot.ns += 50_000_000
                feedback.width = 0.050 + direction * 0.002
                feedback.timestamp_ns = robot.ns - 25_000_000
                driver.drive(reduced, lambda: None)
                self.assertEqual(len(robot.writes), count + 1)
                self.assertAlmostEqual(robot.writes[-1][2], feedback.width + direction * 0.00125)
                self.assertEqual(robot.writes[-1][3], 0.005)

                driver.stop()
                if direction > 0:
                    self.assertEqual(robot.writes[-1][2], feedback.width)
                else:
                    self.assertEqual(len(robot.writes), count + 1)

    def test_gripper_rearm_keeps_the_closing_goal_and_feedback_fence(self):
        """A new LB cycle cannot undo a goal still held by the gripper controller."""
        feedback = self.robot.gripper
        sent_wall = self.robot.ns
        feedback.timestamp_ns = sent_wall - 20_000_000
        full = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True, gripper=-0.020)
        reduced = protocol.Command(2, protocol.MODE_ARM, protocol.ARM_RIGHT, True, gripper=-0.005)
        self.driver.drive(full, lambda: None)
        self.driver.stop()
        first = self.robot.writes[-1]
        self.assertAlmostEqual(first[2], 0.0475)
        self.now = 170_000_000
        self.robot.ns += self.now
        self.driver.drive(reduced, lambda: None)
        self.assertEqual(self.robot.writes, [first])

        # A different timestamp can also predate the write. Its width would otherwise advance.
        self.now += 50_000_000
        self.robot.ns += 50_000_000
        feedback.width = 0.048
        feedback.timestamp_ns = sent_wall - 1_000_000
        self.driver.drive(reduced, lambda: None)
        self.assertEqual(self.robot.writes, [first])

        # A newer sample that shows the closing goal still unfulfilled cannot widen the jaw.
        self.now += 50_000_000
        self.robot.ns += 50_000_000
        feedback.width = 0.0495
        feedback.timestamp_ns = self.robot.ns
        self.driver.drive(reduced, lambda: None)
        self.assertEqual(self.robot.writes, [first])

        # Once the jaw reaches its prior target, the new cycle can keep closing.
        self.now += 50_000_000
        self._timestamp_gripper_feedback(50_000_000)
        feedback.width = 0.0475
        self.driver.drive(reduced, lambda: None)
        self.assertEqual(len(self.robot.writes), 2)
        self.assertAlmostEqual(self.robot.writes[-1][2], 0.04625)

        # An intentional opposite direction may use fresh, stationary feedback on rearm.
        self.driver.stop()
        self.now += 50_000_000
        self._timestamp_gripper_feedback(50_000_000)
        opening = protocol.Command(3, protocol.MODE_ARM, protocol.ARM_RIGHT, True, gripper=0.005)
        self.driver.drive(opening, lambda: None)
        self.assertEqual(len(self.robot.writes), 3)
        self.assertAlmostEqual(self.robot.writes[-1][2], 0.04875)

    def test_gripper_honors_fresh_aperture_before_opening_freeze_or_reversal(self):
        """Reject expired feedback and freeze an opening before a genuine closing request."""
        opening = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True, gripper=0.020)
        closing = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True, gripper=-0.020)
        self.driver.drive(opening, lambda: None)
        feedback = self.robot.gripper
        feedback.width = 0.051
        feedback.is_moving = True
        self.robot.ns += 300_000_000
        with self.assertRaisesRegex(RuntimeError, "反馈"):
            self.driver.stop()
        self.assertEqual(len(self.robot.writes), 1)

        feedback.timestamp_ns = self.robot.ns - 10_000_000
        self.now = 50_000_000
        self.driver.drive(closing, lambda: None)
        self.assertEqual(len(self.robot.writes), 2)
        self.assertEqual(self.robot.writes[-1][2], 0.051)
        feedback.is_moving = False
        self.now += 50_000_000
        self._timestamp_gripper_feedback(50_000_000)
        self.driver.drive(closing, lambda: None)
        self.assertAlmostEqual(self.robot.writes[-1][2], 0.0485)

    def test_gripper_freeze_is_attempted_if_arm_hold_fails(self):
        """A pose cleanup error cannot bypass cancellation of an outstanding jaw opening."""
        self.move(protocol.ARM_LEFT, gripper=0.01)
        self.robot.fail = {"pose"}
        with self.assertRaises(RuntimeError):
            self.driver.stop()
        self.assertEqual([event[0] for event in self.robot.writes[-4:]],
                         ["pose", "stop", "clear", "grip"])
        self.assertEqual(self.robot.writes[-1][1:3], ("left_gripper", 0.05))

    def test_gripper_release_clips_hold_to_hard_upper_command_bound(self):
        """Releasing an opening grip freezes at the permitted endpoint despite measurement error."""
        self.robot.gripper.width = 0.099
        opening = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True, gripper=0.01)
        self.driver.drive(opening, lambda: None)
        self.robot.gripper.width = 0.100001
        self.robot.gripper.is_moving = True
        self.driver.stop()
        self.driver.stop()
        expected = ("grip", "right_gripper", 0.10, 0.01, arms.GRIPPER_EFFORT, False)
        self.assertEqual(self.robot.writes, [expected, expected])


class LinearCalibratedModel:
    """A deterministic selected-arm model with fixed body and affine base-X kinematics."""

    def __init__(self):
        """Record local solve seeds and waypoint evaluations independently of SDK calls."""
        self.solves = []
        self.evaluations = []
        self.unsolved = False
        self.joint_override = None

    def pose(self, side, whole_body, joints):
        """Evaluate a verified angle vector without moving or consulting the opposite arm."""
        self.evaluations.append((side, whole_body, joints))
        return (0.4 + 0.25 * joints[0], 0.2, 1.0, 0, 0, 0, 1)

    def solve(self, side, whole_body, desired, limits, max_step, verify_current):
        """Record bounded local variables and return a deterministic candidate or no solution."""
        verify_current()
        self.solves.append((side, whole_body, desired, limits, max_step))
        part = arms.ARM_SLICES[protocol.ARM_LEFT if side == "left_arm" else protocol.ARM_RIGHT]
        if self.unsolved:
            return None
        if self.joint_override is not None:
            return self.joint_override
        return ((desired[0] - 0.4) / 0.25, *whole_body[part][1:])


class CalibratedArmTest(unittest.TestCase):
    """The configured planner uses local IK/FK and independent fixed-count SDK verification."""

    def setUp(self):
        """Run production arm control with physical-feedback and vendor-planner doubles."""
        self.robot = NativeArmRobot()
        self.planner = NativePlanner()
        self.model = LinearCalibratedModel()
        self.native_scale = 0.25
        self.native_bias = 0.0
        self.sdk = fake_sdk(self.planner)
        self.now = 0
        self.planner.forward_kinematics_by_state = self.native_fk
        self.planner.fail.add("ik")
        with patch.dict(os.environ, {"GALBOT_JOY_ARM_BACKEND": "ik_pvt"}), patch.object(
                arms, "_load_calibrated_model", return_value=self.model) as loader:
            self.driver = arms.ArmController(self.robot, self.sdk, lambda: self.now,
                                             lambda: self.robot.ns)
        loader.assert_called_once()

    def native_fk(self, frame, state, reference, params):
        """Independently compute or perturb exactly the two manufacturer check poses."""
        self.planner.calls.append(("fk", frame, state, reference, params))
        index = 7 if frame.startswith("left") else 14
        xyz = (0.4 + self.native_scale * state.whole_body_joint[index] + self.native_bias, 0.2, 1.0)
        return "ok", (*xyz, 0, 0, 0, 1)

    def move(self, arm=protocol.ARM_LEFT, rate=0.02):
        """Feed a new live request after each 50 ms control period."""
        self.now += 50_000_000
        self.driver.drive(protocol.Command(1, protocol.MODE_ARM, arm, True,
                                           linear=(rate, 0, 0)), lambda: None)

    def test_native_ik_fault_is_unused_and_both_arms_keep_exact_joint_scope(self):
        """Manufacturer FK and collisions check the same local path without solving it."""
        for arm, side in arms.SIDE_NAMES.items():
            with self.subTest(side=side):
                self.robot.writes.clear()
                self.planner.calls.clear()
                self.model.solves.clear()
                self.model.evaluations.clear()
                self.move(arm, 0.02 if arm == protocol.ARM_LEFT else -0.02)
                self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
                trajectory = self.robot.writes[1][1]
                part = arms.ARM_SLICES[arm]
                self.assertEqual(trajectory.joint_names, list(arms.WHOLE_BODY_NAMES[part]))
                self.assertEqual(self.robot.writes[0], ("switch", side + "_pvt_ctrl"))
                self.assertEqual([op for op, *_ in self.planner.calls if op != "init"],
                                 ["fk", "fk", "collision"])
                _, _, _, limits, max_step = self.model.solves[0]
                self.assertEqual((limits, max_step), (arms.ARM_LIMITS[arm], arms.MAX_JOINT_STEP_RAD))
                self.assertGreaterEqual(len(self.model.evaluations), len(trajectory.points))
                states = self.planner.calls[-1][1]
                for state in states:
                    self.assertEqual(state.whole_body_joint[:part.start] +
                                     state.whole_body_joint[part.stop:], [0.0] * 14)
                positions = [point.joint_command_vec[0].position for point in trajectory.points]
                self.assertAlmostEqual(positions[-1], states[-1].whole_body_joint[part.start])
                self.assertLessEqual(max(abs(q) for q in positions), arms.MAX_JOINT_STEP_RAD)
                self.assertLessEqual(max(abs(b-a)*0.25 for a,b in zip(positions, positions[1:])),
                                     0.02 * motion.POINT_SPACING_S + 1e-12)
                self.driver.stop()
                self.assertEqual(tuple(self.robot.writes[-1][1].target_group_trajectory_map), (side,))

    def test_unsolved_or_inconsistent_frame_can_recover_on_same_held_lb(self):
        """No local solution or mismatching native and local anchors authorizes movement."""
        self.model.unsolved = True
        self.move()
        self.model.unsolved = False
        self.native_bias = 0.001
        self.move()
        self.assertEqual(self.robot.writes, [])
        self.native_bias = 0.0
        self.move()
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])

    def test_fresh_read_after_native_collision_detects_late_arm_drift(self):
        """A native RPC cannot certify a path after the physical start moved under it."""
        def move_feedback():
            """Shift the actual selected wrist 0.25 mm while collision evaluation is in flight."""
            self.robot.pose = (0.40025, *self.robot.pose[1:])
            self.robot.joint_hook = lambda name: 0.001 if name == "left_arm_joint1" else 0.0

        self.planner.collision_hook = move_feedback
        self.move()
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch"])
        self.planner.collision_hook = lambda: None
        self.move()
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
        trajectory = self.robot.writes[1][1]
        self.assertEqual(trajectory.points[0].joint_command_vec[0].position, 0.001)

    def test_independent_native_endpoint_timing_rejects_hidden_fine_rate_excess(self):
        """Valid absolute FK and joint steps do not excuse excess actual endpoint speed."""
        self.native_scale = 0.5
        with self.assertRaisesRegex(arms.ArmPlanRejected, "厂家端点.*方向和速度"):
            self.move(rate=0.005)
        self.assertEqual(self.robot.writes, [])

    def test_stale_feedback_drops_only_current_calibrated_frame(self):
        """Old SDK transform or joint timestamps may safely recover on the next live input."""
        self.robot.transform_age = 300_000_000
        self.move()
        self.robot.transform_age = 0
        self.robot.joint_age = 300_000_000
        self.move()
        self.assertEqual(self.robot.writes, [])
        self.robot.joint_age = 0
        self.move()
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])

    def test_measured_hard_limit_uses_only_the_owned_stop_and_clear(self):
        """An invalid physical joint is never used as a hold target or sent to the other arm."""
        self.move()
        self.now += 150_000_000
        self.robot.joint_hook = lambda name: 3.10 if name == "left_arm_joint1" else 0.0
        with self.assertRaisesRegex(arms.ArmPlanRejected, "实测角度超出许可范围"):
            self.move()
        self.driver.stop()
        self.assertEqual([op for op, *_ in self.robot.writes],
                         ["switch", "trajectory", "stop", "clear"])
        self.assertEqual(self.robot.writes[-2], ("stop", "left_arm"))
        self.assertEqual(tuple(self.robot.writes[-1][1].target_group_trajectory_map), ("left_arm",))

    def test_native_collision_and_calibrated_joint_hard_limit_reject_before_switch(self):
        """A local solution cannot bypass physical joint bounds or vendor collisions."""
        self.planner.collision_result = [False, True, False]
        with self.assertRaisesRegex(arms.ArmPlanRejected, "存在模型碰撞"):
            self.move()
        self.planner.collision_result = [False, False, False]
        self.model.joint_override = (3.10, 0, 0, 0, 0, 0, 0)
        with self.assertRaisesRegex(arms.ArmPlanRejected, "关节硬限"):
            self.move()
        self.assertEqual(self.robot.writes, [])


class PointCalibratedModel(LinearCalibratedModel):
    """Map two selected joints to base-X and local yaw for point-path tests."""

    def pose(self, side, whole_body, joints):
        """Return the expected named arm pose with an optional interior-only bow."""
        x, y, z, *_ = super().pose(side, whole_body, joints)
        return (x, y + self.bow(joints[0]) + joints[2], z,
                0.0, 0.0, math.sin(joints[1] / 2), math.cos(joints[1] / 2))

    def bow(self, position):
        """Keep the default joint line straight in the uncommanded Cartesian axis."""
        return 0.0

    def solve(self, side, whole_body, desired, limits, max_step, verify_current):
        """Preserve the selected arm seed and solve the exact requested X/yaw."""
        solution = super().solve(side, whole_body, desired, limits, max_step, verify_current)
        if solution is None or self.joint_override is not None:
            return solution
        return (solution[0], 2 * math.atan2(desired[5], desired[6]),
                desired[1] - 0.2 - self.bow(solution[0]), *solution[3:])


class ArmPointTest(unittest.TestCase):
    """Check one finite point step from the ordinary ArmController entry."""

    def setUp(self):
        """Use an independent fake native FK, full arm snapshots and SDK write recorder."""
        self.robot = NativeArmRobot()
        self.planner = NativePlanner()
        self.model = PointCalibratedModel()
        self.now = 1_000_000_000
        self.edges = {}
        self.planner.collision_result = [False] * 9
        self.planner.forward_kinematics_by_state = self.native_fk
        self.sdk = fake_sdk(self.planner)
        self.driver = arms.ArmController(
            self.robot, self.sdk, lambda: self.now, lambda: self.robot.ns,
            backend_factory=lambda robot, sdk, wall, clock: arms.IkPvtBackend(
                robot, sdk, wall, clock=clock, model=self.model))

    def native_fk(self, frame, state, reference, params):
        """Check the two submitted endpoints using separate pose arithmetic."""
        self.planner.calls.append(("fk", frame, state, reference, params))
        index = 7 if frame.startswith("left") else 14
        x, theta = state.whole_body_joint[index:index+2]
        return "ok", (0.4 + 0.25 * x, 0.2, 1.0, 0, 0,
                      math.sin(theta / 2), math.cos(theta / 2))

    def move(self, point_id, *, arm=protocol.ARM_LEFT, fine=False, angular=False, sign=1,
             edge_ns=None, verify_current=lambda: None):
        """Send a live pulse or its same-ID keeper with a small directional joystick value."""
        request = (0.004 * sign, 0, 0)
        command = protocol.Command(1, protocol.MODE_ARM, arm, True, angular, fine,
                                   linear=protocol.ZERO3 if angular else request,
                                   angular=(0, 0, request[0]) if angular else protocol.ZERO3)
        self.now += 1
        edge = self.edges.setdefault(point_id, self.now if edge_ns is None else edge_ns)
        self.driver.drive(SimpleNamespace(**{**vars(command), "point_id": edge}), verify_current)

    def test_point_sizes_rates_and_exact_collision_line_for_two_arm_layers(self):
        for arm, fine, angular, sign in ((protocol.ARM_LEFT, False, False, 1),
                                         (protocol.ARM_RIGHT, True, False, -1),
                                         (protocol.ARM_LEFT, False, True, -1),
                                         (protocol.ARM_RIGHT, True, True, 1)):
            with self.subTest(arm=arm, fine=fine, angular=angular):
                self.setUp()
                self.move(1, arm=arm, fine=fine, angular=angular, sign=sign)
                self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
                trajectory = self.robot.writes[-1][1]
                part = arms.ARM_SLICES[arm]
                self.assertEqual(trajectory.joint_names, list(arms.WHOLE_BODY_NAMES[part]))
                self.assertLessEqual(len(trajectory.points), 100)
                for index, point in enumerate(trajectory.points, 1):
                    self.assertAlmostEqual(point.time_from_start_second, index * 0.008)
                index, conversion = (1, 180 / math.pi) if angular else (0, 0.25)
                positions = [p.joint_command_vec[index].position for p in trajectory.points]
                target, rate = ((0.8, 5) if fine else (3, 15)) if angular else (
                    (0.005, 0.02) if fine else (0.02, 0.06))
                self.assertAlmostEqual(positions[-1] * conversion, sign * target)
                self.assertLessEqual(max(abs(b - a) for a, b in zip(positions, positions[1:]))
                                     * conversion, rate * 0.008 + 1e-12)
                self.assertLessEqual(max(abs(b - a) for a, b in zip(positions, positions[1:])),
                                     0.30 * 0.008 + 1e-12)
                checks = [(op, *args) for op, *args in self.planner.calls if op != "init"]
                self.assertEqual([op for op, *_ in checks], ["fk", "fk", "collision"])
                self.assertEqual(len(checks[-1][1]), 9)
                for body in (s.whole_body_joint for s in checks[-1][1]):
                    self.assertEqual(body[:part.start] + body[part.stop:], [0.0] * 14)
                    self.assertTrue(any(abs(body[part.start + index] - p) < 1e-12 for p in positions))
                self.assertGreater(len(self.model.solves), 1)

    def test_same_id_and_busy_new_id_never_publish_after_completion(self):
        self.move(1)
        trajectory = self.robot.writes[-1][1]
        self.now += 50_000_000
        self.robot.execution_status = ["running"]
        self.move(1)
        self.move(2, sign=-1)
        end_ns = self.edges[1] + round(trajectory.points[-1].time_from_start_second * 1e9)
        self.now = end_ns + 1
        goal = trajectory.points[-1].joint_command_vec[0].position
        self.robot.joint_hook = lambda name: goal if name == "left_arm_joint1" else 0.0
        self.robot.pose = (0.4 + 0.25 * goal, *self.robot.pose[1:])
        self.robot.execution_status = ["completed"]
        self.move(2, sign=-1)
        self.move(1)
        self.move(3, edge_ns=end_ns - 50_000_000, sign=-1)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
        self.move(4, sign=-1)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory", "trajectory"])

    def test_stationary_point_reports_group_reject_and_release_holds_that_arm(self):
        self.move(1, arm=protocol.ARM_RIGHT)
        self.robot.execution_status = ["running"]
        self.now += 300_000_000
        with self.assertRaisesRegex(arms.ArmPlanRejected, "未推进"):
            self.move(1, arm=protocol.ARM_RIGHT)
        self.driver.stop()
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory", "pose"])
        self.assertEqual(tuple(self.robot.writes[-1][1].target_group_trajectory_map), ("right_arm",))

    def test_trigger_between_scheduled_end_and_verified_completion_is_consumed(self):
        self.move(1)
        trajectory = self.robot.writes[-1][1]
        goal = trajectory.points[-1].joint_command_vec[0].position
        nominal = self.now + round(trajectory.points[-1].time_from_start_second * 1e9)
        self.now = nominal - 20_000_000
        self.robot.execution_status = ["running"]
        self.robot.joint_hook = lambda name: goal * 0.99 if name == "left_arm_joint1" else 0.0
        self.move(1)
        self.now = nominal + 50_000_000
        self.robot.execution_status = ["completed"]
        self.robot.joint_hook = lambda name: goal if name == "left_arm_joint1" else 0.0
        self.robot.pose = (0.4 + 0.25 * goal, *self.robot.pose[1:])
        self.move(2, edge_ns=nominal + 10_000_000)
        self.move(2)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])
        self.move(3, sign=-1)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory", "trajectory"])

    def test_other_arm_movement_invalidates_only_the_running_point(self):
        self.move(1)
        self.now += 50_000_000
        self.robot.execution_status = ["running"]
        self.robot.joint_hook = lambda name: 0.003 if name == "right_arm_joint1" else 0.0
        with self.assertRaisesRegex(arms.ArmPlanRejected, "非选中关节"):
            self.move(1)
        self.driver.stop()
        native = self.robot.writes[-1][1]
        self.assertEqual(tuple(native.target_group_trajectory_map), ("left_arm",))

    def test_original_edge_expires_during_fresh_heartbeat_planning(self):
        def slow_collision():
            """Advance beyond the click deadline while a newer keeper stays authorized."""
            self.now += 20_000_000

        self.planner.collision_hook = slow_collision
        with self.assertRaisesRegex(arms.ArmSourceExpired, "原始边沿已超时"):
            self.move(1, edge_ns=self.now - 290_000_000, verify_current=lambda: 0.25)
        self.assertEqual(self.robot.writes, [])
        self.move(1, verify_current=lambda: 0.25)
        self.assertEqual(self.robot.writes, [])

    def test_first_seen_expired_edge_is_consumed_without_refreshing_its_permission(self):
        self.move(1, edge_ns=self.now - 300_000_000, verify_current=lambda: 0.25)
        self.move(1, verify_current=lambda: 0.25)
        self.assertEqual(self.planner.calls, [])
        self.assertEqual(self.robot.writes, [])
        self.move(2, verify_current=lambda: 0.25)
        self.assertEqual([op for op, *_ in self.robot.writes], ["switch", "trajectory"])

    def test_collision_and_uncommanded_interior_bow_reject_before_output(self):
        self.planner.collision_result[4] = True
        with self.assertRaisesRegex(arms.ArmPlanRejected, "碰撞"):
            self.move(1)
        self.assertEqual(self.robot.writes, [])
        self.planner.collision_result[4] = False
        self.model.bow = lambda q: 0.003 * math.sin(math.pi * q / 0.08)
        with self.assertRaisesRegex(arms.ArmPlanRejected, "偏离"):
            self.move(2)
        self.assertEqual(self.robot.writes, [])


if __name__ == "__main__":
    unittest.main()
