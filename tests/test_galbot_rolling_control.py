"""Exercise rolling C2 references and selected-arm publication with recording SDK doubles."""

import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import galbot_arm_control as arm  # noqa: E402
import galbot_joint_trajectory as native  # noqa: E402
from galbot_teleop_protocol import ARM_NORMAL_LIMITS  # noqa: E402
from rolling_control import Curve, DT, LEAD, LimitWindowUnavailable, RollingBackend, Timeline  # noqa: E402
from test_galbot_arm_control import (LinearCalibratedModel, NativeArmRobot, NativePlanner,
                                     fake_sdk)  # noqa: E402


ZERO = (0.0,) * 7
ZERO3 = (0.0, 0.0, 0.0)


class RollingMathTests(unittest.TestCase):
    """Check the continuous polynomial, bounded tail and historical splice references."""

    def test_many_splices_preserve_c2_and_a_finite_stop(self):
        timeline = Timeline(ZERO, 0.0)
        for index in range(160):
            now = index * 0.020
            anchor = now + LEAD
            old = timeline
            curve = Curve(anchor, *old.state(anchor), (0.08 * math.sin(index / 20),) * 7)
            timeline = old.append(curve, now)
            self.assertEqual(timeline.state(anchor), old.state(anchor))
            self.assertEqual(timeline.state(anchor - DT / 2), old.state(anchor - DT / 2))
            for boundary in (anchor + 0.064, anchor + 0.128, curve.end):
                for before, after in zip(curve.state(boundary - 1e-9), curve.state(boundary + 1e-9)):
                    self.assertLess(max(abs(a - b) for a, b in zip(before, after)), 1e-6)
        self.assertLess(len(timeline.curves), 40)
        end = timeline.state(timeline.end + 1)
        self.assertEqual(end[1:], (ZERO, ZERO))
        self.assertEqual(timeline.state(timeline.end + 2), end)


class RecordingRollingRobot(NativeArmRobot):
    """Use only sent samples as actuator ground truth, optionally with physical lag."""

    def __init__(self, test):
        """Keep own physical inputs and native controller assignments per side."""
        super().__init__()
        self.test = test
        self.controllers = {side: f"{side}_other_ctrl" for side in arm.SIDE_NAMES.values()}
        self.baseline = dict.fromkeys(arm.WHOLE_BODY_NAMES, 0.0)
        self.offsets = dict.fromkeys(arm.WHOLE_BODY_NAMES, 0.0)
        self.lag = 0.0
        self.age = 0.0
        self.batches = []

    def get_active_controller(self, group):
        """Report only the requested native group."""
        return self.controllers[group]

    def switch_controller(self, controller):
        """Apply the selected native controller before returning to the backend."""
        status = super().switch_controller(controller)
        if status == "ok":
            self.controllers[controller[:-len("_pvt_ctrl")]] = controller
        return status

    def set_joint_commands_batch(self, trajectory):
        """Record real dispatch time and exact named samples from the SDK packet."""
        self.batches.append((self.test.now, trajectory))
        return super().set_joint_commands_batch(trajectory)

    def joint(self, name):
        """Interpolate actual SDK samples at feedback time, separately from the planner."""
        stamp = self.test.now - self.age - self.lag
        batches = ((sent, packet) for sent, packet in reversed(self.batches)
                   if name in packet.joint_names and sent < stamp)
        sent, packet = next(batches, (None, None))
        if packet is None:
            return self.baseline[name] + self.offsets[name]
        index = packet.joint_names.index(name)
        samples = [p.joint_command_vec[index].position for p in packet.points]
        step = min(len(samples) - 1, max(0.0, (stamp - sent) / DT - 1))
        lower = int(step)
        upper = min(lower + 1, len(samples) - 1)
        return samples[lower] + (samples[upper] - samples[lower]) * (step - lower) + self.offsets[name]

    def get_joint_states(self, joint_names):
        """Timestamp the measured values independently of the publication clock."""
        stamp = self.test.wall() - round(self.age * 1e9)
        return [SimpleNamespace(joint_name=name, position=self.joint(name), timestamp_ns=stamp)
                for name in reversed(joint_names)]

    def get_transform(self, source, frame, when, timeout):
        """Give the local planner independent physical torso and selected TCP feedback."""
        if frame == "torso_base_link":
            return self.torso, self.test.wall()
        side = arm.ARM_LEFT if frame.startswith("left_arm") else arm.ARM_RIGHT
        body = tuple(self.joint(name) for name in arm.WHOLE_BODY_NAMES)
        return (self.test.model.pose(arm.SIDE_NAMES[side], body, body[arm.ARM_SLICES[side]]),
                self.test.wall())


class RollingPathTests(unittest.TestCase):
    """Drive the real planner, recording SDK and native group-hold path together."""

    def setUp(self):
        """Construct a local clock, calibrated geometry and inspectable manufacturer checks."""
        self.now = 10.0
        self.model = LinearCalibratedModel()
        self.robot = RecordingRollingRobot(self)
        self.planner = NativePlanner()
        self.collisions = []
        self.reject_collision = False
        self.collision_delay = 0.0
        self.planner.check_collision = self.collision
        self.planner.forward_kinematics_by_state = self.native_fk
        self.telemetry = SimpleNamespace(select=lambda side: None, plans=0, submitted=0, seams=0,
                                         deferred=0, elapsed_ms=[], failure=lambda exc: None,
                                         emit=lambda **flags: None)
        self.backend = RollingBackend(self.robot, fake_sdk(self.planner), self.wall,
                                      clock=lambda: round(self.now * 1e9), model=self.model,
                                      telemetry=self.telemetry)

    def wall(self):
        """Return a stable wall-domain timestamp for simulator sensor samples."""
        return round((100 + self.now) * 1e9)

    def collision(self, states, enabled, params):
        """Record scoped collision snapshots and optionally reject or delay the read."""
        self.assertTrue(enabled)
        self.assertFalse(params.execute)
        self.now += self.collision_delay
        self.collisions.append(tuple(tuple(state.whole_body_joint) for state in states))
        return "ok", [self.reject_collision and i == 1 for i in range(len(states))]

    def native_fk(self, frame, state, reference, params):
        """Check endpoint FK independently using the expected manufacturer frame."""
        self.assertEqual(reference, "base_link")
        part = arm.ARM_SLICES[arm.ARM_LEFT if frame.startswith("left_arm") else arm.ARM_RIGHT]
        return "ok", (0.4 + 0.25 * state.whole_body_joint[part.start], 0.2, 1.0, 0, 0, 0, 1)

    def send(self, side=arm.ARM_LEFT, rate=ARM_NORMAL_LIMITS[0], verify=lambda: None):
        """Collect and send a fresh fixed-direction authorized Cartesian input."""
        self.assertTrue(self.backend.ready(side, verify))
        feedback = self.backend.read_pose(side, verify)
        self.backend.send_pose(side, feedback, (rate, 0, 0), ZERO3, verify)

    def test_signed_motion_and_time_aligned_feedback_for_both_arms(self):
        for side, sign in ((arm.ARM_LEFT, 1), (arm.ARM_RIGHT, -1)):
            with self.subTest(side=side):
                self.setUp()
                self.robot.lag = 0.048
                self.send(side, sign * ARM_NORMAL_LIMITS[0])
                self.robot.age = 0.016
                for _ in range(47):
                    self.now += 0.020
                    try:
                        self.send(side, sign * ARM_NORMAL_LIMITS[0])
                    except LimitWindowUnavailable:
                        # A too-steep replacement keeps the checked preceding finite tail.
                        pass
                self.assertGreaterEqual(len(self.robot.batches), 40)
                self.assertGreater(len(self.collisions[-1]), len(self.collisions[0]))
                first_joint = arm.WHOLE_BODY_NAMES[arm.ARM_SLICES[side]][0]
                self.assertGreater(sign * self.robot.joint(first_joint), 0.08)
                self.assertEqual(self.telemetry.submitted, len(self.robot.batches))
                self.assertGreater(self.telemetry.seams, 30)
                self.assertTrue(all(packet.joint_names == list(arm.WHOLE_BODY_NAMES[arm.ARM_SLICES[side]])
                                    for _, packet in self.robot.batches))
                self.backend.hold_pose(side)
                hold = self.robot.writes[-1][1]
                self.assertEqual(tuple(hold.target_group_trajectory_map), (arm.SIDE_NAMES[side],))
                self.assertEqual(next(iter(hold.target_group_trajectory_map.values())).target_config.target_priority, 1)

    def test_native_collision_rejects_before_any_switch(self):
        self.reject_collision = True
        with self.assertRaisesRegex(arm.ArmPlanRejected, "碰撞"):
            self.send()
        self.assertEqual(self.robot.writes, [])
        self.assertEqual(len(self.collisions), 1)

    def test_switch_rechecks_physical_first_point_and_nonselected_axes(self):
        for joint in ("left_arm_joint1", "right_arm_joint3"):
            with self.subTest(joint=joint):
                self.setUp()

                def moved_after_switch():
                    """Move a joint after planning but before the native switch returns."""
                    self.robot.offsets[joint] = 0.0035

                self.robot.switch_hook = moved_after_switch
                with self.assertRaises((arm._ArmFrameUnverified, arm.ArmPlanRejected)):
                    self.send()
                self.assertEqual(self.robot.batches, [])
                self.assertEqual(self.robot.writes, [("switch", "left_arm_pvt_ctrl")])
                self.backend.hold_pose(arm.ARM_LEFT)
                self.assertEqual(tuple(self.robot.writes[-1][1].target_group_trajectory_map), ("left_arm",))

    def test_feedback_sample_must_postdate_acquisition(self):
        self.robot.age = 0.016
        with self.assertRaisesRegex(arm._ArmFrameUnverified, "切换后采集"):
            self.send()
        self.assertEqual(self.robot.batches, [])
        self.now += 0.020
        self.send()
        self.assertEqual(len(self.robot.batches), 1)

    def test_scaled_joint_limit_window_preserves_the_braking_tail(self):
        upper = arm.ARM_LIMITS[arm.ARM_LEFT][0][1]
        start = (upper - 0.004, *ZERO[1:])
        curve, scale = self.backend._fit_limit_curve(arm.ARM_LEFT, self.now, start, ZERO, ZERO,
                                                     (0.12, *ZERO[1:]))
        self.assertTrue(0.0 < scale < 1.0)
        self.assertLessEqual(curve.state(curve.end)[0][0], upper - 0.002 + 1e-12)
        self.assertEqual(curve.state(curve.end)[1:], (ZERO, ZERO))

    def test_nonselected_body_cannot_move_between_certified_horizons(self):
        self.send()
        self.now += 0.05
        self.robot.offsets["right_arm_joint1"] = 0.003
        with self.assertRaisesRegex(arm.ArmPlanRejected, "其他关节"):
            self.send()
        self.assertEqual(len(self.robot.batches), 1)

    def test_known_ownership_loss_suppresses_publish_and_old_hold(self):
        self.send()
        self.now += 0.050
        self.robot.controllers["left_arm"] = "external"
        written = list(self.robot.writes)
        with self.assertRaisesRegex(arm.ArmPlanRejected, "控制器"):
            self.send()
        self.backend.hold_pose(arm.ARM_LEFT)
        self.assertEqual(self.robot.writes, written)

    def test_pending_scope_change_during_hold_feedback_does_not_write_new_owner(self):
        self.send()
        read_positions = self.robot.get_joint_states

        def reading_after_handoff(joint_names):
            """Change group ownership while producing the hold's measured snapshot."""
            self.robot.controllers["left_arm"] = "external"
            return read_positions(joint_names)

        self.robot.get_joint_states = reading_after_handoff
        self.backend.hold_pose(arm.ARM_LEFT)
        self.assertEqual([action for action, *_ in self.robot.writes], ["switch", "trajectory"])

    def test_no_replay_after_late_native_check_or_revocation(self):
        self.send()
        initial = tuple(self.robot.writes)
        self.now += 0.050
        self.collision_delay = 0.060
        with self.assertRaises(arm._ArmFrameUnverified):
            self.send()
        self.assertEqual(tuple(self.robot.writes), initial)
        self.collision_delay = 0.0
        before = len(self.collisions)

        def release():
            """Reject source authorization as soon as collision read returns."""
            if len(self.collisions) > before:
                raise arm.ArmSourceExpired("released")

        with self.assertRaisesRegex(arm.ArmSourceExpired, "released"):
            self.send(verify=release)
        self.assertEqual(tuple(self.robot.writes), initial)

    def test_tail_expiry_during_encoding_cannot_publish_the_old_anchor(self):
        self.send()
        end = self.backend._rolling[arm.ARM_LEFT].end
        self.now = end - 0.002
        encode = native._encode_path

        def slow_encode(*args):
            """Let the old trajectory expire after the replacement packet was built."""
            packet = encode(*args)
            self.now += 0.003
            return packet

        with patch.object(native, "_encode_path", side_effect=slow_encode):
            with self.assertRaises(arm._ArmFrameUnverified):
                self.send()
        self.assertEqual(len(self.robot.batches), 1)

    def test_completed_tail_can_only_restart_at_a_new_measured_anchor(self):
        self.send()
        end = self.backend._rolling[arm.ARM_LEFT].end
        self.now = end - 0.016
        self.collision_delay = 0.025
        with self.assertRaises(arm._ArmFrameUnverified):
            self.send()
        self.assertEqual(len(self.robot.batches), 1)
        self.collision_delay = 0.0
        self.robot.offsets["left_arm_joint1"] = 0.003
        self.now = end + 0.05
        with self.assertRaisesRegex(arm._ArmFrameUnverified, "尾段结束后"):
            self.send()
        self.assertEqual(len(self.robot.batches), 1)
        self.now = end + 0.12
        measured = self.robot.joint("left_arm_joint1")
        self.send(rate=-ARM_NORMAL_LIMITS[0])
        self.assertEqual(len(self.robot.batches), 2)
        packet = self.robot.batches[-1][1]
        self.assertEqual(packet.points[0].joint_command_vec[0].position, measured)
        self.assertLess(packet.points[-1].joint_command_vec[0].position, measured)
        self.assertEqual([op for op, *_ in self.robot.writes].count("switch"), 1)

    def test_branch_jump_retries_only_smaller_same_direction(self):
        original_solve = self.backend._solve_goal
        targets = []

        def discontinuous_first(side, feedback, desired, *args):
            """Reject the first finite branch and then solve the lesser increment."""
            targets.append(desired[0] - feedback.pose[0])
            if len(targets) == 1:
                raise arm._JointStepTooLarge("branch jump")
            return original_solve(side, feedback, desired, *args)

        self.backend._solve_goal = discontinuous_first
        self.send(rate=-ARM_NORMAL_LIMITS[0])
        self.assertEqual(len(targets), 2)
        self.assertLess(targets[0], targets[1])
        self.assertLess(targets[1], 0.0)
        self.assertEqual(len(self.robot.batches), 1)


if __name__ == "__main__":
    unittest.main()
