"""Exercise small Cartesian steps and the motion/grasp state independently of ROS."""

import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import galbot_arm_control as arms  # noqa: E402
import galbot_teleop_protocol as protocol  # noqa: E402


class FakeBackend:
    """Expose the same arm ownership interface without physical setters."""

    def __init__(self):
        """Keep an unchanging actual pose and record all attempted native actions."""
        self.events = []
        self.pose = (0.4, 0.2, 0.8, 0.0, 0.0, 0.0, 1.0)
        self.fail_send = False

    def read_pose(self, arm, verify_current):
        """Verify authorization and return a snapshot from the selected arm."""
        verify_current()
        self.events.append(("read", arm))
        return self.pose

    def send_pose(self, arm, pose, verify_current):
        """Capture only the current bounded target and optionally fail the native write."""
        verify_current()
        self.events.append(("pose", arm, pose))
        if self.fail_send:
            raise RuntimeError("native pose failure")

    def hold_pose(self, arm):
        """Record a hold for the owned arm."""
        self.events.append(("hold", arm))

    def move_tool(self, arm, rate, verify_current):
        """Record the selected tool change without affecting arm targets."""
        verify_current()
        self.events.append(("tool", arm, rate))


class ArmTest(unittest.TestCase):
    """Check pose math, feedback validity, small steps, hold, and grasp preservation."""

    def test_cartesian_and_local_rotation_are_independent(self):
        """XYZ is in the parent frame and RPY composes on the right in the tool frame."""
        root_half = math.sqrt(0.5)
        pose = (0.4, 0.2, 0.8, 0, 0, root_half, root_half)
        moved = arms.pose_target(pose, (0.02, 0, 0), protocol.ZERO3)
        self.assertAlmostEqual(moved[0], 0.405)
        self.assertEqual(moved[1:], pose[1:])
        rotated = arms.pose_target(pose, protocol.ZERO3, (math.radians(5), 0, 0))
        self.assertEqual(rotated[:3], pose[:3])
        half = math.radians(1.25) / 2
        self.assertAlmostEqual(rotated[3], root_half * math.sin(half))
        self.assertAlmostEqual(rotated[4], root_half * math.sin(half))
        self.assertAlmostEqual(math.hypot(*rotated[3:]), 1.0)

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
        steady[0] = arms.ARM_UPDATE_NS - 1
        driver.drive(cmd, lambda: None)
        self.assertEqual([event[0] for event in fake.events], ["read", "pose", "tool"])
        steady[0] += 1
        driver.drive(cmd, lambda: None)
        self.assertEqual(fake.events[1], fake.events[4])
        driver.drive(cmd.stopped(), lambda: None)
        driver.stop()
        self.assertEqual(fake.events[-1], ("hold", protocol.ARM_RIGHT))
        self.assertEqual([event[2] for event in fake.events if event[0] == "tool"],
                         [-0.01, -0.01])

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
        self.assertAlmostEqual(arms.gripper_target(0.001, -0.01, 0.0, 0.1), 0.0)
        self.assertIsNone(arms.gripper_target(0.0, -0.01, 0.0, 0.1))
        with self.assertRaises(RuntimeError):
            arms.gripper_target(float("nan"), 0.01, 0.0, 0.1)


if __name__ == "__main__":
    unittest.main()
