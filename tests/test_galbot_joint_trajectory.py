"""Exercise native trajectory timing, SDK object layouts, and scoped cleanup."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import galbot_joint_trajectory as motion


def trajectory_sdk():
    """Mirror the factory types and constants of the native trajectory bindings."""
    return dict(
        Trajectory=lambda: SimpleNamespace(joint_names=[], joint_groups=[], points=[]),
        TrajectoryPoint=SimpleNamespace,
        TrajectoryControlStatus=SimpleNamespace(COMPLETED="completed", RUNNING="running"),
    )


class JointTrajectoryTest(unittest.TestCase):
    """Validate sampled joint profiles and malformed-input rejection without an SDK."""

    def test_exclusive_scopes_endpoints_and_smoothstep_velocity(self):
        """The OEM shape samples one group at 8 ms with measured start and no overshoot."""
        sdk = SimpleNamespace(**trajectory_sdk(), JointCommand=SimpleNamespace)
        for group, width in (("head", 2), ("left_arm", 7), ("right_arm", 7)):
            with self.subTest(group=group):
                names = tuple(f"{group}_joint{i + 1}" for i in range(width))
                start = tuple(0.1 * i for i in range(width))
                end = tuple(value + (-1)**i * 0.002 for i, value in enumerate(start))
                path = motion.joint_trajectory(sdk, names, start, end)
                self.assertEqual(path.joint_names, list(names))
                self.assertEqual(path.joint_groups, [])
                self.assertEqual([pt.time_from_start_second for pt in path.points],
                                 [i * 0.008 for i in range(1, 26)])
                for i in range(width):
                    joints = [p.joint_command_vec[i] for p in path.points]
                    positions = [j.position for j in joints]
                    self.assertEqual((positions[0], positions[-1]), (start[i], end[i]))
                    self.assertEqual(positions, sorted(positions, reverse=end[i] < start[i]))
                    self.assertEqual((joints[0].velocity, joints[-1].velocity), (0.0, 0.0))
                    self.assertAlmostEqual(joints[12].position, (start[i] + end[i]) / 2)

    def test_malformed_inputs_are_rejected_before_sdk_object_creation(self):
        """Malformed feedback or mismatched vectors cannot reach native serialization."""
        cases = ((["head_joint1", "head_joint2"], [0], [0, 0]),
                 (["head_joint1", "head_joint2"], [0, 0], [0, float("nan")]),
                 ([], [], []))
        for args in cases:
            with self.subTest(args=args), self.assertRaises(ValueError):
                motion.joint_trajectory(None, *args)


if __name__ == "__main__":
    unittest.main()
