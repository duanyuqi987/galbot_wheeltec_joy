"""Check calibrated FK and bounded IK using a synthetic two-arm URDF."""

import math
from pathlib import Path
import sys
import tempfile
import unittest
from xml.etree import ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from galbot_arm_control import WHOLE_BODY_NAMES  # noqa: E402
from galbot_arm_kinematics import load_kinematics  # noqa: E402


def model_xml():
    """Build independent arm chains with a shared rotating torso and redundant wrist."""
    robot = ET.Element("robot", name="synthetic")
    ET.SubElement(robot, "link", name="base_link")

    def add(name, kind, parent, child, axis="0 0 1", xyz="0 0 0", rpy="0 0 0"):
        """Append a child link and joint with the specified URDF transform."""
        ET.SubElement(robot, "link", name=child)
        joint = ET.SubElement(robot, "joint", name=name, type=kind)
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=child)
        ET.SubElement(joint, "origin", xyz=xyz, rpy=rpy)
        ET.SubElement(joint, "axis", xyz=axis)

    add("leg_joint1", "revolute", "base_link", "torso")
    for side, sign in (("left_arm", 1), ("right_arm", -1)):
        axes = ("2 0 0", "0 1 0", "0 0 1", "1 0 0", "0 1 0", "0 0 1", "1 0 0")
        parent = "torso"
        for index, axis in enumerate(axes, start=1):
            child = f"{side}_link{index}"
            add(f"{side}_joint{index}", "prismatic" if index <= 3 else "revolute",
                parent, child, axis, f"0 {sign * 0.2} 0.8" if index == 1 else "0 0 0")
            parent = child
        add(f"{side}_mount", "fixed", parent, f"{side}_end_effector_mount_link",
            xyz="0.13 0 0", rpy="0 0 0.1")
    return robot


class CalibratedKinematicsTests(unittest.TestCase):
    """Exercise the offline model through its public pose and solve interfaces."""

    def setUp(self):
        """Use explicit 21-axis zero feedback and limits for the mock arm."""
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / "calibration.urdf"
        self.robot = model_xml()
        self.whole = (0.0,) * 21
        self.seed = (0.0,) * 7
        self.limits = ((-1.0, 1.0),) * 7

    def load(self, names=WHOLE_BODY_NAMES):
        """Write the current fixture and load its named joint order."""
        ET.ElementTree(self.robot).write(self.path)
        return load_kinematics(names, self.path)

    def test_fk_uses_joint_origin_axis_mount_and_shared_leg(self):
        model = self.load()
        whole = (math.pi / 2,) + self.whole[1:]
        joints = (0.01,) + self.seed[1:]
        pose = model.pose("left_arm", whole, joints)
        yaw = math.pi / 2 + 0.1
        expected = (-0.2, 0.14, 0.8, 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        for actual, target in zip(pose, expected):
            self.assertAlmostEqual(actual, target)

    def test_two_arms_signed_small_steps_and_seeded_redundant_wrist(self):
        model = self.load()
        for side in ("left_arm", "right_arm"):
            for axis, magnitude in ((0, 0.0018), (1, 0.0003), (2, 0.000015),
                                    (3, 0.004), (4, 0.006), (5, 0.004), (6, 0.001)):
                for sign in (-1, 1):
                    with self.subTest(side=side, axis=axis, sign=sign):
                        joints = list(self.seed)
                        joints[axis] = magnitude * sign
                        target = model.pose(side, self.whole, joints)
                        calls = []
                        chosen = model.solve(side, self.whole, target, self.limits, 0.02,
                                             lambda: calls.append(None))
                        self.assertIsNotNone(chosen)
                        reached = model.pose(side, self.whole, chosen)
                        for actual, desired in zip(reached, target):
                            self.assertAlmostEqual(actual, desired, delta=0.00001)
                        self.assertLessEqual(max(map(abs, chosen)), 0.02)
                        self.assertLessEqual(len(calls), 28)
                        if axis in (3, 6):
                            self.assertAlmostEqual(chosen[3], chosen[6], delta=1e-8)

    def test_reversed_feedback_order_and_opposite_arm_have_no_effect(self):
        names = tuple(reversed(WHOLE_BODY_NAMES))
        model = self.load(names)
        states = {name: 0.4 if name.startswith(("head_", "right_arm_")) else 0.0
                  for name in WHOLE_BODY_NAMES}
        states["left_arm_joint2"] = 0.1
        whole = tuple(states[name] for name in names)
        target = model.pose("left_arm", self.whole, (0.001, 0.1) + self.seed[2:])
        untouched = tuple(whole)
        solution = model.solve("left_arm", whole, target, self.limits, 0.02, lambda: None)
        self.assertIsNotNone(solution)
        self.assertAlmostEqual(solution[0], 0.001, delta=0.00001)
        self.assertAlmostEqual(solution[1], 0.1, delta=0.00001)
        self.assertEqual(whole, untouched)

    def test_near_absolute_limit_and_infeasible_cartesian_goal(self):
        model = self.load()
        whole = self.whole[:7] + (0.999,) + self.whole[8:]
        valid = model.pose("left_arm", whole, (0.9998,) + self.seed[1:])
        solved = model.solve("left_arm", whole, valid, self.limits, 0.02, lambda: None)
        self.assertIsNotNone(solved)
        self.assertLessEqual(solved[0], 1.0)
        self.assertAlmostEqual(solved[0], 0.9998, delta=0.00001)
        over = model.pose("left_arm", whole, (1.001,) + self.seed[1:])
        self.assertIsNone(model.solve("left_arm", whole, over, self.limits, 0.02, lambda: None))
        over_step = model.pose("left_arm", whole, (0.97,) + self.seed[1:])
        self.assertIsNone(model.solve("left_arm", whole, over_step, self.limits, 0.02,
                                      lambda: None))

    def test_redundant_wrist_continues_when_one_axis_is_at_its_limit(self):
        model = self.load()
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                seed = self.seed[:3] + (float(sign),) + self.seed[4:]
                whole = (0.5,) + self.whole[1:7] + seed + self.whole[14:]
                request = model.pose("left_arm", whole, seed[:6] + (sign * 0.006,))
                # Both xyzw signs describe the same orientation.
                target = request[:3] + tuple(-value for value in request[3:])
                solution = model.solve("left_arm", whole, target, self.limits, 0.02, lambda: None)
                self.assertIsNotNone(solution)
                self.assertLessEqual(abs(solution[3]), 1.0)
                self.assertAlmostEqual(solution[6], sign * 0.006, delta=0.00005)

    def test_request_below_both_physical_resolutions_has_no_solution(self):
        model = self.load()
        joints = (0.0000005, 0.0, 0.0, math.radians(0.0005), 0.0, 0.0, 0.0)
        target = model.pose("right_arm", self.whole, joints)
        self.assertIsNone(model.solve("right_arm", self.whole, target, self.limits, 0.02,
                                      lambda: None))

    def test_cancellation_during_iteration_is_propagated(self):
        model = self.load()
        target = model.pose("right_arm", self.whole, (0.001,) + self.seed[1:])
        calls = []

        def cancel():
            """Raise the originator's cancellation on the second authorization check."""
            calls.append(None)
            if len(calls) == 2:
                raise RuntimeError("released")

        with self.assertRaisesRegex(RuntimeError, "released"):
            model.solve("right_arm", self.whole, target, self.limits, 0.02, cancel)

    def test_model_and_command_validation(self):
        model = self.load()
        with self.assertRaises(ValueError):
            self.load(WHOLE_BODY_NAMES[:-1])
        malformed = self.robot.find("joint[@name='left_arm_joint1']/axis")
        malformed.set("xyz", "0 0 0")
        with self.assertRaises(ValueError):
            self.load()
        malformed.set("xyz", "1 0 0")
        joint = self.robot.find("joint[@name='left_arm_joint1']")
        ET.SubElement(joint, "mimic", joint="leg_joint1")
        with self.assertRaises(ValueError):
            self.load()
        with self.assertRaises(ValueError):
            model.pose("right_arm", self.whole[:-1], self.seed)
        with self.assertRaises(ValueError):
            model.pose("right_arm", self.whole, (math.nan,) + self.seed[1:])
        target = model.pose("right_arm", self.whole, self.seed)
        with self.assertRaises(ValueError):
            model.solve("right_arm", self.whole, target, self.limits, 0.0201, lambda: None)
        with self.assertRaises(ValueError):
            model.solve("right_arm", self.whole, target[:3] + (0.0,) * 4, self.limits, 0.02,
                        lambda: None)


if __name__ == "__main__":
    unittest.main()
