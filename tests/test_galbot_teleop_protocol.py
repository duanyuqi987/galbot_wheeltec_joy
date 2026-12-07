"""Validate the wire, source clock, and fail-closed mode/epoch rules."""

from dataclasses import replace
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import galbot_base_bridge as bridge  # noqa: E402
import galbot_teleop_protocol as protocol  # noqa: E402


class ProtocolTest(unittest.TestCase):
    """Exercise authorization, batching, wire isolation, and timestamp rollover."""

    def test_roundtrips_selected_arm_and_layer_over_wire(self):
        """Every control field and the unchanged sample time cross IPC."""
        cmd = protocol.Command(24, protocol.MODE_ARM, protocol.ARM_RIGHT, True, True, True,
                               angular=(0.001, -0.002, 0.003), gripper=-0.005)
        self.assertEqual(protocol.unpack(protocol.pack(1_000, cmd)), (1_000, cmd, True))

    def test_rejects_bad_combinations_and_limits(self):
        """A malformed selection, vector, layer, or disabled request cannot move."""
        quiet = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True)
        cases = (
            replace(quiet, mode=3), replace(quiet, arm=protocol.ARM_NONE),
            replace(quiet, epoch=-1), replace(quiet, body=(0.10, 0, 0, 0)),
            replace(quiet, linear=(0.025, 0.025, 0)),
            replace(quiet, linear=(0.035001, 0, 0)),
            replace(quiet, linear=(0.006, 0, 0), precision=True),
            replace(quiet, angular=(0.001, 0, 0)),
            replace(quiet, linear=(0.001, 0, 0), rotation_mode=True),
            replace(quiet, gripper=0.020001), replace(quiet, gripper=0.007, precision=True),
            replace(quiet, linear=(0.001, 0, 0), enabled=False),
            replace(quiet, linear=(float("nan"), 0, 0)),
            replace(quiet, angular=(0.09, 0.10, 0), rotation_mode=True),
            replace(quiet, angular=(math.radians(7.001), 0, 0), rotation_mode=True),
            replace(quiet, angular=(math.radians(1.001), 0, 0), rotation_mode=True,
                    precision=True),
            protocol.Command(arm=protocol.ARM_LEFT),
        )
        for cmd in cases:
            with self.subTest(command=cmd), self.assertRaises(ValueError):
                protocol.validate(cmd)

    def test_standalone_accepts_fast_gripper_but_ros_ingress_rejects_it(self):
        """Standalone grip reaches 0.020 m/s, while the ROS cap remains 0.010 m/s."""
        vector = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        for arm, sign in ((protocol.ARM_LEFT, 1), (protocol.ARM_RIGHT, -1)):
            cmd = protocol.Command(2, protocol.MODE_ARM, arm, True, gripper=sign * 0.020)
            packet = protocol.pack(123, cmd)
            self.assertEqual(protocol.unpack(packet), (123, cmd, True))

            msg = SimpleNamespace(epoch=2, mode=protocol.MODE_ARM, arm=arm, enabled=True,
                                  rotation_mode=False, precision=False,
                                  base_linear=0, waist_rate=0, torso_rate=0, base_yaw=0,
                                  arm_velocity=SimpleNamespace(linear=vector, angular=vector),
                                  gripper_rate=sign * 0.010)
            self.assertEqual(protocol.from_ros(msg).gripper, sign * 0.010)
            msg.gripper_rate = sign * 0.011
            with self.assertRaisesRegex(ValueError, "夹爪速度"):
                protocol.from_ros(msg)
            with patch.object(bridge, "queued_packets", return_value=[]), \
                    self.assertRaisesRegex(ValueError, "夹爪速度"):
                bridge.newest_command(None, packet, 100,
                                      validate_command=protocol.validate_ros_source)
            with self.assertRaisesRegex(ValueError, "夹爪速度"):
                protocol.unpack(protocol.pack(123, replace(cmd, precision=True)))

    def test_native_arm_caps_do_not_relax_ros_velocity_authorization(self):
        """Faster TCP requests are native-only, including verification in the legacy worker."""
        zero = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        for channel, native_cap, ros_cap, fine_cap in (
                ("linear", 0.035, 0.020, 0.005),
                ("angular", math.radians(7), math.radians(5), math.radians(1))):
            with self.subTest(channel=channel):
                msg = SimpleNamespace(epoch=2, mode=protocol.MODE_ARM, arm=protocol.ARM_RIGHT,
                                      enabled=True, rotation_mode=channel == "angular",
                                      precision=False, base_linear=0, waist_rate=0, torso_rate=0,
                                      base_yaw=0, gripper_rate=0,
                                      arm_velocity=SimpleNamespace(linear=zero, angular=zero))
                setattr(msg.arm_velocity, channel, SimpleNamespace(x=ros_cap, y=0.0, z=0.0))
                legacy = protocol.from_ros(msg)
                self.assertEqual(getattr(legacy, channel)[0], ros_cap)
                self.assertEqual(protocol.validate_ros_source(legacy), legacy)
                for speed in (ros_cap * 1.01, native_cap, -native_cap):
                    native = replace(legacy, **{channel: (speed, 0.0, 0.0)})
                    packet = protocol.pack(123, native)
                    self.assertEqual(protocol.unpack(packet), (123, native, True))
                    setattr(msg.arm_velocity, channel, SimpleNamespace(x=speed, y=0.0, z=0.0))
                    with self.assertRaisesRegex(ValueError, "手臂速度"):
                        protocol.from_ros(msg)
                    with patch.object(bridge, "queued_packets", return_value=[]), \
                            self.assertRaisesRegex(ValueError, "手臂速度"):
                        bridge.newest_command(None, packet, 100,
                                              validate_command=protocol.validate_ros_source)
                msg.precision = True
                setattr(msg.arm_velocity, channel, SimpleNamespace(x=fine_cap, y=0.0, z=0.0))
                fine = protocol.from_ros(msg)
                self.assertEqual(protocol.unpack(protocol.pack(123, fine)), (123, fine, True))

    def test_cancellation_wire_rejects_source_time_or_motion(self):
        """Cancel-only heartbeat cannot smuggle a source timestamp or a nonzero request."""
        cmd = protocol.Command(enabled=True, body=(0.35, 0, 0, 0))
        with self.assertRaises(ValueError):
            protocol.unpack(protocol.pack(0, cmd, False))
        with self.assertRaises(ValueError):
            protocol.unpack(protocol.pack(12, cmd.stopped(), False))
        with self.assertRaises(ValueError):
            protocol.unpack(protocol.pack(0, replace(cmd, body=protocol.ZERO4), False))
        self.assertEqual(protocol.unpack(protocol.pack(0, cmd.stopped(), False)),
                         (0, cmd.stopped(), False))

    def test_point_wire_is_frozen_to_a_live_selected_arm_direction_and_original_edge(self):
        """Only native enabled directions retain a positive timestamp id across fresh samples."""
        point = protocol.Command(3, protocol.MODE_ARM, protocol.ARM_RIGHT, True,
                                 linear=(0.01, -0.02, 0), point_id=100)
        self.assertEqual(protocol.unpack(protocol.pack(150, point)), (150, point, True))
        self.assertEqual(point.stopped().point_id, 0)
        self.assertEqual(point.with_speeds((0.0,) * 14).point_id, 0)
        with self.assertRaises(ValueError):
            protocol.unpack(protocol.pack(99, point))
        with self.assertRaises(ValueError):
            protocol.unpack(protocol.pack(150, point, False))
        for bad in (replace(point, enabled=False), replace(point, arm=protocol.ARM_NONE),
                    replace(point, mode=protocol.MODE_BASE), replace(point, linear=(0, 0, 0)),
                    replace(point, point_id=True), replace(point, point_id=-1)):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                protocol.validate(bad)
        with self.assertRaises(ValueError):
            protocol.validate_ros_source(point)
        with self.assertRaises(ValueError):
            protocol.validate(point, legacy_ros=True)
        for bad in (replace(point, point_id=99), replace(point, linear=(-0.01, 0, 0))):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                protocol.verify_order(point, bad)

    def test_packet_batch_treats_different_points_as_atomic_and_latches_the_tool_cancel(self):
        """Direction changes between identifiers do not revoke pose or splice their vectors."""
        first = protocol.Command(2, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                 linear=(0.01, 0.0, 0.0), gripper=0.01, point_id=100)
        newest = replace(first, linear=(0.0, -0.02, 0.01), gripper=-0.01, point_id=110)
        batch = protocol.PacketBatch(first, first)
        batch.add(100, first, True)
        batch.add(110, newest, True)
        batch.add(120, newest, True)
        self.assertFalse(batch.scope_revoked)
        self.assertTrue(batch.tool_revoked)
        self.assertEqual(batch.result()[1], replace(newest, gripper=0.0))
        release = replace(first.stopped(), epoch=3)
        rebound = replace(newest, epoch=3, point_id=140)
        batch.add(130, release, True)
        batch.add(140, rebound, True)
        self.assertTrue(batch.scope_revoked)
        self.assertEqual((batch.result()[1].point_id, batch.result()[1].linear),
                         (0, protocol.ZERO3))

    def test_physical_neutral_is_exclusive_to_live_standalone_arm_zero(self):
        """Forged physical release cannot enter ROS, cancel-only, or moving packets."""
        neutral = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, physical_neutral=True)
        self.assertEqual(protocol.unpack(protocol.pack(123, neutral)), (123, neutral, True))
        self.assertFalse(neutral.stopped().physical_neutral)
        for cmd, live in ((neutral, False), (replace(neutral, enabled=True), True),
                          (replace(neutral, mode=protocol.MODE_BASE, arm=protocol.ARM_NONE), True)):
            with self.subTest(command=cmd, live=live), self.assertRaises(ValueError):
                protocol.unpack(protocol.pack(123 if live else 0, cmd, live))
        with self.assertRaises(ValueError):
            protocol.validate_ros_source(neutral)

    def test_duplicate_stamp_never_renews_sample(self):
        """Compute remaining age from the first read of the original Joy sample."""
        clock = bridge.SourceClock()
        stamp = SimpleNamespace(sec=30, nanosec=0)
        wall = 30_000_000_000
        steady = 3_000_000_000
        self.assertEqual(clock.sample(stamp, steady, wall + 200_000_000), 2_800_000_000)
        self.assertEqual(clock.sample(stamp, steady + 90_000_000, wall + 289_000_000),
                         2_800_000_000)
        self.assertIsNone(clock.sample(stamp, steady + 100_000_000, wall + 299_000_000))
        self.assertIsNone(clock.sample(SimpleNamespace(sec=0, nanosec=0), steady, wall))

    def test_epoch_gate_requires_real_zero_and_keeps_same_base_route(self):
        """BASE channel releases can be independent, ARM boundaries must take a fresh zero."""
        cmd = protocol.Command()
        gate = protocol.CommandGate()
        self.assertFalse(gate.observe(cmd))
        self.assertFalse(gate.allow(False))
        self.assertTrue(gate.allow(True))
        self.assertFalse(gate.observe(replace(cmd, epoch=3)))
        self.assertTrue(gate.allow(False))
        arm = protocol.Command(4, protocol.MODE_ARM, protocol.ARM_LEFT)
        self.assertTrue(gate.observe(arm))
        self.assertFalse(gate.allow(False))
        self.assertTrue(gate.allow(True))
        with self.assertRaises(ValueError):
            gate.observe(replace(arm, arm=protocol.ARM_RIGHT))
        with self.assertRaises(ValueError):
            gate.observe(replace(arm, epoch=3))

    def test_batch_retains_transient_arm_barrier_and_no_synthetic_zero_evidence(self):
        """Intermediate arm selection is observed even if the latest packet is BASE."""
        cmd = protocol.Command(enabled=True, body=(0.35, 0, 0, 0))
        batch = protocol.PacketBatch()
        batch.add(100, cmd, True)
        batch.add(101, protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT), True)
        batch.add(102, replace(cmd, epoch=2), True)
        _, latest, zero_ns, live, crossed = batch.result()
        self.assertTrue(latest.moving)
        self.assertIsNone(zero_ns)
        self.assertTrue(live)
        self.assertTrue(crossed)

        batch = protocol.PacketBatch()
        batch.add(120, cmd, True)
        batch.add(121, replace(cmd, body=(0, 0, 0, 0.20)), True)
        _, latest, zero_ns, live, _ = batch.result()
        self.assertFalse(latest.moving)
        self.assertIsNone(zero_ns)
        self.assertTrue(live)

    def test_cancel_in_batch_ignores_following_motion_and_rearm_until_fresh_input(self):
        """A cancellation takes precedence in its own epoch, even if a fresh zero follows."""
        cmd = protocol.Command(5, protocol.MODE_ARM, protocol.ARM_RIGHT)
        batch = protocol.PacketBatch()
        batch.add(0, cmd, False)
        batch.add(12, cmd, True)
        latest = replace(cmd, enabled=True, linear=(0.01, 0, 0))
        batch.add(13, latest, True)
        self.assertEqual(batch.result(), (0, cmd, None, False, False))

    def test_cancel_survives_a_queued_base_epoch_change(self):
        """An input fault in a drained batch cannot be overwritten by newer BASE motion."""
        cancel = protocol.Command(10)
        batch = protocol.PacketBatch()
        batch.add(0, cancel, False)
        moving = protocol.Command(11, enabled=True, body=(0.20, 0, 0, 0))
        batch.add(100, moving, True)
        self.assertEqual(batch.result(), (0, moving.stopped(), None, False, False))

    def test_lean_is_a_native_only_exclusive_scope_with_latched_stop(self):
        """Lean fields cannot accompany another route or cross the old ROS worker."""
        lean = protocol.Command(2, protocol.MODE_LEAN, enabled=True, lean=protocol.LEAN_LIMIT)
        self.assertEqual(protocol.unpack(protocol.pack(123, lean)), (123, lean, True))
        for invalid in (replace(lean, lean=protocol.LEAN_LIMIT + 1e-4),
                        replace(lean, body=(0.01, 0, 0, 0)), replace(lean, arm=protocol.ARM_LEFT),
                        replace(lean, mode=protocol.MODE_BASE), replace(lean, head=(0.01, 0)),
                        replace(lean, enabled=False), replace(lean, lean=float("nan"))):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                protocol.unpack(protocol.pack(123, invalid))
        with self.assertRaises(ValueError):
            protocol.validate_ros_source(lean)
        batch = protocol.PacketBatch(lean, lean)
        batch.add(124, lean.stopped(), True)
        batch.add(125, lean, True)
        self.assertTrue(batch.scope_revoked)
        self.assertFalse(batch.result()[1].moving)

    def test_lower_lean_is_an_exclusive_versioned_route_with_its_own_limit(self):
        """Check both signs, enforce the smaller limit, and keep legacy routes disabled."""
        lower_mode = protocol.MODE_LEAN_LOWER
        lower_limit = protocol.LOWER_LEAN_LIMIT
        self.assertEqual(lower_mode, 4)
        self.assertEqual(protocol.LEAN_LIMITS, {protocol.MODE_LEAN: 0.04, lower_mode: 0.02})
        self.assertEqual(protocol.SDK_READY, b"galbot-teleop-ready/arms-head-lean-6")
        self.assertEqual(protocol.PACKET.format, "!QQ7B14dQ")
        for rate in (lower_limit, -lower_limit):
            command = protocol.Command(2, lower_mode, enabled=True, lean=rate)
            wire = protocol.pack(300, command)
            self.assertEqual(protocol.unpack(wire), (300, command, True))
            with self.assertRaises(ValueError):
                protocol.validate(command, legacy_ros=True)
            with self.assertRaises(ValueError):
                protocol.validate_ros_source(command)
            with self.assertRaises(ValueError):
                bridge.SdkSession(lambda: None).validate_command(command)
            for invalid in (replace(command, lean=rate * 1.01),
                            replace(command, mode=protocol.MODE_BASE),
                            replace(command, body=(0.05, 0, 0, 0)),
                            replace(command, gripper=0.01), replace(command, head=(0.01, 0)),
                            replace(command, arm=protocol.ARM_LEFT),
                            replace(command, precision=True), replace(command, enabled=False)):
                with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                    protocol.unpack(protocol.pack(300, invalid))
        upper = replace(command, mode=protocol.MODE_LEAN)
        gate = protocol.CommandGate()
        gate.observe(upper)
        gate.allow(True)
        moved = replace(command, epoch=3)
        self.assertTrue(gate.observe(moved))
        self.assertFalse(gate.allow(False))
        batch = protocol.PacketBatch(upper, upper)
        batch.add(301, moved.stopped(), True)
        batch.add(302, moved, True)
        self.assertTrue(batch.scope_revoked)
        self.assertEqual(batch.result()[1:3], (replace(moved, lean=0.0), 301))

    def test_head_wire_isolated_and_old_packets_rejected(self):
        """HEAD appends two bounded axes to the existing shape with a new handshake."""
        head = protocol.Command(12, protocol.MODE_HEAD, enabled=True, head=(0.12, -0.08))
        self.assertEqual(protocol.PACKET.format, "!QQ7B14dQ")
        self.assertNotEqual(protocol.SDK_READY, b"galbot-teleop-ready/arms-1")
        self.assertEqual(protocol.unpack(protocol.pack(100, head)), (100, head, True))
        self.assertEqual(head.stopped().head, (0.0, 0.0))
        for old_size in (8, 9, 17, 33):
            with self.subTest(removed=old_size), self.assertRaises(struct.error):
                protocol.unpack(protocol.pack(100, head)[:-old_size])
        invalid = (
            replace(head, arm=protocol.ARM_LEFT), replace(head, rotation_mode=True),
            replace(head, precision=True), replace(head, body=(0.01, 0, 0, 0)),
            replace(head, linear=(0.01, 0, 0)), replace(head, angular=(0.01, 0, 0)),
            replace(head, gripper=0.01), replace(head, enabled=False),
            replace(head, head=(0.12001, 0)), replace(head, head=(0, -0.08001)),
            replace(head, head=(float("nan"), 0)), replace(head, head=(0,)),
            replace(head, mode=protocol.MODE_BASE),
            replace(head, mode=protocol.MODE_ARM, arm=protocol.ARM_LEFT),
        )
        for cmd in invalid:
            with self.subTest(cmd=cmd), self.assertRaises(ValueError):
                protocol.validate(cmd)

    def test_ros_wire_has_two_modes_and_no_head_channels(self):
        """Accept the original message without a head field and reject a forged HEAD mode."""
        vector = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        msg = SimpleNamespace(epoch=2, mode=protocol.MODE_BASE, arm=protocol.ARM_NONE,
                              enabled=True, rotation_mode=False, precision=False,
                              base_linear=0.20, waist_rate=0.0, torso_rate=0.0, base_yaw=0.0,
                              arm_velocity=SimpleNamespace(linear=vector, angular=vector),
                              gripper_rate=0.0)
        self.assertEqual(protocol.from_ros(msg).head, (0.0, 0.0))
        for mode in (protocol.MODE_HEAD, protocol.MODE_LEAN, protocol.MODE_LEAN_LOWER):
            msg.mode = mode
            with self.subTest(mode=mode), self.assertRaises(ValueError):
                protocol.from_ros(msg)

    def test_head_epochs_and_queued_reversal_revoke_earlier_motion(self):
        """A transient opposite direction is remembered and only real zero rearms the new epoch."""
        head = protocol.Command(1, protocol.MODE_HEAD, enabled=True, head=(0.12, 0.08))
        batch = protocol.PacketBatch(head, head)
        batch.add(100, replace(head, head=(-0.12, 0.08)), True)
        batch.add(101, head, True)
        self.assertTrue(batch.scope_revoked)
        self.assertIsNone(batch.result()[2])
        gate = protocol.CommandGate()
        gate.observe(protocol.Command())
        gate.allow(True)
        self.assertTrue(gate.observe(head))
        self.assertFalse(gate.allow(False))
        self.assertTrue(gate.allow(True))
        self.assertTrue(gate.observe(replace(head, epoch=2)))
        self.assertFalse(gate.allow(False))

    def test_ros_arm_precision_edge_preserves_its_legacy_epoch(self):
        """The ROS C++ producer toggles precision at neutral without increasing the epoch."""
        vector = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        msg = SimpleNamespace(epoch=1, mode=protocol.MODE_ARM, arm=protocol.ARM_RIGHT,
                              enabled=False, rotation_mode=False, precision=False,
                              base_linear=0.0, waist_rate=0.0, torso_rate=0.0, base_yaw=0.0,
                              arm_velocity=SimpleNamespace(linear=vector, angular=vector),
                              gripper_rate=0.0)
        normal = protocol.from_ros(msg)
        msg.precision = True
        fine = protocol.from_ros(msg)
        protocol.verify_order(normal, fine)
        self.assertEqual(fine.epoch, normal.epoch)
        self.assertTrue(fine.precision)

    def test_partial_base_stop_survives_epoch_while_other_axis_continues(self):
        """A BASE shoulder edge preserves an earlier waist stop without stopping height."""
        before = protocol.Command(10, enabled=True, body=(0.2, 0, 0.01, 0))
        newer = replace(before, epoch=11, body=(0, 0.10, 0.01, 0))
        batch = protocol.PacketBatch()
        batch.add(100, before, True)
        batch.add(101, newer, True)
        self.assertEqual(batch.result(), (101, replace(newer, body=(0, 0, 0.01, 0)),
                                          None, True, False))

    def test_previous_batch_epoch_is_enforced_before_coalescing(self):
        """A newer packet cannot hide rollback relative to an already processed batch."""
        batch = protocol.PacketBatch(protocol.Command(5))
        with self.assertRaisesRegex(ValueError, "epoch"):
            batch.add(100, protocol.Command(4), True)

    def test_hard_caps_remain_hard_when_source_rounds_over_boundary(self):
        """A representational overshoot is projected back, never passed to the SDK."""
        for channel, legacy, limit in (
                ("linear", False, 0.035), ("linear", True, 0.02),
                ("angular", False, math.radians(7)), ("angular", True, math.radians(5))):
            with self.subTest(channel=channel, legacy=legacy):
                rate = (limit * (1.0 + 4e-16), 0.0, 0.0)
                cmd = protocol.Command(mode=protocol.MODE_ARM, arm=protocol.ARM_LEFT,
                                       enabled=True, rotation_mode=channel == "angular",
                                       **{channel: rate})
                if legacy:
                    xyz = lambda vector: SimpleNamespace(x=vector[0], y=vector[1], z=vector[2])
                    data = SimpleNamespace(epoch=0, mode=cmd.mode, arm=cmd.arm, enabled=True,
                                           rotation_mode=cmd.rotation_mode, precision=False,
                                           base_linear=0, waist_rate=0, torso_rate=0, base_yaw=0,
                                           gripper_rate=0, arm_velocity=SimpleNamespace(
                                               linear=xyz(cmd.linear), angular=xyz(cmd.angular)))
                    bounded = protocol.from_ros(data)
                    self.assertEqual(protocol.validate_ros_source(bounded), bounded)
                else:
                    bounded = protocol.unpack(protocol.pack(123, cmd))[1]
                self.assertLessEqual(math.hypot(*getattr(bounded, channel)), limit)


if __name__ == "__main__":
    unittest.main()
