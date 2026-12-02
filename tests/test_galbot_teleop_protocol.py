"""Validate the wire, source clock, and fail-closed mode/epoch rules."""

from dataclasses import replace
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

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
            replace(quiet, mode=2), replace(quiet, arm=protocol.ARM_NONE),
            replace(quiet, epoch=-1), replace(quiet, body=(0.10, 0, 0, 0)),
            replace(quiet, linear=(0.015, 0.015, 0)),
            replace(quiet, linear=(0.006, 0, 0), precision=True),
            replace(quiet, angular=(0.001, 0, 0)),
            replace(quiet, linear=(0.001, 0, 0), rotation_mode=True),
            replace(quiet, gripper=0.011), replace(quiet, gripper=0.007, precision=True),
            replace(quiet, linear=(0.001, 0, 0), enabled=False),
            replace(quiet, linear=(float("nan"), 0, 0)),
            replace(quiet, angular=(0.06, 0.07, 0), rotation_mode=True),
            protocol.Command(arm=protocol.ARM_LEFT),
        )
        for cmd in cases:
            with self.subTest(command=cmd), self.assertRaises(ValueError):
                protocol.validate(cmd)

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
        rate = (math.nextafter(0.02, 1.0), 0.0, 0.0) if hasattr(math, "nextafter") else (
            0.020000000000000004, 0.0, 0.0)
        cmd = protocol.Command(mode=protocol.MODE_ARM, arm=protocol.ARM_LEFT,
                               enabled=True, linear=rate)
        self.assertLessEqual(math.hypot(*protocol.validate(cmd).linear), 0.02)


if __name__ == "__main__":
    unittest.main()
