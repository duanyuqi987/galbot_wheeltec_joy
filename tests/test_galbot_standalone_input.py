"""用原始 joydev 按键和轴事件验证独立入口的输入门禁。"""

from pathlib import Path
import math
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from galbot_base_runtime import RuntimeConfig, StandaloneInput
from galbot_joy_device_guard import (
    A_BUTTON, AXIS, B_BUTTON, BUTTON, EVENT, FACE_BUTTONS, HAT_AXES, INITIAL,
    LB_BUTTON, RB_BUTTON, X_BUTTON, Y_BUTTON, JoySnapshot, JoyState,
)
from galbot_teleop_protocol import (
    ARM_LEFT, ARM_NONE, ARM_RIGHT, HEAD_LIMITS, LEAN_LIMIT, LOWER_LEAN_LIMIT, MODE_ARM, MODE_BASE,
    MODE_HEAD, MODE_LEAN, MODE_LEAN_LOWER, validate, verify_order,
)

PATH = "/dev/input/by-id/usb-Flydigi_Dune_Fox-event-joystick"


def raw_event(kind, index, value):
    """按 Linux js_event 二进制格式编码一条设备事件。"""
    return EVENT.pack(0, value, kind, index)


def tap(button):
    """在同一批中按下和放开一个面键。"""
    return raw_event(BUTTON, button, 1) + raw_event(BUTTON, button, 0)


def stick(index, value):
    """将标准左/上正方向换算为 joydev 原始值。"""
    return raw_event(AXIS, index, -32767 * value)


def shoulder(index, pressed):
    """产生肩键事件，释放代次由真实读者状态累加。"""
    return raw_event(BUTTON, index, pressed)


class StandaloneInputTest(unittest.TestCase):
    """通过原始事件、带时间快照和协议验证检查输入到私有命令。"""

    def setUp(self):
        """默认同时启用头部与手臂，并从双肩松开状态开始。"""
        self.configure()

    def configure(self, arm="ik_pvt", head="1", torso="0", *, hat=True, lb=0, rb=0, lean="0",
                  arm_points=False):
        """初始化配置、新接收器以及可控的单调和墙上时钟。"""
        config = RuntimeConfig.from_env({
            "GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_ARM_BACKEND": arm,
            "GALBOT_JOY_HEAD_ENABLED": head, "GALBOT_JOY_TORSO_ENABLED": torso,
            "GALBOT_JOY_LEAN_ENABLED": lean,
        })
        self.runtime_input = StandaloneInput(config, arm_points=arm_points)
        axes = (0, 0, -32767, 0, 0, -32767) + ((0, 0) if hat else ())
        self.raw = JoyState(len(axes), 6, check_hat_at_press=True)
        self.raw.ingest(
            b"".join(raw_event(AXIS | INITIAL, index, value) for index, value in enumerate(axes))
            + b"".join(raw_event(BUTTON | INITIAL, index, value)
                       for index, value in enumerate((0, 0, 0, 0, lb, rb)))
        )
        self.now = 1_000_000_000
        self.wall = 1_700_000_000_000_000_000
        self.previous = None

    def step(self, *events, age=0):
        """输入一批原始事件，推进 50 ms 并验证本次指令的协议与顺序。"""
        self.raw.ingest(b"".join(events))
        self.now += 50_000_000
        self.wall += 50_000_000
        joy = JoySnapshot(
            tuple(self.raw.axes), tuple(self.raw.buttons),
            self.raw.release_generation[LB_BUTTON], self.raw.release_generation[RB_BUTTON],
            tuple(self.raw.press_generation[button] for button in FACE_BUTTONS),
            self.raw.eligible_mask, self.wall - age, self.raw.lb_pressed_with_trigger,
        )
        command, sample = self.runtime_input.consume(joy, self.now, self.wall)
        if sample is not None:
            self.assertEqual(sample, self.now - age)
        validate(command)
        verify_order(self.previous, command)
        self.previous = command
        return command

    def enter_arm(self, selected=X_BUTTON):
        """以真实边沿进入 ARM，并按需在随后一帧选中手臂。"""
        self.step()
        self.step(tap(Y_BUTTON))
        if selected is not None:
            return self.step(tap(selected))
        return self.previous

    def test_face_edges_boot_multiple_late_center_and_repeated_press_are_consumed(self):
        """积压、多键与非中立按下没有动作，更晚的空帧也不能补发。"""
        self.assertEqual(self.step(tap(Y_BUTTON)).mode, MODE_BASE)
        self.assertEqual(self.step(tap(Y_BUTTON), tap(X_BUTTON)).mode, MODE_BASE)
        self.assertEqual(self.step(tap(Y_BUTTON), tap(Y_BUTTON)).mode, MODE_BASE)
        self.assertEqual(self.step(stick(6, 1), tap(Y_BUTTON), stick(6, 0)).mode, MODE_BASE)
        self.assertEqual(self.step(stick(2, -1), tap(Y_BUTTON), stick(2, 1)).mode, MODE_BASE)
        self.assertEqual(self.step(tap(Y_BUTTON), stick(0, 1)).mode, MODE_BASE)
        self.assertEqual(self.step(stick(0, 0)).mode, MODE_BASE)
        armed = self.step(tap(Y_BUTTON))
        self.assertEqual((armed.mode, armed.arm, armed.moving), (MODE_ARM, ARM_NONE, False))
        self.assertFalse(self.step(shoulder(LB_BUTTON, 1), stick(1, 1)).moving)
        self.step(stick(1, 0), shoulder(LB_BUTTON, 0))
        left = self.step(tap(X_BUTTON))
        self.assertEqual((left.arm, left.moving), (ARM_LEFT, False))
        right = self.step(tap(B_BUTTON))
        self.assertEqual((right.arm, right.moving), (ARM_RIGHT, False))
        self.assertGreater(right.epoch, left.epoch)
        self.assertEqual(self.step(tap(B_BUTTON)).arm, ARM_NONE)

    def test_arm_mapping_magnitude_precision_layers_and_gripper(self):
        """位置/姿态层与夹爪按原规范缩放且互斥，层变换保留真零帧。"""
        self.enter_arm()
        moving = self.step(shoulder(LB_BUTTON, 1), stick(0, -1), stick(1, 1),
                           stick(4, 1), stick(2, -1))
        self.assertAlmostEqual(math.hypot(*moving.linear), 0.035)
        self.assertEqual(tuple(math.copysign(1, value) for value in moving.linear), (1, -1, 1))
        self.assertEqual(moving.gripper, 0.02)
        self.assertEqual(moving.body + moving.angular + moving.head, (0,) * 9)
        self.assertEqual(self.step(stick(5, -1)).gripper, 0.0)
        self.assertEqual(self.step(stick(2, 1)).gripper, -0.02)

        boundary = self.step(shoulder(RB_BUTTON, 1))
        self.assertGreater(boundary.epoch, moving.epoch)
        self.assertTrue(boundary.rotation_mode)
        self.assertFalse(boundary.moving)
        self.assertFalse(self.step(stick(0, 0), stick(1, 0), stick(4, 0)).moving)
        self.assertFalse(self.step(stick(5, 1)).moving)
        rotation = self.step(stick(0, 1), stick(1, -1), stick(3, 1))
        self.assertEqual(rotation.linear, (0, 0, 0))
        self.assertAlmostEqual(math.hypot(*rotation.angular), math.radians(7))
        self.assertEqual(tuple(math.copysign(1, value) for value in rotation.angular), (1, -1, 1))

        settled = self.step(shoulder(LB_BUTTON, 0), shoulder(RB_BUTTON, 0),
                            stick(0, 0), stick(1, 0), stick(3, 0))
        fine = self.step(tap(A_BUTTON))
        self.assertTrue(fine.precision)
        self.assertGreater(fine.epoch, settled.epoch)
        moving = self.step(shoulder(LB_BUTTON, 1), stick(1, 1), stick(2, -1))
        self.assertEqual((moving.linear, moving.gripper), ((0.005, 0, 0), 0.005))

    def test_base_lean_exclusive_arming_reversal_and_return_to_body(self):
        """真实 LB 与十字上/下先跨入零帧，夹杂杆量或换向先停。"""
        self.configure(torso="1", lean="1")
        yaw, pitch = HAT_AXES
        self.step()
        edge = self.step(shoulder(LB_BUTTON, 1), stick(pitch, 1))
        self.assertEqual((edge.mode, edge.moving), (MODE_LEAN, False))
        up = self.step()
        self.assertEqual(up.lean, LEAN_LIMIT)
        self.assertEqual(up.body, (0.0,) * 4)
        stopped = self.step(stick(pitch, -1))
        self.assertFalse(stopped.moving)
        self.assertGreater(stopped.epoch, up.epoch)
        self.assertFalse(self.step().moving)
        self.step(shoulder(LB_BUTTON, 0), stick(pitch, 0))
        self.step(shoulder(LB_BUTTON, 1), stick(pitch, -1))
        self.assertEqual(self.step().lean, -LEAN_LIMIT)
        self.assertFalse(self.step(stick(yaw, 1)).moving)
        self.assertFalse(self.step(stick(yaw, 0), stick(pitch, 0), stick(1, 1)).moving)
        self.step(shoulder(LB_BUTTON, 0), stick(1, 0))
        drive = self.step(shoulder(LB_BUTTON, 1), stick(1, 1))
        self.assertEqual(drive.body, (0.35, 0.0, 0.0, 0.0))
        self.step(shoulder(LB_BUTTON, 0), stick(1, 0))
        torso = self.step(shoulder(RB_BUTTON, 1), stick(3, -1), stick(4, 1))
        self.assertEqual(torso.body, (0.0, -0.10, 0.01, 0.0))

    def test_horizontal_lean_uses_left_positive_and_neutral_between_axes(self):
        """原始水平十字键左右符号独立，直接换轴、换向或隐藏松键均撤销。"""
        self.configure(lean="1", arm="disabled", head="0")
        horizontal, vertical = HAT_AXES
        self.step()
        entering = self.step(shoulder(LB_BUTTON, 1), stick(horizontal, 1))
        self.assertEqual((entering.mode, entering.moving), (MODE_LEAN_LOWER, False))
        forward = self.step()
        self.assertEqual((forward.mode, forward.lean), (MODE_LEAN_LOWER, LOWER_LEAN_LIMIT))
        self.assertEqual(self.runtime_input.route[0], MODE_LEAN_LOWER)
        self.assertEqual(forward.speeds[:-1], (0.0,) * 13)

        switched = self.step(stick(horizontal, 0), stick(vertical, 1))
        self.assertEqual((switched.mode, switched.moving), (MODE_BASE, False))
        self.assertGreater(switched.epoch, forward.epoch)
        self.assertFalse(self.step().moving)
        self.step(shoulder(LB_BUTTON, 0), stick(vertical, 0))
        top_zero = self.step(shoulder(LB_BUTTON, 1), stick(vertical, 1))
        self.assertEqual((top_zero.mode, top_zero.moving), (MODE_LEAN, False))
        self.assertEqual(self.step().lean, LEAN_LIMIT)
        self.step(shoulder(LB_BUTTON, 0), stick(vertical, 0))
        rear_zero = self.step(shoulder(LB_BUTTON, 1), stick(horizontal, -1))
        self.assertEqual((rear_zero.mode, rear_zero.moving), (MODE_LEAN_LOWER, False))
        rear = self.step()
        self.assertEqual(rear.lean, -LOWER_LEAN_LIMIT)
        reverse = self.step(stick(horizontal, 1))
        self.assertGreater(reverse.epoch, rear.epoch)
        self.assertFalse(self.step().moving)
        self.step(shoulder(LB_BUTTON, 0), stick(horizontal, 0))
        self.step(shoulder(LB_BUTTON, 1), stick(horizontal, 1))
        self.assertEqual(self.step().lean, LOWER_LEAN_LIMIT)
        hidden = self.step(shoulder(LB_BUTTON, 0), shoulder(LB_BUTTON, 1))
        self.assertEqual((hidden.mode, hidden.moving), (MODE_BASE, False))
        self.assertFalse(self.step().moving)

    def test_diagonal_and_conflicting_horizontal_lean_never_admit_mixed_motion(self):
        """斜向、RB、扳机或摇杆冲突后，只换为干净十字方向不能重用原授权。"""
        horizontal, vertical = HAT_AXES
        for conflict, clear in ((stick(vertical, 1), stick(vertical, 0)),
                                (shoulder(RB_BUTTON, 1), shoulder(RB_BUTTON, 0)),
                                (stick(2, -1), stick(2, 1)),
                                (stick(1, 1), stick(1, 0))):
            with self.subTest(conflict=conflict):
                self.configure(lean="1", torso="1")
                self.step()
                invalid = self.step(shoulder(LB_BUTTON, 1), stick(horizontal, 1), conflict)
                self.assertFalse(invalid.moving)
                self.assertFalse(self.step(clear).moving)
                self.step(shoulder(LB_BUTTON, 0), stick(horizontal, 0))
                self.step(shoulder(LB_BUTTON, 1), stick(horizontal, 1))
                self.assertEqual(self.step().lean, LOWER_LEAN_LIMIT)
                self.assertFalse(self.step(conflict).moving)
                self.assertFalse(self.step(clear).moving)

    def test_lean_requires_fresh_neutral_and_detects_a_hidden_shoulder_release(self):
        """重连预按、短暂松肩后重按或先按斜向均不能重放俯仰。"""
        self.configure(torso="1", lean="1", lb=1)
        horizontal, vertical = HAT_AXES
        self.assertFalse(self.step(stick(vertical, 1)).moving)
        self.assertFalse(self.step().moving)
        self.step(stick(vertical, 0), shoulder(LB_BUTTON, 0))
        self.assertFalse(self.step(shoulder(LB_BUTTON, 1), stick(vertical, 1),
                                   stick(horizontal, 1)).moving)
        self.assertFalse(self.step(stick(horizontal, 0)).moving)
        self.step(stick(vertical, 0), shoulder(LB_BUTTON, 0))
        self.step(stick(vertical, 1), shoulder(LB_BUTTON, 1))
        self.assertEqual(self.step().lean, LEAN_LIMIT)
        self.assertFalse(self.step(shoulder(LB_BUTTON, 0), shoulder(LB_BUTTON, 1)).moving)
        self.assertFalse(self.step().moving)
        self.step(stick(vertical, 0), shoulder(LB_BUTTON, 0))
        self.step(stick(vertical, 1), shoulder(LB_BUTTON, 1))
        self.assertEqual(self.step().lean, LEAN_LIMIT)
        self.assertFalse(self.step(stick(vertical, 0), shoulder(LB_BUTTON, 0)).moving)
        self.assertEqual(self.step(shoulder(RB_BUTTON, 1), stick(4, 1)).body[2], 0.01)

    def test_arm_layout_ignores_lean_chord_and_keeps_grip(self):
        """启用俯仰也不会把 ARM 作用域的十字、肩键和扳机重解释为腿部。"""
        self.configure(torso="1", lean="1")
        self.enter_arm()
        self.step(shoulder(LB_BUTTON, 1))
        command = self.step(stick(HAT_AXES[1], 1), stick(2, -1))
        self.assertEqual((command.mode, command.lean, command.gripper), (MODE_ARM, 0.0, 0.020))

    def test_arm_point_threshold_latches_one_vector_until_observed_center_and_next_tap(self):
        """约40%越阈只取一次真实时间，回中仍保活，下一次重新采方向。"""
        self.configure(arm_points=True)
        self.enter_arm(B_BUTTON)
        below = self.step(shoulder(LB_BUTTON, 1), raw_event(AXIS, 1, -13_000))
        self.assertEqual((below.point_id, below.moving), (0, False))
        age = 19_000_000
        point = self.step(raw_event(AXIS, 1, -13_120), raw_event(AXIS, 0, 7_000), age=age)
        self.assertEqual(point.point_id, self.now - age)
        self.assertGreater(point.linear[0], 0.0)
        self.assertLess(point.linear[1], 0.0)
        hold = self.step(stick(1, -1), stick(0, 1))
        self.assertEqual((hold.point_id, hold.linear), (point.point_id, point.linear))
        for _ in range(5):
            self.assertEqual(self.step().point_id, point.point_id)
        center = self.step(stick(1, 0), stick(0, 0))
        self.assertEqual((center.point_id, center.linear), (point.point_id, point.linear))
        new = self.step(stick(4, -1))
        self.assertEqual(new.point_id, self.now)
        self.assertGreater(new.point_id, point.point_id)
        self.assertEqual(new.linear, (0.0, 0.0, -0.035))

    def test_arm_point_can_switch_layer_with_lb_held_after_centering(self):
        """正常回中后加按或松开 RB 都撤销旧点，并允许同次 LB 下再次点拨。"""
        self.configure(arm_points=True)
        self.enter_arm()
        linear = self.step(shoulder(LB_BUTTON, 1), stick(1, -1))
        self.assertGreater(linear.point_id, 0)
        self.step(stick(1, 0))
        to_rotation = self.step(shoulder(RB_BUTTON, 1))
        self.assertEqual((to_rotation.point_id, to_rotation.moving), (0, False))
        self.assertGreater(to_rotation.epoch, linear.epoch)
        self.assertFalse(self.step().moving)
        angular = self.step(stick(3, 1))
        self.assertGreater(angular.point_id, linear.point_id)
        self.assertGreater(angular.angular[0], 0)
        self.step(stick(3, 0))
        to_translation = self.step(shoulder(RB_BUTTON, 0))
        self.assertEqual((to_translation.point_id, to_translation.moving), (0, False))
        self.assertGreater(to_translation.epoch, angular.epoch)
        self.assertFalse(self.step().moving)
        next_linear = self.step(stick(1, 1))
        self.assertGreater(next_linear.point_id, angular.point_id)
        self.assertGreater(next_linear.linear[0], 0)

    def test_arm_point_layer_conflict_and_hidden_shoulder_release_need_full_neutral(self):
        """零帧不能假装松肩，点按途中换层和采样内松开重按都要物理回中。"""
        self.configure(arm_points=True)
        self.enter_arm()
        self.step(shoulder(LB_BUTTON, 1), shoulder(RB_BUTTON, 1))
        self.assertFalse(self.step().moving)
        rotation = self.step(stick(3, 1))
        self.assertGreater(rotation.point_id, 0)
        self.assertGreater(rotation.angular[0], 0)
        revoked = self.step(shoulder(RB_BUTTON, 0))
        self.assertEqual((revoked.point_id, revoked.moving, revoked.physical_neutral), (0, False, False))
        self.assertGreater(revoked.epoch, rotation.epoch)
        self.step(stick(3, 0))
        self.assertFalse(self.step(stick(1, 1)).moving)
        released = self.step(stick(1, 0), shoulder(LB_BUTTON, 0))
        self.assertTrue(released.physical_neutral)
        recovered = self.step(shoulder(LB_BUTTON, 1), stick(1, 1))
        self.assertGreater(recovered.point_id, rotation.point_id)
        hidden_edge = self.step(shoulder(LB_BUTTON, 0), shoulder(LB_BUTTON, 1))
        self.assertGreater(hidden_edge.epoch, recovered.epoch)
        self.assertEqual(hidden_edge.point_id, 0)
        self.assertFalse(self.step(stick(1, 0)).moving)
        self.assertFalse(self.step(stick(1, -1)).moving)

    def test_point_preserves_gripper_sequences_but_hat_revokes_and_reset_cannot_replay(self):
        """先扣扳机不能点按，先按LB可独立夹爪；帽键与新设备会话清掉旧点。"""
        self.configure(arm_points=True)
        self.enter_arm()
        self.step(stick(2, -1))
        grip_only = self.step(shoulder(LB_BUTTON, 1))
        self.assertEqual((grip_only.point_id, grip_only.gripper), (0, 0.020))
        self.assertFalse(self.step(stick(1, 1)).moving)
        self.step(shoulder(LB_BUTTON, 0), stick(1, 0), stick(2, 1))
        point = self.step(shoulder(LB_BUTTON, 1), stick(1, 1))
        grip = self.step(stick(2, -1))
        self.assertEqual((grip.point_id, grip.gripper), (point.point_id, 0.020))
        both = self.step(stick(5, -1))
        self.assertEqual((both.point_id, both.gripper), (point.point_id, 0.0))
        kick = self.step(stick(HAT_AXES[1], 1))
        self.assertEqual((kick.point_id, kick.moving), (0, False))
        self.assertGreater(kick.epoch, point.epoch)
        self.runtime_input.reset()
        self.assertEqual((self.step().mode, self.previous.point_id), (MODE_BASE, 0))
        self.assertFalse(self.previous.moving)

    def test_arm_normal_rates_scale_proportionally_outside_the_deadzone(self):
        """普通档平移和旋转保持死区外的线性比例，精细旋转仍为 1 度每秒。"""
        self.enter_arm(B_BUTTON)
        self.step(shoulder(LB_BUTTON, 1))
        self.assertFalse(self.step(raw_event(AXIS, 1, -3_000)).moving)
        half = raw_event(AXIS, 1, -16_384)
        scale = (16_384 / 32_767 - 0.12) / (1 - 0.12)
        linear = self.step(half)
        self.assertAlmostEqual(linear.linear[0], 0.035 * scale)
        self.assertEqual(linear.linear[1:], (0.0, 0.0))
        self.assertFalse(self.step(shoulder(RB_BUTTON, 1)).moving)
        self.assertFalse(self.step(stick(1, 0)).moving)
        rotation = self.step(half)
        self.assertAlmostEqual(rotation.angular[1], math.radians(7) * scale)
        self.assertEqual((rotation.angular[0], rotation.angular[2]), (0.0, 0.0))

        self.step(shoulder(LB_BUTTON, 0), shoulder(RB_BUTTON, 0), stick(1, 0))
        self.assertTrue(self.step(tap(A_BUTTON)).precision)
        self.assertFalse(self.step(shoulder(LB_BUTTON, 1), shoulder(RB_BUTTON, 1)).moving)
        self.assertFalse(self.step().moving)
        self.assertAlmostEqual(self.step(stick(1, 1)).angular[1], math.radians(1))

    def test_gripper_trigger_deadzone_proportional_input_and_release(self):
        """LT/RT 按原扳机压力缩放，松 LB 后有压力也不能继续开合。"""
        self.enter_arm(B_BUTTON)
        self.step(shoulder(LB_BUTTON, 1))
        self.assertEqual(self.step(raw_event(AXIS, 2, -31_000)).gripper, 0.0)
        half = (0.5 - 0.05) / 0.95 * 0.020
        opened = self.step(stick(2, 0))
        self.assertEqual(opened.arm, ARM_RIGHT)
        self.assertAlmostEqual(opened.gripper, half)
        self.assertEqual(self.step(stick(5, 0)).gripper, 0.0)
        self.assertAlmostEqual(self.step(stick(2, 1)).gripper, -half)
        released = self.step(shoulder(LB_BUTTON, 0))
        self.assertGreater(released.epoch, opened.epoch)
        self.assertFalse(released.moving)
        self.assertFalse(self.step(shoulder(LB_BUTTON, 1)).moving)

    def test_trigger_first_grip_only_and_switch_trigger_without_releasing_lb(self):
        """复现先扣 LT，再按住 LB，松 LT 后同次持肩改扣 RT 的现场顺序。"""
        self.enter_arm(B_BUTTON)
        self.assertFalse(self.step(stick(2, -1)).moving)
        for _ in range(6):
            self.assertFalse(self.step().moving)
        opened = self.step(shoulder(LB_BUTTON, 1))
        self.assertEqual((opened.arm, opened.gripper), (ARM_RIGHT, 0.020))
        self.assertEqual(opened.linear + opened.angular, (0,) * 6)
        self.assertFalse(self.step(stick(2, 1)).moving)
        closed = self.step(stick(5, -1))
        self.assertEqual((closed.epoch, closed.gripper), (opened.epoch, -0.020))
        self.assertFalse(self.step(stick(2, -1)).moving)
        self.assertEqual(self.step(stick(2, 1)).gripper, -0.020)
        self.assertFalse(self.step(stick(1, 1)).moving)
        self.assertEqual(self.step(stick(1, 0)).gripper, -0.020)

        self.assertFalse(self.step(shoulder(LB_BUTTON, 0)).moving)
        self.assertFalse(self.step(shoulder(LB_BUTTON, 1)).moving)
        self.step(shoulder(LB_BUTTON, 0), stick(5, 1))
        self.assertEqual(self.step(shoulder(LB_BUTTON, 1), stick(1, 1)).linear[0], 0.035)

    def test_centered_held_lb_recovers_only_the_gripper_after_a_preloaded_repress(self):
        """贴合实录末段：带 LT 松/重按 LB 后，保持 LB 回中，再换 RT 合拢。"""
        self.enter_arm(B_BUTTON)
        self.step(stick(2, -1))
        self.assertEqual(self.step(shoulder(LB_BUTTON, 1)).gripper, 0.020)
        self.assertFalse(self.step(shoulder(LB_BUTTON, 0)).moving)
        self.assertFalse(self.step(shoulder(LB_BUTTON, 1)).moving)
        held = self.step(stick(2, 1))
        self.assertFalse(held.moving)
        for _ in range(89):
            self.assertFalse(self.step().moving)
        closed = self.step(stick(5, -1))
        self.assertEqual((closed.epoch, closed.arm, closed.gripper),
                         (held.epoch, ARM_RIGHT, -0.020))
        self.assertEqual(closed.linear + closed.angular, (0,) * 6)
        self.assertFalse(self.step(stick(5, 1), stick(1, 1)).moving)

    def test_trigger_before_lb_in_one_raw_batch_does_not_authorize_tcp(self):
        """同批发生的物理按下顺序仍决定只夹爪授权。"""
        self.enter_arm()
        opened = self.step(stick(2, -1), shoulder(LB_BUTTON, 1))
        self.assertEqual(opened.gripper, 0.020)
        self.assertFalse(self.step(stick(2, 1), stick(1, 1)).moving)

    def test_trigger_first_does_not_retain_grip_permission_through_non_neutral_axes(self):
        """离开摇杆或十字键中立或重连后，不续用此前的夹爪资格。"""
        for axis in (1, HAT_AXES[0]):
            with self.subTest(axis=axis):
                self.configure()
                self.enter_arm()
                self.step(stick(2, -1), stick(axis, 1))
                self.step(stick(axis, 0))
                self.assertFalse(self.step(shoulder(LB_BUTTON, 1)).moving)
                self.runtime_input.reset()
                self.previous = None
                reconnect = self.step()
                self.assertEqual(reconnect.mode, MODE_BASE)
                self.assertFalse(reconnect.moving)

    def test_head_scope_precedence_and_arm_rearm(self):
        """头部没有选臂信息，LB 冲突后必须松双肩回中才重开 ARM。"""
        chosen = self.enter_arm()
        entering = self.step(shoulder(RB_BUTTON, 1))
        self.assertEqual((entering.mode, entering.arm, entering.moving), (MODE_HEAD, ARM_NONE, False))
        self.assertGreater(entering.epoch, chosen.epoch)
        yaw, pitch = HAT_AXES
        head = self.step(stick(yaw, 1), stick(pitch, 1))
        self.assertEqual(head.head, HEAD_LIMITS)
        self.assertEqual(head.speeds[:11], (0,) * 11)
        self.assertEqual(head.lean, 0.0)
        self.assertEqual((head.arm, head.rotation_mode, head.precision), (ARM_NONE, False, False))
        self.assertEqual(self.step(stick(yaw, -1), stick(pitch, -1)).head,
                         tuple(-value for value in HEAD_LIMITS))
        conflict = self.step(shoulder(LB_BUTTON, 1), stick(1, 1))
        self.assertEqual((conflict.mode, conflict.arm, conflict.moving), (MODE_ARM, ARM_LEFT, False))
        self.assertGreater(conflict.epoch, head.epoch)
        self.assertFalse(self.step(shoulder(RB_BUTTON, 0), stick(yaw, 0), stick(pitch, 0)).moving)
        self.assertFalse(self.step(stick(1, 0)).moving)
        self.assertFalse(self.step(stick(1, 1)).moving)
        self.step(shoulder(LB_BUTTON, 0), stick(1, 0))
        self.assertEqual(self.step(shoulder(LB_BUTTON, 1), stick(1, 1)).linear[0], 0.035)

    def test_fast_shoulder_releases_cannot_be_hidden_in_one_raw_read(self):
        """HEAD 和 ARM 在同批释放重按时均结束旧控制代次。"""
        self.enter_arm()
        moving = self.step(shoulder(LB_BUTTON, 1), stick(1, 1))
        release = self.step(shoulder(LB_BUTTON, 0), shoulder(LB_BUTTON, 1))
        self.assertGreater(release.epoch, moving.epoch)
        self.assertFalse(release.moving)
        self.assertFalse(self.step().moving)
        self.step(shoulder(LB_BUTTON, 0), stick(1, 0))
        self.step(shoulder(RB_BUTTON, 1))
        head = self.step(stick(6, 1))
        closed = self.step(shoulder(RB_BUTTON, 0), shoulder(RB_BUTTON, 1))
        self.assertGreater(closed.epoch, head.epoch)
        self.assertEqual((closed.mode, closed.moving), (MODE_ARM, False))
        self.assertEqual((self.step(stick(6, 0)).mode, self.step(stick(6, 1)).moving),
                         (MODE_ARM, False))

    def test_head_only_keeps_base_and_torso_out_of_auxiliary_mode(self):
        """关闭 ARM、打开 HEAD 时只有 HEAD 会出现在可选执行器命令中。"""
        self.configure(arm="disabled", torso="1")
        self.step()
        torso = self.step(shoulder(RB_BUTTON, 1), stick(3, -1), stick(4, 1), stick(6, 1))
        self.assertEqual((torso.mode, torso.body, torso.head), (MODE_BASE, (0, -0.1, 0.01, 0), (0, 0)))
        self.step(shoulder(RB_BUTTON, 0), stick(3, 0), stick(4, 0), stick(6, 0))
        idle = self.step(tap(Y_BUTTON))
        self.assertEqual((idle.mode, idle.moving), (MODE_BASE, False))
        self.assertEqual(self.runtime_input.route[0], MODE_ARM)
        self.assertEqual(self.step(tap(X_BUTTON), tap(A_BUTTON)).arm, ARM_NONE)
        self.assertFalse(self.step(shoulder(LB_BUTTON, 1), stick(1, 1)).moving)
        self.step(shoulder(LB_BUTTON, 0), stick(1, 0))
        refused = self.step(shoulder(RB_BUTTON, 1), stick(6, 1))
        self.assertEqual((refused.mode, refused.moving), (MODE_BASE, False))
        self.assertEqual(self.step(stick(6, 0)).mode, MODE_BASE)
        self.step(shoulder(RB_BUTTON, 0))
        self.assertEqual(self.step(shoulder(RB_BUTTON, 1)).mode, MODE_HEAD)
        self.assertEqual(self.step(stick(7, 1)).head, (0, 0.08))

    def test_arm_only_works_without_hat_and_unavailable_head_never_appears(self):
        """没有十字轴的 ARM 入口仍可运行，RB 单独持按只产生零速。"""
        self.configure(head="0", hat=False)
        self.enter_arm()
        self.assertFalse(self.step(shoulder(RB_BUTTON, 1)).moving)
        self.assertEqual(self.previous.mode, MODE_ARM)
        self.step(shoulder(RB_BUTTON, 0))
        self.assertEqual(self.step(shoulder(LB_BUTTON, 1), stick(1, 1)).linear[0], 0.035)

    def test_stale_frame_rejected_and_reset_never_inherits_optional_scope(self):
        """源时限到期和断开重建后，旧选臂与持键不能自动开动。"""
        self.enter_arm()
        self.step(shoulder(LB_BUTTON, 1), stick(1, 1))
        with self.assertRaisesRegex(RuntimeError, "超时"):
            self.step(age=300_000_000)
        self.runtime_input.reset()
        base = self.step()
        self.assertEqual((base.mode, base.arm, base.moving), (MODE_BASE, ARM_NONE, False))
        self.step(shoulder(LB_BUTTON, 0), stick(1, 0))
        self.assertEqual(self.step(tap(Y_BUTTON)).arm, ARM_NONE)
