"""验证无 ROS 入口的输入门禁、断线重连和底盘白名单。"""

import os
import signal
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import galbot_base_bridge as bridge
import galbot_base_runtime as app
from galbot_base_runtime import BaseOnlySession, BaseOnlyWorker, Runtime, RuntimeConfig
from galbot_joy_device_guard import JoySnapshot
from galbot_teleop_protocol import (
    ARM_LEFT, COMMAND_TIMEOUT_NS, MODE_ARM, MODE_HEAD, MODE_LEAN, MODE_LEAN_LOWER, Command,
    pack, verify_order,
)

PATH = "/dev/input/by-id/usb-Flydigi_Dune_Fox-event-joystick"


class RuntimeTest(unittest.TestCase):
    """以独立时钟、设备和工作进程替身检查正常入口。"""

    def setUp(self):
        """每个用例从未配对、SDK 已就绪且从未发送指令开始。"""
        self.now = 1_000_000_000
        self.wall = 1_700_000_000_000_000_000
        self.input = None
        self.sent = []
        self.messages = []
        self.device_present = False
        self.device_closes = 0
        self.worker_ready = True
        self.configure_runtime()

    def configure_runtime(self, torso_enabled="0"):
        """重建输入门禁，以同一测试设备模拟可选躯干配置。"""
        config = RuntimeConfig.from_env({"GALBOT_JOY_DEVICE_PATH": PATH,
                                         "GALBOT_JOY_TORSO_ENABLED": torso_enabled})
        self.runtime = Runtime(
            config, self, receiver_factory=self.open_receiver, clock=lambda: self.now,
            wall_clock=lambda: self.wall, log=self.messages.append,
        )

    def check(self):
        """模拟 SDK 握手状态，等待期间不能发送或绑定。"""
        return self.worker_ready

    def send(self, command, sample_ns, live):
        """记录完整的父进程 IPC 参数，不启动 SDK。"""
        self.sent.append((command, sample_ns, live))

    def open_receiver(self, _path, _name, resources):
        """设备缺失时失败，绑定时登记退出顺序观察点。"""
        if not self.device_present:
            raise FileNotFoundError()
        resources.callback(self.receiver_closed)
        return self

    def receiver_closed(self):
        """记录设备已经回收，并验证活动速度已经撤销。"""
        self.assertFalse(self.sent[-1][2])
        self.device_closes += 1

    def sample(self):
        """返回事先准备的快照或接收器故障。"""
        if isinstance(self.input, Exception):
            raise self.input
        return self.input

    def tick(self, *, lb=0, generation=0, x=0.0, y=0.0, rb=1, rb_generation=1,
             right_x=-0.8, right_y=0.7, age=0, gap=50_000_000):
        """用固定输入映射推进一帧，其余按钮和轴均为非零干扰值。"""
        self.now += gap
        self.wall += gap
        self.input = JoySnapshot(
            (x, y, 0.9, right_x, right_y, -0.6), (1, 1, 1, 1, lb, rb),
            generation, rb_generation, (1, 1, 1, 1), 15, self.wall - age,
        )
        self.runtime.tick()
        return self.sent[-1]

    def test_no_device_waits_without_authorization(self):
        """SDK 未就绪时无输出，USB 缺失时只传无源时间的取消心跳。"""
        self.worker_ready = False
        self.runtime.tick()
        self.assertEqual(self.sent, [])
        self.worker_ready = True
        for _ in range(50):
            stopped, sample_ns, live = self.tick(gap=250_000_000)
            self.assertEqual((stopped.body, sample_ns, live), ((0, 0, 0, 0), 0, False))

    def test_lb_gate_and_proportional_motion(self):
        """完整中立前禁止持键，之后按原死区比例控制指定两个轴。"""
        self.device_present = True
        self.assertFalse(self.tick(lb=1, x=1.0, y=1.0)[2])
        self.assertFalse(self.tick(y=0.13)[2])
        self.assertTrue(self.tick(x=0.12, y=-0.12)[2])
        moving, sample_ns, live = self.tick(lb=1, x=-0.56, y=0.56)
        self.assertTrue(live)
        self.assertEqual(sample_ns, self.now)
        self.assertAlmostEqual(moving.body[0], 0.175)
        self.assertEqual(moving.body[1:3], (0, 0))
        self.assertAlmostEqual(moving.body[3], -0.10)
        self.assertEqual(self.tick(lb=1, x=1.0, y=-1.0)[0].body, (-0.35, 0, 0, 0.20))

    def test_same_batch_release_never_uses_an_old_neutral(self):
        """最终状态仍持 LB 也必须撤销，直到收到新的真松键和回中。"""
        self.device_present = True
        self.tick()
        moving = self.tick(lb=1, y=1.0)[0]
        stopped, _, live = self.tick(lb=1, generation=1, y=1.0)
        self.assertFalse(live)
        self.assertGreater(stopped.epoch, moving.epoch)
        self.assertFalse(self.tick(lb=1, generation=1)[2])
        self.assertTrue(self.tick(generation=1)[2])
        self.assertEqual(self.tick(lb=1, generation=1, y=1.0)[0].body[0], 0.35)

    def test_enabled_right_stick_requires_own_neutral_and_maps_both_directions(self):
        """右杆与左肩无关，按约定轴号、方向、比例和死区产生两路请求。"""
        self.configure_runtime("1")
        self.device_present = True
        self.assertFalse(self.tick(lb=1, rb=1, right_x=1, right_y=1)[2])
        self.assertFalse(self.tick(lb=1, rb=0, right_x=0.13, right_y=0)[2])
        self.assertTrue(self.tick(lb=1, rb=0, right_x=0.12, right_y=-0.12)[2])
        moving, stamp, live = self.tick(lb=1, x=1, y=1, right_x=0.56, right_y=-0.56)
        self.assertTrue(live)
        self.assertEqual(stamp, self.now)
        self.assertEqual(moving.body[::3], (0.0, 0.0))
        self.assertAlmostEqual(moving.body[1], 0.05)
        self.assertAlmostEqual(moving.body[2], -0.005)
        self.assertEqual(self.tick(right_x=-1, right_y=1)[0].body, (0, -0.1, 0.01, 0))
        self.assertEqual(self.tick(right_x=0.12, right_y=-0.12)[0].body, (0, 0, 0, 0))

    def test_same_batch_shoulder_release_and_repress_do_not_revoke_other_group(self):
        """两肩分别松开再按时，只清除对应组，独立观察松肩归中才能再移动。"""
        self.configure_runtime("1")
        self.device_present = True
        self.tick(rb=0, right_x=0, right_y=0)
        full = self.tick(lb=1, y=1, right_x=1, right_y=1)[0]
        self.assertEqual(full.body, (0.35, 0.10, 0.01, 0))
        right_off, _, live = self.tick(lb=1, y=1, rb_generation=2, right_x=1, right_y=1)
        self.assertTrue(live)
        self.assertGreater(right_off.epoch, full.epoch)
        self.assertEqual(right_off.body, (0.35, 0, 0, 0))
        self.assertEqual(self.tick(lb=1, y=1, rb_generation=2, right_x=0, right_y=0)[0].body,
                         right_off.body)
        self.tick(lb=1, y=1, rb=0, rb_generation=3, right_x=0, right_y=0)
        left_off, _, live = self.tick(lb=1, generation=1, y=1, rb_generation=3,
                                      right_x=1, right_y=1)
        self.assertTrue(live)
        self.assertGreater(left_off.epoch, right_off.epoch)
        self.assertEqual(left_off.body, (0, 0.10, 0.01, 0))
        self.assertEqual(self.tick(generation=2, rb_generation=3, right_x=0, right_y=1)[0].body,
                         (0, 0, 0.01, 0))

    def test_malformed_right_input_cancels_all_and_reconnect_discards_both_gates(self):
        """启用时坏掉的右杆不能沿用旧速度，重连后两组分别等待新中立。"""
        self.configure_runtime("1")
        self.device_present = True
        self.tick(rb=0, right_x=0, right_y=0)
        self.assertEqual(self.tick(lb=1, y=1, right_x=1, right_y=1)[0].body,
                         (0.35, 0.10, 0.01, 0))
        stopped, sample_ns, live = self.tick(lb=1, y=1, right_x=float("nan"))
        self.assertEqual((stopped.body, sample_ns, live), ((0, 0, 0, 0), 0, False))
        self.assertEqual(self.device_closes, 1)
        self.assertFalse(self.tick(lb=1, y=1, right_x=1, right_y=1, gap=app.RETRY_NS)[2])
        self.tick(lb=1, y=1, rb=0, right_x=0, right_y=0)
        self.assertEqual(self.tick(lb=1, y=1, right_x=-1, right_y=-1)[0].body,
                         (0, -0.10, -0.01, 0))

    def test_fault_cancels_before_close_and_reconnect_rearms_from_neutral(self):
        """断线时先送取消并换代，重连的持键状态不得延续运动。"""
        self.device_present = True
        self.tick()
        moving = self.tick(lb=1, y=1.0)[0]
        self.input = OSError("receiver gone")
        self.runtime.tick()
        stopped, sample_ns, live = self.sent[-1]
        self.assertEqual((sample_ns, live), (0, False))
        self.assertGreater(stopped.epoch, moving.epoch)
        self.assertEqual(self.device_closes, 1)
        self.assertFalse(self.tick(lb=1, y=1.0, gap=250_000_000)[2])
        self.assertTrue(self.tick()[2])
        self.assertEqual(self.tick(lb=1, y=-1.0)[0].body[0], -0.35)

    def test_source_age_and_deadline_are_not_refreshed(self):
        """旧快照保留此前消耗的时间，正好 300ms 则立即撤销。"""
        self.device_present = True
        self.tick()
        _, sample_ns, live = self.tick(lb=1, y=1.0, gap=100_000_000, age=80_000_000)
        self.assertTrue(live)
        self.assertEqual(sample_ns, self.now - 80_000_000)
        _, sample_ns, live = self.tick(lb=1, y=1.0, age=300_000_000)
        self.assertEqual((sample_ns, live), (0, False))
        self.assertEqual(self.device_closes, 1)

    def test_duplicate_stamp_never_supplies_new_authorization(self):
        """相同时间戳的矛盾按键状态会撤销输入，不能把旧中立用于启动。"""
        self.device_present = True
        self.tick()
        stopped, sample_ns, live = self.tick(lb=1, y=1.0, age=50_000_000)
        self.assertEqual((stopped.body, sample_ns, live), ((0, 0, 0, 0), 0, False))
        self.assertEqual(self.device_closes, 1)

    def test_shutdown_requested_during_sampling_sends_cancel(self):
        """处理当前快照时收到退出信号，不再向 SDK 转发本次速度。"""
        self.device_present = True
        self.tick()
        self.runtime._shutdown_requested = lambda: True
        stopped, sample_ns, live = self.tick(lb=1, y=1.0)
        self.assertEqual((stopped.body, sample_ns, live), ((0, 0, 0, 0), 0, False))

    def test_config_rejects_missing_by_id_and_unsafe_speeds(self):
        """拒绝易变设备名以及非有限、零和超出白名单的配置。"""
        for values in (
            {}, {"GALBOT_JOY_DEVICE_PATH": "/dev/input/event0"},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_V_LINEAR": "0.36"},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_V_ANGULAR": "nan"},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_V_ANGULAR": "0"},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_TORSO_ENABLED": "yes"},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_TORSO_ENABLED": ""},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_HEAD_ENABLED": "yes"},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_LEAN_ENABLED": "yes"},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_ARM_BACKEND": ""},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_ARM_BACKEND": "mock"},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_TORSO_ENABLED": "1",
             "GALBOT_JOY_V_WAIST": "inf"},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_TORSO_ENABLED": "1",
             "GALBOT_JOY_V_WAIST": "0.201"},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_TORSO_ENABLED": "1",
             "GALBOT_JOY_V_TORSO": "0.021"},
            {"GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_TORSO_ENABLED": "1",
             "GALBOT_JOY_V_TORSO": "-0.01"},
        ):
            with self.subTest(values=values), self.assertRaises(ValueError):
                RuntimeConfig.from_env(values)

        config = RuntimeConfig.from_env({"GALBOT_JOY_DEVICE_PATH": PATH})
        self.assertFalse(config.torso_enabled)
        self.assertFalse(config.head_enabled)
        self.assertFalse(config.lean_enabled)
        self.assertEqual(config.arm_backend, "disabled")
        self.assertEqual((config.waist_limit, config.height_limit), (0.10, 0.01))
        self.assertEqual(config, RuntimeConfig.from_env({
            "GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_V_WAIST": "unused",
        }))

    def test_sdk_session_rejects_other_motion_even_if_packet_was_valid(self):
        """协议合法的腰部、升降、手臂和夹爪消息仍无法通过底盘入口。"""
        session = BaseOnlySession(lambda: self.fail("unexpected SDK"))
        for command in (
            Command(1, enabled=True, body=(0.1, 0.1, 0, 0)),
            Command(1, enabled=True, body=(0.1, 0, 0.01, 0)),
            Command(1, MODE_ARM, ARM_LEFT, True, linear=(0.01, 0, 0)),
            Command(1, MODE_ARM, ARM_LEFT, True, gripper=0.020),
            Command(1, MODE_HEAD, enabled=True, head=(0.1, 0)),
            Command(1, MODE_LEAN, enabled=True, lean=0.04),
            Command(1, MODE_LEAN_LOWER, enabled=True, lean=0.02),
        ):
            with self.subTest(command=command), self.assertRaises(ValueError):
                session.apply(command, self.now)

    def test_lean_routes_select_only_the_correct_joint_and_check_live_lease(self):
        """两个路由只共用安全回调，第二关节参数限于新路由，过期/排队撤销均不下发。"""
        session = BaseOnlySession(lambda: self.fail("unexpected SDK"), lean_enabled=True,
                                  clock=lambda: self.now)
        session._arms = Mock()
        session._torso = Mock()
        pending = Mock()
        outputs = []

        def check_motion(rate, verify_current, **kwargs):
            """模拟已验证 SDK 目标的最终发送关卡，并记录具体路由。"""
            remaining = verify_current()
            outputs.append((rate, kwargs, remaining))

        session._torso.lean.side_effect = check_motion
        upper = Command(1, MODE_LEAN, enabled=True, lean=-0.04)
        lower = Command(2, MODE_LEAN_LOWER, enabled=True, lean=0.02)
        self.assertTrue(session.apply(upper, self.now, pending))
        self.assertTrue(session.apply(lower, self.now - 50_000_000, pending))
        self.assertEqual(outputs, [(-0.04, {}, 0.3), (0.02, {"lower": True}, 0.25)])
        self.assertEqual(session.accepted_scoped, lower)
        self.assertEqual(pending.call_count, 2)
        self.assertIn("腿部第二关节俯仰", app.dry_motion(lower))

        with self.assertRaisesRegex(RuntimeError, "超时"):
            session.apply(lower, self.now - COMMAND_TIMEOUT_NS, pending)
        pending.side_effect = bridge.ScopedCommandInterrupted()
        with self.assertRaises(bridge.ScopedCommandInterrupted):
            session.apply(lower, self.now, pending)
        self.assertEqual(len(outputs), 2)

    def _raw_body_source(self):
        """通过真实 joydev 事件推进 BASE 的双肩和右杆授权。"""
        from galbot_joy_device_guard import (
            AXIS, BUTTON, FACE_BUTTONS, INITIAL, LB_BUTTON, RB_BUTTON, JoyState,
        )
        from test_galbot_standalone_input import raw_event

        state = JoyState(8, 6, check_hat_at_press=True)
        axes = (0, 0, -32767, 0, 0, -32767, 0, 0)
        state.ingest(b"".join(raw_event(AXIS | INITIAL, index, value)
                              for index, value in enumerate(axes)) +
                     b"".join(raw_event(BUTTON | INITIAL, index, 0) for index in range(6)))
        source = app.StandaloneInput(RuntimeConfig.from_env({
            "GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_TORSO_ENABLED": "1",
            "GALBOT_JOY_LEAN_ENABLED": "1",
        }))

        def frame(*events):
            """以实际输入解码并保留采样时效，交给 SDK 桥接层。"""
            state.ingest(b"".join(events))
            self.now += 50_000_000
            self.wall += 50_000_000
            joy = JoySnapshot(tuple(state.axes), tuple(state.buttons),
                              state.release_generation[LB_BUTTON], state.release_generation[RB_BUTTON],
                              tuple(state.press_generation[button] for button in FACE_BUTTONS),
                              state.eligible_mask, self.wall, state.lb_pressed_with_trigger)
            return source.consume(joy, self.now, self.wall)

        return frame

    def test_height_recovery_is_enabled_only_for_independent_torso_with_lean(self):
        """仅同时启用原生升降和俯仰的独立入口能读取自动回正配置。"""
        for torso, lean in ((False, False), (False, True), (True, False), (True, True)):
            with self.subTest(torso=torso, lean=lean), patch.object(app, "TorsoController") as factory:
                session = BaseOnlySession(lambda: None, torso_enabled=torso, lean_enabled=lean)
                session._torso_factory(None, None)
                factory.assert_called_once_with(None, None, native_height=torso, lean_enabled=lean,
                                                auto_height_recovery=torso and lean)

    def test_raw_height_recovery_stops_the_base_until_normal_height_control_resumes(self):
        """真实双肩同时请求，回正或等待期间底盘静止，完成后保留原升降方向。"""
        from galbot_joy_device_guard import LB_BUTTON, RB_BUTTON
        from test_galbot_base_bridge import FakeConnection, FakeRobot
        from test_galbot_standalone_input import shoulder, stick

        robot = FakeRobot()
        session = BaseOnlySession(robot.sdk, clock=lambda: self.now,
                                  torso_enabled=True, lean_enabled=True)
        session._robot, session._sdk = robot, robot.sdk()
        session._torso = Mock()
        frame = self._raw_body_source()
        frame()
        simulated_recovery = iter((True, True, False))
        connection = FakeConnection([])
        ready = self.now

        def move(height, waist, verify_current, *, before_switch):
            """模拟一个回正段、等待交接和原生升降，回正首段前停底盘。"""
            verify_current()
            if not height:
                return None
            self.assertEqual(height, 0.01)
            self.assertEqual(waist, 0.10)
            recovering = next(simulated_recovery)
            if recovering:
                before_switch()
                verify_current()
            return recovering

        session._torso.move.side_effect = move
        base, stamp = frame(shoulder(LB_BUTTON, 1), stick(1, 1))
        self.assertEqual(session.apply_buffered_body(connection, base, stamp, ready, []), ())
        active, stamp = frame(shoulder(RB_BUTTON, 1), stick(3, 1), stick(4, 1))
        self.assertEqual(active.body, (0.35, 0.10, 0.01, 0.0))
        self.assertEqual(session.apply_buffered_body(connection, active, stamp, ready, []), ())
        waiting, stamp = frame()
        self.assertEqual(session.apply_buffered_body(connection, waiting, stamp, ready, []), ())
        self.assertEqual([op for op, *_ in robot.calls], ["velocity", "stop"])
        aligned, stamp = frame()
        self.assertEqual(session.apply_buffered_body(connection, aligned, stamp, ready, []), ())
        self.assertEqual([op for op, *_ in robot.calls], ["velocity", "stop", "velocity"])
        self.assertEqual(session.height_recovery_rate, 0.0)

    def test_height_recovery_obeys_pending_raw_release_center_reversal_and_disconnect(self):
        """原回调优先锁存撤销并停止高度，两侧仍获授权的独立操作按旧语义处理。"""
        from galbot_joy_device_guard import LB_BUTTON, RB_BUTTON
        from test_galbot_base_bridge import FakeRobot, QueuedConnection
        from test_galbot_standalone_input import shoulder, stick

        for reason in ("release-repress", "center", "reversal", "cancel", "disconnect"):
            with self.subTest(reason=reason):
                robot = FakeRobot()
                session = BaseOnlySession(robot.sdk, clock=lambda: self.now,
                                          torso_enabled=True, lean_enabled=True)
                session._robot, session._sdk = robot, robot.sdk()
                session._torso = Mock()
                connection = QueuedConnection([])
                frame = self._raw_body_source()
                _, ready = frame()
                command, sent = frame(shoulder(LB_BUTTON, 1), stick(1, 1),
                                      shoulder(RB_BUTTON, 1), stick(4, 1))
                if reason == "release-repress":
                    stopped, stamp = frame(shoulder(RB_BUTTON, 0), shoulder(RB_BUTTON, 1))
                    self.assertGreater(stopped.epoch, command.epoch)
                    self.assertEqual(stopped.body, (0.35, 0, 0, 0))
                    rebound, new_stamp = frame()
                    self.assertEqual(rebound.body[2], 0.0)
                    queue = (pack(stamp, stopped), pack(new_stamp, rebound))
                elif reason in ("reversal", "center"):
                    changed, stamp = frame(stick(4, -1 if reason == "reversal" else 0))
                    rebound, new_stamp = frame(stick(4, 1))
                    queue = (pack(stamp, changed), pack(new_stamp, rebound))
                elif reason == "cancel":
                    queue = (pack(0, command.stopped(), False),)
                else:
                    queue = (b"",)

                wrote = Mock()

                def move(height, waist, verify_current, *, before_switch):
                    """把新数据放进 SDK 读回期间的真实协议队列后尝试发布。"""
                    connection.pending.extend(queue)
                    verify_current()
                    before_switch()
                    wrote(height)
                    return True

                session._torso.move.side_effect = move
                buffered = []
                blocked = session.apply_buffered_body(connection, command, sent, ready, buffered)
                self.assertEqual(tuple(buffered), queue)
                expected = {0, 1, 2, 3} if reason in ("cancel", "disconnect") else {2}
                self.assertEqual(blocked, expected)
                session._torso.stop.assert_called_with(height=True, waist=1 in expected)
                wrote.assert_not_called()
                self.assertEqual(robot.calls, [])

    def test_late_left_release_keeps_the_first_recovery_write_visible_to_outer_drain(self):
        """首次 PVT 已发送但后验仅见左肩松开，外层仍需监视有效的右侧高度授权。"""
        from galbot_joy_device_guard import LB_BUTTON, RB_BUTTON
        from test_galbot_base_bridge import FakeRobot, QueuedConnection
        from test_galbot_standalone_input import shoulder, stick

        robot = FakeRobot()
        session = BaseOnlySession(robot.sdk, clock=lambda: self.now,
                                  torso_enabled=True, lean_enabled=True)
        session._robot, session._sdk = robot, robot.sdk()
        session._torso = Mock(height_recovery_active=False)
        connection = QueuedConnection([])
        frame = self._raw_body_source()
        _, ready = frame()
        command, stamp = frame(shoulder(LB_BUTTON, 1), stick(1, 1),
                               shoulder(RB_BUTTON, 1), stick(4, 1))

        def move(height, waist, verify_current, *, before_switch):
            """模拟局部 PVT 已接管，后验读到左侧真实松键而右侧仍有效。"""
            verify_current()
            before_switch()
            session._torso.height_recovery_active = True
            later, later_stamp = frame(shoulder(LB_BUTTON, 0), stick(1, 0))
            connection.pending.append(pack(later_stamp, later))
            verify_current()

        session._torso.move.side_effect = move
        blocked = session.apply_buffered_body(connection, command, stamp, ready, [])
        self.assertEqual(blocked, {0})
        session._torso.stop.assert_called_with(height=False, waist=False)
        self.assertEqual(session.height_recovery_rate, 0.01)

    def test_raw_recovery_reversal_is_latched_before_outer_drain_can_restore_it(self):
        """回正已活动时同批反向再拨回，先停高度且保留合法的底盘请求。"""
        from galbot_joy_device_guard import LB_BUTTON, RB_BUTTON
        from test_galbot_base_bridge import FakeRobot, QueuedConnection
        from test_galbot_standalone_input import shoulder, stick

        for recovering in (False, True):
            with self.subTest(recovering=recovering):
                robot = FakeRobot()
                session = BaseOnlySession(robot.sdk, clock=lambda: self.now,
                                          torso_enabled=True, lean_enabled=True)
                session._robot, session._sdk = robot, robot.sdk()
                session._torso = Mock()
                session.connect = Mock()
                heights = []
                frame = self._raw_body_source()

                def move(height, waist, verify_current, *, before_switch):
                    """模拟现有 PVT 回正或普通腿高路径，保留真实排队回调。"""
                    verify_current()
                    heights.append(height)
                    if recovering and height:
                        before_switch()
                        return True
                    return None

                def packet(*events):
                    """在桥接侧使用与生产相同的真实来源包。"""
                    cmd, stamp = frame(*events)
                    return pack(stamp, cmd)

                def packets():
                    """比较物理左肩释放和同批右杆反向证据。"""
                    yield packet()
                    yield packet(shoulder(LB_BUTTON, 1), stick(1, 1),
                                 shoulder(RB_BUTTON, 1), stick(4, 1))
                    yield packet(shoulder(LB_BUTTON, 0), stick(1, 0))
                    self.assertEqual(heights, [0.01, 0.01])
                    reversed_frame = packet(shoulder(LB_BUTTON, 1), stick(1, 1), stick(4, -1))
                    connection.pending.append(packet(stick(4, 1)))
                    yield reversed_frame
                    self.assertEqual(heights[-1], 0.0 if recovering else 0.01)
                    if recovering:
                        session._torso.stop.assert_called_with(height=True, waist=True)
                        self.assertEqual(session.height_recovery_rate, 0.0)
                        self.assertEqual(robot.calls, [("velocity", [0.35, 0, 0], [0, 0, 0.0], 0.0)])
                    yield packet()
                    self.assertEqual(heights[-1], 0.01)
                    yield b""

                session._torso.move.side_effect = move
                connection = QueuedConnection(packets())
                bridge.serve_sdk(connection, session, lambda: self.now,
                                 apply_body=session.apply_buffered_body)
                self.assertEqual(session.height_recovery_rate, 0.0)

    def test_sdk_worker_path_and_backend_are_forced(self):
        """子进程必须执行当前底盘字节码，且不可继承打开双臂的设置。"""
        entry = Path("galbot_base_runtime.pyc").resolve()
        with patch.object(bridge, "sdk_environment", return_value={
            "GALBOT_JOY_ARM_BACKEND": "ik_pvt", "GALBOT_JOY_HEAD_ENABLED": "1",
            "GALBOT_JOY_LEAN_ENABLED": "1",
        }), patch.object(bridge.SdkWorker, "_start") as start:
            worker = BaseOnlyWorker(worker_path=entry)
        start.assert_called_once()
        self.assertEqual(worker._worker_path, entry)
        self.assertEqual(worker._env["GALBOT_JOY_ARM_BACKEND"], "disabled")
        self.assertEqual(worker._env["GALBOT_JOY_HEAD_ENABLED"], "0")
        self.assertEqual(worker._env["GALBOT_JOY_LEAN_ENABLED"], "0")
        self.assertEqual(worker._close_timeout, 3.0)

    def test_sdk_child_enables_only_the_requested_groups(self):
        """头部、手臂、躯干和俯仰开关通过同一子进程环境独立传入。"""
        with patch.object(bridge, "sdk_environment", return_value={}), \
                patch.object(bridge.SdkWorker, "_start"):
            worker = BaseOnlyWorker(head_enabled=True, torso_enabled=True, lean_enabled=True)
        self.assertEqual(worker._env, {
            "GALBOT_JOY_ARM_BACKEND": "disabled", "GALBOT_JOY_HEAD_ENABLED": "1",
            "GALBOT_JOY_TORSO_ENABLED": "1", "GALBOT_JOY_LEAN_ENABLED": "1",
        })
        self.assertEqual(worker._close_timeout, 15.0)

    def test_sdk_optional_actions_forward_check_to_parent_and_skip_body(self):
        """即使启用原生躯干，ARM 与 HEAD 仍使用自身的队列撤销回调。"""
        arm = Command(1, MODE_ARM, ARM_LEFT, True, gripper=0.020)
        head = Command(2, MODE_HEAD, enabled=True, head=(0.12, -0.08))

        def check_pending():
            """代表子进程队列确认点，未执行真实 SDK。"""
            return None

        for arm_backend, head_enabled, allowed, denied in (
            ("ik_pvt", False, arm, head), ("disabled", True, head, arm),
        ):
            with self.subTest(arm=arm_backend, head=head_enabled), \
                    patch.object(bridge.SdkSession, "apply", return_value=True) as parent:
                session = BaseOnlySession(
                    lambda: self.fail("unexpected SDK"), torso_enabled=True,
                    arm_backend=arm_backend, head_enabled=head_enabled,
                )
                self.assertTrue(session.apply(allowed, self.now, check_pending))
                parent.assert_called_once_with(allowed, self.now, check_pending)
                with self.assertRaises(ValueError):
                    session.apply(denied, self.now, check_pending)

    def test_dry_run_main_does_not_open_sdk_or_take_live_lock(self):
        """正常的干运行 CLI 只创建不含 SDK 的入口，并能响应停止。"""
        handlers = {}
        with patch.dict(os.environ, {
            "GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_ARM_BACKEND": "ik_pvt",
            "GALBOT_JOY_HEAD_ENABLED": "1",
        }), \
                patch.object(app.signal, "signal", side_effect=handlers.__setitem__), \
                patch.object(app.time, "sleep", side_effect=lambda _: handlers[signal.SIGINT](0, None)), \
                patch.object(app, "Runtime") as runtime, patch.object(app, "lock_control") as lock, \
                patch.object(app, "BaseOnlyWorker") as sdk_worker:
            self.assertEqual(app.main(["--dry-run"]), 0)
        self.assertIsNone(runtime.call_args.args[1])
        runtime.return_value.tick.assert_called_once()
        runtime.return_value.close.assert_called_once()
        lock.assert_not_called()
        sdk_worker.assert_not_called()

    def test_dry_run_logs_both_sticks_without_sdk(self):
        """干运行展示实际映射的四路速度及退出后的零输出。"""
        self.configure_runtime("1")
        self.runtime._worker = None
        self.device_present = True
        self.runtime.tick()
        for lb, rb, axes in ((0, 0, (0, 0, 0, 0, 0)), (1, 1, (1, 1, 0, -1, 1))):
            self.wall += 50_000_000
            self.now += 50_000_000
            self.input = JoySnapshot(axes, (0, 0, 0, 0, lb, rb), 0, 0, (), 0, self.wall)
            self.runtime.tick()
        self.assertIn("前后 0.350 m/s，转向 0.200 rad/s，升降 0.010 m/s，腰部 -0.100 rad/s",
                      self.messages[-1])
        self.runtime._cancel()
        self.assertIn("升降 0.000 m/s，腰部 0.000 rad/s", self.messages[-1])
        self.assertFalse(self.sent)

    def test_head_cancel_keeps_scope_and_dry_run_logs_head_rates(self):
        """头部关闭路径保持合法路由，干运行同时展现模式、速率及停止。"""
        config = RuntimeConfig.from_env({"GALBOT_JOY_DEVICE_PATH": PATH,
                                         "GALBOT_JOY_HEAD_ENABLED": "1"})
        runtime = Runtime(config, self, receiver_factory=self.open_receiver,
                          clock=lambda: self.now, wall_clock=lambda: self.wall,
                          log=self.messages.append)
        self.device_present = True
        for y_generation, rb, hat in ((0, 0, (0, 0)), (1, 0, (0, 0)),
                                      (1, 1, (0, 0)), (1, 1, (1, -1))):
            self.wall += 50_000_000
            self.now += 50_000_000
            self.input = JoySnapshot((0, 0, 1, 0, 0, 1, *hat), (0, 0, 0, 0, 0, rb),
                                     0, 0, (0, 0, 0, y_generation), 8 if y_generation else 0,
                                     self.wall)
            runtime.tick()
        active, _, live = self.sent[-1]
        self.assertTrue(live)
        self.assertEqual((active.mode, active.head), (MODE_HEAD, (0.12, -0.08)))
        self.assertTrue(any("模式为头部，" in line for line in self.messages))
        runtime.close()
        stopped, sample_ns, live = self.sent[-1]
        verify_order(active, stopped)
        self.assertEqual((stopped.mode, stopped.moving, sample_ns, live), (MODE_HEAD, False, 0, False))
        runtime._worker = None
        runtime._send(active, self.now)
        self.assertEqual(self.messages[-1], "干运行 头部偏航 0.120 rad/s，俯仰 -0.080 rad/s")
        runtime._cancel()
        self.assertEqual(self.messages[-1], "干运行 头部偏航 0.000 rad/s，俯仰 0.000 rad/s")
