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
    verify_order,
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
