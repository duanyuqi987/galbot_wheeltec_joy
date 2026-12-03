"""验证无 ROS 入口的输入门禁、断线重连和底盘白名单。"""

import os
import signal
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import galbot_base_bridge as bridge
import galbot_base_runtime as app
from galbot_base_runtime import BaseOnlySession, BaseOnlyWorker, Runtime, RuntimeConfig
from galbot_joy_device_guard import JoySnapshot
from galbot_teleop_protocol import ARM_LEFT, MODE_ARM, Command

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
        config = RuntimeConfig.from_env({"GALBOT_JOY_DEVICE_PATH": PATH})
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

    def tick(self, *, lb=0, generation=0, x=0.0, y=0.0, age=0, gap=50_000_000):
        """用固定输入映射推进一帧，其余按钮和轴均为非零干扰值。"""
        self.now += gap
        self.wall += gap
        self.input = JoySnapshot(
            (x, y, 0.9, -0.8, 0.7, -0.6), (1, 1, 1, 1, lb, 1),
            generation, 1, (1, 1, 1, 1), 15, self.wall - age,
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
        ):
            with self.subTest(values=values), self.assertRaises(ValueError):
                RuntimeConfig.from_env(values)

    def test_sdk_session_rejects_other_motion_even_if_packet_was_valid(self):
        """协议合法的腰部、升降、手臂和夹爪消息仍无法通过底盘入口。"""
        session = BaseOnlySession(lambda: self.fail("unexpected SDK"))
        for command in (
            Command(1, enabled=True, body=(0.1, 0.1, 0, 0)),
            Command(1, enabled=True, body=(0.1, 0, 0.01, 0)),
            Command(1, MODE_ARM, ARM_LEFT, True, linear=(0.01, 0, 0)),
            Command(1, MODE_ARM, ARM_LEFT, True, gripper=0.01),
        ):
            with self.subTest(command=command), self.assertRaises(ValueError):
                session.apply(command, self.now)

    def test_sdk_worker_path_and_backend_are_forced(self):
        """子进程必须执行当前底盘字节码，且不可继承打开双臂的设置。"""
        entry = Path("galbot_base_runtime.pyc").resolve()
        with patch.object(bridge, "sdk_environment", return_value={
            "GALBOT_JOY_ARM_BACKEND": "ik_pvt",
        }), patch.object(bridge.SdkWorker, "_start") as start:
            worker = BaseOnlyWorker(worker_path=entry)
        start.assert_called_once()
        self.assertEqual(worker._worker_path, entry)
        self.assertEqual(worker._env["GALBOT_JOY_ARM_BACKEND"], "disabled")

    def test_dry_run_main_does_not_open_sdk_or_take_live_lock(self):
        """正常的干运行 CLI 只创建不含 SDK 的入口，并能响应停止。"""
        handlers = {}
        with patch.dict(os.environ, {"GALBOT_JOY_DEVICE_PATH": PATH}), \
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
