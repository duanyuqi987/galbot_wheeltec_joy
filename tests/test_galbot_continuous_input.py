"""从原始手柄事件和运行入口验证连续速度配置。"""

from dataclasses import replace
import math
import os
from pathlib import Path
import runpy
import signal
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import continuous_control as continuous
import galbot_arm_control as arm
import galbot_base_runtime as runtime
import galbot_joy_device_guard as device
import galbot_teleop_protocol as protocol
from test_galbot_standalone_input import PATH, raw_event, shoulder, stick, tap


class InputTrace:
    """模拟真实 joydev 顺序和源时间，保持原输入门禁。"""

    def __init__(self):
        """提供全中立的设备初始事件，等待第一份快照。"""
        self.now = 1_000_000_000
        self.state = device.JoyState(8, 6, check_hat_at_press=True)
        axes = (0, 0, -32767, 0, 0, -32767, 0, 0)
        self.state.ingest(
            b"".join(raw_event(device.AXIS | device.INITIAL, index, value)
                     for index, value in enumerate(axes)) +
            b"".join(raw_event(device.BUTTON | device.INITIAL, index, 0) for index in range(6))
        )
        config = runtime.RuntimeConfig.from_env({
            "GALBOT_JOY_DEVICE_PATH": PATH, "GALBOT_JOY_ARM_BACKEND": "ik_pvt",
            "GALBOT_JOY_TORSO_ENABLED": "1", "GALBOT_JOY_HEAD_ENABLED": "1",
            "GALBOT_JOY_LEAN_ENABLED": "1",
        })
        self.input = continuous.ContinuousInput(config)

    def frame(self, *events, period=20_000_000):
        """推进入口的原始轴/按键、代次和源时间，再检查实际协议形状。"""
        self.state.ingest(b"".join(events))
        self.now += period
        state = self.state
        self.snapshot = device.JoySnapshot(
            tuple(state.axes), tuple(state.buttons), state.release_generation[device.LB_BUTTON],
            state.release_generation[device.RB_BUTTON],
            tuple(state.press_generation[button] for button in device.FACE_BUTTONS),
            state.eligible_mask, self.now, state.lb_pressed_with_trigger,
        )
        cmd, stamp = self.input.consume(self.snapshot, self.now, self.now)
        protocol.unpack(protocol.pack(stamp or 0, cmd, stamp is not None))
        return cmd

    def select(self, button=device.X_BUTTON, *, fine=False):
        """经真实中立面键切换模式和选臂，可单独切精细档。"""
        self.frame()
        self.frame(tap(device.Y_BUTTON))
        self.frame(tap(button))
        if fine:
            self.frame(tap(device.A_BUTTON))


class ContinuousInputTest(unittest.TestCase):
    """覆盖现场连续输入边界及同一父子入口配置。"""

    def test_both_arms_sustain_all_translation_directions_without_point_ids(self):
        """两臂六向全行程连续速度都可达到 30 mm/s，不引入其他执行器。"""
        for button, side in ((device.X_BUTTON, protocol.ARM_LEFT), (device.B_BUTTON, protocol.ARM_RIGHT)):
            for source_axis, target_axis in ((1, 0), (0, 1), (4, 2)):
                for sign in (-1, 1):
                    with self.subTest(side=side, axis=source_axis, sign=sign):
                        rig = InputTrace()
                        rig.select(button)
                        ramp = [rig.frame(shoulder(device.LB_BUTTON, 1), stick(source_axis, sign))]
                        ramp.extend(rig.frame() for _ in range(8))
                        self.assertAlmostEqual(ramp[-1].linear[target_axis], sign * 0.030)
                        self.assertTrue(all(abs(cmd.linear[target_axis]) <= 0.030 and
                                            cmd.arm == side and not cmd.point_id and
                                            not any((*cmd.body, *cmd.angular)) for cmd in ramp))

    def test_center_has_finite_decay_but_physical_release_erases_history(self):
        """持 LB 回中渐停，同采样内松肩重按则立即终止并要求新授权。"""
        rig = InputTrace()
        rig.select()
        rig.frame(shoulder(device.LB_BUTTON, 1), stick(1, 1))
        for _ in range(8):
            rig.frame()
        speeds = [rig.frame(stick(1, 0)).linear[0]]
        speeds.extend(rig.frame().linear[0] for _ in range(6))
        self.assertGreater(speeds[0], 0.0)
        self.assertTrue(all(b <= a for a, b in zip(speeds, speeds[1:])))
        self.assertEqual(speeds[-1], 0.0)
        self.assertGreater(rig.frame(stick(1, 1)).linear[0], 0.0)
        released = rig.frame(shoulder(device.LB_BUTTON, 0), shoulder(device.LB_BUTTON, 1))
        self.assertFalse(released.moving)
        self.assertFalse(rig.frame().moving)
        rig.frame(shoulder(device.LB_BUTTON, 0), stick(1, 0))
        self.assertGreater(rig.frame(shoulder(device.LB_BUTTON, 1), stick(1, 1)).linear[0], 0.0)
        rig.input.reset()
        self.assertFalse(rig.frame().moving)
        self.assertEqual(rig.input.route[0], protocol.MODE_BASE)

    def test_identical_sample_does_not_advance_or_extend_fir_and_changed_timestamp_fails(self):
        """相同戳仅允许完全相同的快照复用，维持原 300 ms 时效。"""
        rig = InputTrace()
        rig.select()
        first = rig.frame(shoulder(device.LB_BUTTON, 1), stick(1, 1))
        snapshot = rig.snapshot
        for age in (10_000_000, 30_000_000):
            same, stamp = rig.input.consume(snapshot, rig.now + age, rig.now + age)
            self.assertEqual((same, stamp), (first, rig.now))
        following = rig.frame()
        self.assertAlmostEqual(following.linear[0], 0.030 * 4.0 / 27.0)
        changed = rig.snapshot._replace(buttons=(0, 0, 0, 0, 0, 0))
        with self.assertRaisesRegex(RuntimeError, "同戳"):
            rig.input.consume(changed, rig.now, rig.now)
        self.assertEqual(rig.input._filter_scope, None)
        rig = InputTrace()
        rig.select()
        rig.frame(shoulder(device.LB_BUTTON, 1), stick(1, 1))
        stale = rig.now + protocol.COMMAND_TIMEOUT_NS
        with self.assertRaisesRegex(RuntimeError, "过期"):
            rig.input.consume(rig.snapshot, stale, stale)
        self.assertIsNone(rig.input._filter_scope)

    def test_fine_proportions_and_rotation_remain_separate(self):
        """精细仅限 5 mm/s 和 1°/s，普通姿态保持 7°/s。"""
        for fine, x_limit, yaw_limit in ((False, 0.030, 7), (True, 0.005, 1)):
            with self.subTest(fine=fine):
                rig = InputTrace()
                rig.select(fine=fine)
                rig.frame(shoulder(device.LB_BUTTON, 1), stick(1, 1))
                for _ in range(8):
                    last = rig.frame()
                self.assertAlmostEqual(last.linear[0], x_limit)
                mixed = rig.frame(stick(1, 0), shoulder(device.RB_BUTTON, 1))
                self.assertFalse(mixed.moving)
                rig.frame()
                rig.frame(stick(0, 1))
                for _ in range(8):
                    last = rig.frame()
                self.assertEqual(last.linear, protocol.ZERO3)
                self.assertAlmostEqual(last.angular[2], math.radians(yaw_limit))

    def test_base_and_trigger_first_grip_are_not_filtered_as_arm_motion(self):
        """底盘、腰、升降及扳机先按保持已有比例与授权。"""
        rig = InputTrace()
        rig.frame()
        moving = rig.frame(shoulder(device.LB_BUTTON, 1), shoulder(device.RB_BUTTON, 1),
                           stick(1, 1), stick(3, -1), stick(4, 1))
        self.assertEqual(moving.body, (0.35, -0.10, 0.01, 0.0))
        rig = InputTrace()
        rig.select()
        rig.frame(stick(2, -1))
        gripped = rig.frame(shoulder(device.LB_BUTTON, 1))
        self.assertEqual((gripped.gripper, gripped.linear, gripped.point_id), (0.020, protocol.ZERO3, 0))
        self.assertFalse(rig.frame(stick(1, 1)).moving)

    def test_gapped_source_restarts_filter_and_filter_rejects_bad_values(self):
        """缺样不延用旧趋势，非有限输入不能保留上一次滤波。"""
        rig = InputTrace()
        rig.select()
        rig.frame(shoulder(device.LB_BUTTON, 1), stick(1, 1))
        for _ in range(8):
            rig.frame()
        restarted = rig.frame(period=100_000_000)
        self.assertAlmostEqual(restarted.linear[0], 0.030 / 27)
        fir = continuous.VelocityFilter()
        for _ in range(8):
            self.assertLessEqual(fir.update((0.030, 0, 0, 0, 0, 0))[0], 0.030)
        with self.assertRaises(ValueError):
            fir.update((float("nan"),) * 6)
        self.assertEqual(fir.update((0, 0, 0, 0, 0, 0)), (0.0,) * 6)

    def test_parent_and_child_use_same_run_path_and_explicit_profile(self):
        """SDK 继承套接字复用同一发布脚本，原直接入口仍使用旧工厂。"""
        path = Path("run.pyc")
        handlers = {}
        with patch.dict(os.environ, {"GALBOT_JOY_DEVICE_PATH": PATH}), patch.object(
                runtime.signal, "signal", side_effect=handlers.__setitem__), patch.object(
                runtime, "lock_control") as lock, patch.object(runtime, "BaseOnlyWorker") as worker, \
                patch.object(runtime, "Runtime") as client, patch.object(runtime, "journal"), \
                patch.object(runtime.time, "sleep",
                             side_effect=lambda *_: handlers[signal.SIGINT](None, None)):
            self.assertEqual(continuous.main([], worker_path=path), 0)
            lock.assert_called_once()
            self.assertEqual(worker.call_args.kwargs["worker_path"], path)
            self.assertIs(client.call_args.kwargs["input_factory"], continuous.ContinuousInput)
            self.assertEqual(client.call_args.kwargs["poll_timeout_ms"], 10)
            self.assertEqual(client.call_args.kwargs["arm_tick_seconds"], 0.02)
        with patch.object(runtime, "run_sdk_worker") as child:
            self.assertEqual(continuous.main(["--sdk-worker", "11"], worker_path=path), 0)
            child.assert_called_once_with(11, arm_factory=continuous._arm_controller)
            child.reset_mock()
            self.assertEqual(runtime.main(["--sdk-worker", "12"]), 0)
            child.assert_called_once_with(12, arm_factory=arm.ArmController)

    def test_run_py_dry_run_without_hardware_or_ros(self):
        """真实发布入口可启动待命、按原周期取消，并且不申请控制锁或加载 SDK。"""
        module_path = Path(continuous.__file__)
        path = module_path.with_name("run" + module_path.suffix)
        handlers = {}
        logs = []

        def end_tick(interval):
            """完成初始待命帧后用等价 SIGINT 结束本地干运行。"""
            self.assertEqual(interval, 0.05)
            handlers[signal.SIGINT](None, None)

        with patch.dict(os.environ, {"GALBOT_JOY_DEVICE_PATH": PATH}), patch.object(
                sys, "argv", [str(path), "--dry-run"]), patch.object(
                runtime.signal, "signal", side_effect=handlers.__setitem__), patch.object(
                runtime, "BoundReceiver", side_effect=FileNotFoundError()) as receiver, \
                patch.object(runtime, "lock_control") as lock, patch.object(
                runtime, "BaseOnlyWorker") as worker, patch.object(
                runtime, "journal", side_effect=logs.append), patch.object(
                runtime.time, "sleep", side_effect=end_tick):
            with self.assertRaises(SystemExit) as exit_status:
                runpy.run_path(str(path), run_name="__main__")
        self.assertEqual(exit_status.exception.code, 0)
        lock.assert_not_called()
        worker.assert_not_called()
        self.assertEqual(receiver.call_args.kwargs["poll_timeout_ms"], 10)
        self.assertIn(continuous.STARTUP_MESSAGE, logs)
        self.assertTrue(any("等待指定飞智接收器" in line for line in logs))
        self.assertTrue(any("干运行 底盘前后 0.000" in line for line in logs))

    def test_explicit_rolling_factory_updates_precision_and_pose_rate(self):
        """工厂只在显式的连续入口设置 SDK 节拍与实例监测。"""
        backend = Mock()
        backend.ready.return_value = True
        factory = Mock(return_value=backend)
        now = [100_000_000]
        clock = lambda: now[0]
        with patch.dict(sys.modules, {"rolling_control": SimpleNamespace(RollingBackend=factory)}), \
                patch.dict(os.environ, {"GALBOT_JOY_ARM_BACKEND": "ik_pvt"}), \
                patch.object(arm, "_load_calibrated_model", return_value=object()):
            controller = continuous._arm_controller(None, None, clock, clock)
        self.assertIsInstance(factory.call_args.kwargs["telemetry"], continuous.Telemetry)
        cmd = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                               precision=True, linear=(0.005, 0.0, 0.0))
        controller.drive(cmd, lambda: None)
        now[0] += 19_000_000
        controller.drive(cmd, lambda: None)
        self.assertEqual(backend.send_pose.call_count, 1)
        now[0] += 1_000_000
        controller.drive(replace(cmd, precision=False), lambda: None)
        self.assertEqual(backend.send_pose.call_count, 2)
        self.assertEqual([call.args for call in backend.set_precision.call_args_list], [(True,), (False,)])


if __name__ == "__main__":
    unittest.main()
