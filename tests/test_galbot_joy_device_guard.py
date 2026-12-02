"""用模拟 joydev 事件覆盖未就绪、热插拔和 LB 松键丢失保护。"""

from pathlib import Path
import stat
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import galbot_joy_device_guard as guard  # noqa: E402


def event(kind, index, value):
    """生成一个与 Linux js_event 布局相同的事件。"""
    return guard.EVENT.pack(0, value, kind, index)


def initial_state(lb=0, x=0, y=0):
    """生成两轴、五键的完整初始化事件，其中 LB 与左摇杆可单独设置。"""
    axes = b"".join(event(guard.AXIS | guard.INITIAL, i, v) for i, v in enumerate((x, y)))
    buttons = b"".join(event(guard.BUTTON | guard.INITIAL, i, lb if i == 4 else 0)
                      for i in range(5))
    return axes + buttons


class ReceiverTest(unittest.TestCase):
    """校验设备身份、joydev 初始化和重连前后的门禁边界。"""

    def test_exact_device_path(self):
        """只允许稳定的 by-id event 路径，并推导同接收器的 joydev 路径。"""
        self.assertEqual(guard.joystick_path(guard.BY_ID / "flydigi-event-joystick"),
                         guard.BY_ID / "flydigi-joystick")
        with self.assertRaises(ValueError):
            guard.joystick_path(Path("/dev/input/event5"))

    def test_waits_for_initial_axes_and_buttons(self):
        """无初始帧及不完整的 late 帧均不就绪，保留真实启动时的 LB。"""
        state = guard.JoyState(2, 5)
        self.assertFalse(state.complete)
        frames = initial_state(lb=1, x=-32768, y=32767)
        state.ingest(frames[:-guard.EVENT.size])
        self.assertFalse(state.complete)
        state.ingest(frames[-guard.EVENT.size:])
        self.assertTrue(state.complete)
        self.assertEqual(state.buttons[guard.LB_BUTTON], 1)
        self.assertEqual(state.axes, [1.0, -1.0])

    def test_lb_release_then_press_in_same_batch_requires_neutral(self):
        """即使最新 LB 又是 1，历史松键也清除本轮使能。"""
        state = guard.JoyState(2, 5)
        state.ingest(initial_state(lb=1, x=-10000))
        state.ingest(event(guard.BUTTON, 4, 0) + event(guard.BUTTON, 4, 1))
        self.assertTrue(state.requires_neutral())
        self.assertEqual(state.release_generation, 1)
        state.ingest(event(guard.AXIS, 0, 0))
        self.assertTrue(state.requires_neutral())
        state.ingest(event(guard.BUTTON, 4, 0))
        self.assertFalse(state.requires_neutral())
        self.assertEqual(state.release_generation, 2)

    def test_joydev_overflow_requires_new_connection(self):
        """已连接时再次收到内核 INIT，视为丢过事件，不发布原状态。"""
        state = guard.JoyState(2, 5)
        state.ingest(initial_state(lb=1))
        with self.assertRaisesRegex(RuntimeError, "积压"):
            state.ingest(initial_state())

    def test_disconnect_and_new_device_do_not_inherit_state(self):
        """by-id 丢失及相同设备号新 inode 都关闭当前连接。"""
        metadata = SimpleNamespace(st_mode=stat.S_IFCHR, st_dev=1, st_ino=2, st_rdev=3)
        device = guard.BoundReceiver.__new__(guard.BoundReceiver)
        path = Mock()
        path.stat.side_effect = FileNotFoundError
        device._paths = [path]
        device._identities = [guard.device_identity(metadata)]
        device._poll = SimpleNamespace(poll=lambda _: [])
        with self.assertRaises(FileNotFoundError):
            device.sample()
        path.stat.side_effect = None
        path.stat.return_value = SimpleNamespace(st_mode=stat.S_IFCHR, st_dev=1,
                                                  st_ino=8, st_rdev=3)
        with self.assertRaisesRegex(RuntimeError, "重新枚举"):
            device.sample()
        fresh = guard.JoyState(2, 5)
        self.assertFalse(fresh.complete)

    def test_missing_first_device_can_connect_later(self):
        """启动无设备时留在等待，设备随后可读时返回新连接。"""
        expected = object()
        with guard.ExitStack() as resources:
            with patch.object(guard, "BoundReceiver", side_effect=[FileNotFoundError, expected]):
                self.assertIsNone(guard.open_first_connection("path", "name", resources, 0.12))
                self.assertIs(guard.open_first_connection("path", "name", resources, 0.12),
                              expected)

    def test_late_initial_events_are_sampled_and_timeout_is_finite(self):
        """初始状态可稍后读到，否则五秒门限触发退出。"""
        device = guard.BoundReceiver.__new__(guard.BoundReceiver)
        device._poll = SimpleNamespace(poll=lambda _: [])
        device._paths = device._identities = []
        device._fds = [0, 1]
        device._initialization_deadline = 5.0
        device.state = guard.JoyState(2, 5)
        with patch.object(guard.os, "read", side_effect=BlockingIOError):
            with patch.object(guard.time, "monotonic", return_value=4):
                self.assertIsNone(device.sample())
            with patch.object(guard.time, "monotonic", return_value=5):
                with self.assertRaisesRegex(RuntimeError, "超时"):
                    device.sample()
        with patch.object(guard.os, "read", side_effect=[initial_state(1), BlockingIOError]):
            self.assertEqual(device.sample().buttons[4], 1)


if __name__ == "__main__":
    unittest.main()
