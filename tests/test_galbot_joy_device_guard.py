"""用模拟 joydev 事件覆盖未就绪、热插拔和 LB/RB 松键丢失保护。"""

import os
from pathlib import Path
from queue import Empty, Queue
import stat
import sys
import time
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import galbot_joy_device_guard as guard  # noqa: E402


def event(kind, index, value):
    """生成一个与 Linux js_event 布局相同的事件。"""
    return guard.EVENT.pack(0, value, kind, index)


def initial_state(lb=0, x=0, y=0, rb=0, right_x=0, right_y=0):
    """生成两组摇杆与肩键的完整初始化帧。"""
    axes = b"".join(event(guard.AXIS | guard.INITIAL, i, v)
                    for i, v in enumerate((x, y, -32767, right_x, right_y, -32767)))
    buttons = b"".join(event(guard.BUTTON | guard.INITIAL, i, v)
                       for i, v in enumerate((0, 0, 0, 0, lb, rb)))
    return axes + buttons


class QueuedInput:
    """模拟有独立可读通知的设备，每次按序读取一块字节事件。"""

    def __init__(self):
        """创建模拟 poll 的信号和读队列，不依赖真实手柄。"""
        self.packets = Queue()
        self.ready = Event()
        self.drained = Event()

    def feed(self, *packets):
        """先排列事件，再发设备可读信号。"""
        for packet in packets:
            self.packets.put(packet)
        self.ready.set()

    def wait_for_input(self):
        """设备无事件时模拟有限等待，返回正常空轮询。"""
        return self.ready.wait(guard.POLL_TIMEOUT_MS / 1000)

    def read(self):
        """模拟非阻塞读取，队列耗尽时通知场景测试。"""
        try:
            return self.packets.get_nowait()
        except Empty:
            self.ready.clear()
            self.drained.set()
            raise BlockingIOError from None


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
        state = guard.JoyState(6, 6)
        self.assertFalse(state.complete)
        frames = initial_state(lb=1, x=-32768, y=32767, rb=1, right_x=16384, right_y=-32767)
        state.ingest(frames[:-guard.EVENT.size])
        self.assertFalse(state.complete)
        state.ingest(frames[-guard.EVENT.size:])
        self.assertTrue(state.complete)
        self.assertEqual(state.buttons[guard.LB_BUTTON], 1)
        self.assertEqual(state.buttons[guard.RB_BUTTON], 1)
        self.assertEqual(state.axes, [1.0, -1.0, 1.0, -16384 / 32767.0, 1.0, 1.0])

    def test_shoulder_release_then_press_preserves_independent_generations(self):
        """同批松手后又按住仍留下代次，另一肩键和轴值保持真实状态。"""
        state = guard.JoyState(6, 6)
        state.ingest(initial_state(lb=1, x=-10000, rb=1, right_x=12500))
        state.ingest(event(guard.BUTTON, 5, 0) + event(guard.BUTTON, 5, 1))
        self.assertEqual(state.buttons[4:6], [1, 1])
        self.assertEqual(state.release_generation, {4: 0, 5: 1})
        state.ingest(event(guard.BUTTON, 4, 0) + event(guard.BUTTON, 4, 1))
        self.assertEqual(state.buttons[4:6], [1, 1])
        self.assertEqual(state.release_generation, {4: 1, 5: 1})

    def test_short_face_press_retains_event_time_neutrality(self):
        """短按与松开同批出现时保留按下瞬间的回中资格。"""
        state = guard.JoyState(6, 6)
        state.ingest(initial_state(lb=1))

        def tap(button):
            """生成短按和释放，快照最后只看见面键已松开。"""
            return event(guard.BUTTON, button, 1) + event(guard.BUTTON, button, 0)

        state.ingest(
            tap(guard.Y_BUTTON) + event(guard.BUTTON, guard.LB_BUTTON, 0)
            + tap(guard.X_BUTTON) + event(guard.AXIS, 5, 32767)
            + tap(guard.B_BUTTON) + event(guard.AXIS, 5, -32767)
            + event(guard.AXIS, 0, 32767) + tap(guard.A_BUTTON)
            + event(guard.AXIS, 0, 0)
        )
        self.assertEqual(tuple(state.press_generation.values()), (1, 1, 1, 1))
        self.assertEqual(state.eligible_mask, 1 << guard.X_BUTTON)
        self.assertEqual(state.buttons, [0] * 6)
        state.ingest(tap(guard.Y_BUTTON))
        self.assertEqual(state.press_generation[guard.Y_BUTTON], 2)
        self.assertEqual(state.eligible_mask, (1 << guard.X_BUTTON) | (1 << guard.Y_BUTTON))

    def test_initial_and_duplicate_events_are_not_button_edges(self):
        """初始持键与重复状态均不产生按下或释放沿。"""
        state = guard.JoyState(6, 6)
        y = event(guard.BUTTON | guard.INITIAL, guard.Y_BUTTON, 1)
        frames = initial_state()
        offset = (6 + guard.Y_BUTTON) * guard.EVENT.size
        state.ingest(frames[:offset] + y + frames[offset + guard.EVENT.size:])
        state.ingest(event(guard.BUTTON, guard.Y_BUTTON, 1))
        state.ingest(event(guard.BUTTON, guard.LB_BUTTON, 0))
        self.assertEqual(state.press_generation[guard.Y_BUTTON], 0)
        self.assertEqual(state.release_generation[guard.LB_BUTTON], 0)
        self.assertEqual(state.eligible_mask, 0)

    def test_requires_both_trigger_axes(self):
        """缺少任一扳机的设备不进入遥控输入。"""
        with self.assertRaisesRegex(ValueError, "扳机"):
            guard.JoyState(5, 6)

    def test_hat_mapping_reads_actual_axis_codes(self):
        """配置头部后必须从驱动读到完整的 ABS_HAT0X/Y 映射。"""
        axis_map = bytearray(64)
        axis_map[6:8] = bytes((0x10, 0x11))
        ioctl = Mock(return_value=bytes(axis_map))
        with patch.dict(sys.modules, {"fcntl": SimpleNamespace(ioctl=ioctl)}):
            guard.verify_hat_mapping(37, 8, required=True)
            ioctl.assert_called_once_with(37, 0x80406A32, bytes(64))
            guard.verify_hat_mapping(37, 6, required=False)
            self.assertEqual(ioctl.call_count, 1)
            with self.assertRaisesRegex(ValueError, "缺少"):
                guard.verify_hat_mapping(37, 6, required=True)
            ioctl.return_value = bytes(64)
            with self.assertRaisesRegex(ValueError, "ABS_HAT0X/Y"):
                guard.verify_hat_mapping(37, 8, required=True)

    def test_joydev_overflow_requires_new_connection(self):
        """已连接时再次收到内核 INIT，视为丢过事件，不发布原状态。"""
        state = guard.JoyState(6, 6)
        state.ingest(initial_state(lb=1))
        with self.assertRaisesRegex(RuntimeError, "积压"):
            state.ingest(initial_state())

    def test_overflow_after_initial_state_within_same_packet(self):
        """同一块最后一条正常 INIT 后，另一轮 INIT 也必须触发故障。"""
        state = guard.JoyState(6, 6)
        with self.assertRaisesRegex(RuntimeError, "积压"):
            state.ingest(initial_state() + event(guard.BUTTON | guard.INITIAL, 0, 0))

    def test_disconnect_and_new_device_do_not_inherit_state(self):
        """by-id 丢失及相同设备号新 inode 都关闭当前连接。"""
        metadata = SimpleNamespace(st_mode=stat.S_IFCHR, st_dev=1, st_ino=2, st_rdev=3)
        device = guard.BoundReceiver.__new__(guard.BoundReceiver)
        path = Mock()
        path.stat.side_effect = FileNotFoundError
        device._paths = [path]
        device._identities = [guard.device_identity(metadata)]
        device._reader = Mock()
        with self.assertRaises(FileNotFoundError):
            device.sample()
        path.stat.side_effect = None
        path.stat.return_value = SimpleNamespace(st_mode=stat.S_IFCHR, st_dev=1,
                                                  st_ino=8, st_rdev=3)
        with self.assertRaisesRegex(RuntimeError, "重新枚举"):
            device.sample()
        device._reader.snapshot.assert_not_called()
        self.assertFalse(guard.JoyState(6, 6).complete)

    def test_missing_first_device_can_connect_later(self):
        """启动无设备时留在等待，设备随后可读时返回新连接。"""
        expected = object()
        with guard.ExitStack() as resources:
            with patch.object(guard, "BoundReceiver", side_effect=[FileNotFoundError, expected]):
                self.assertIsNone(guard.open_first_connection("path", "name", resources))
                self.assertIs(guard.open_first_connection("path", "name", resources),
                              expected)

    def test_reader_stops_before_bound_fds_close(self):
        """生产资源栈按顺序退出，poll线程完成后才关闭两个设备。"""
        poll_entered = Event()
        received = []
        by_id = guard.BY_ID / "flydigi-event-joystick"
        flags = dict(POLLIN=1, POLLERR=8, POLLHUP=16, POLLNVAL=32)

        def poll(timeout):
            """遵守生产等待上限，并标记读者进入了底层轮询。"""
            poll_entered.set()
            Event().wait(timeout / 1000)
            return []

        def close(fd):
            """模拟关闭，记录关闭时读者已结束。"""
            received.append((fd, device._reader._thread.is_alive()))

        metadata = SimpleNamespace(st_mode=stat.S_IFCHR, st_dev=1, st_ino=2, st_rdev=3)
        poller = SimpleNamespace(register=Mock(), poll=poll)
        with patch.multiple(guard.select, create=True, poll=lambda: poller, **flags):
            with patch.multiple(
                guard.os, create=True, O_NONBLOCK=2048, O_CLOEXEC=524288,
                open=Mock(side_effect=[8, 9]), fstat=Mock(return_value=metadata), close=close,
            ):
                with patch.object(guard, "input_parent", return_value=Path("receiver")):
                    with patch.object(guard, "joydev_info", return_value=("Test Pad", 6, 6)):
                        with guard.ExitStack() as resources:
                            device = guard.BoundReceiver(by_id, "Test Pad", resources)
                            self.assertTrue(poll_entered.wait(1))
        self.assertEqual(received, [(9, False), (8, False)])

    def test_poll_error_takes_priority_over_readiness(self):
        """同一轮既报告可读又报告移除，直接报掉线。"""
        flags = dict(POLLIN=1, POLLERR=8, POLLHUP=16, POLLNVAL=32)
        for flag in (8, 16, 32):
            poller = Mock()
            poller.poll.return_value = [(11, 1 | flag)]
            with patch.multiple(guard.select, create=True, **flags):
                with self.assertRaisesRegex(RuntimeError, "断开"):
                    guard.wait_for_input(poller)
            poller.poll.assert_called_once_with(guard.POLL_TIMEOUT_MS)


class JoyReaderTest(unittest.TestCase):
    """覆盖独立排空、内核溢出转发及读者心跳边界。"""

    def test_drains_burst_before_the_first_publish(self):
        """没有发布回调消费，读者仍排空事件并保留两肩键各自的松键代次。"""
        input_device = QueuedInput()
        axis_burst = event(guard.AXIS, 0, -2000) + event(guard.AXIS, 0, 2000)
        input_device.feed(
            initial_state(lb=1, rb=1) + event(guard.BUTTON, 4, 0) + axis_burst * 25,
            event(guard.BUTTON, 4, 1) + event(guard.BUTTON, 5, 0) + axis_burst * 31,
            event(guard.BUTTON, 5, 1) + event(guard.AXIS, 3, -32767),
        )
        snapshot_stamped = Event()

        def stamp():
            """在已应用整个批次时通知测试继续。"""
            snapshot_stamped.set()
            return 23

        reader = guard.JoyReader(guard.JoyState(6, 6), input_device.wait_for_input,
                                 input_device.read, wall_clock=stamp)
        reader.start()
        try:
            self.assertTrue(input_device.drained.wait(1))
            self.assertTrue(snapshot_stamped.wait(1))
            snapshot = reader.snapshot()
            self.assertEqual(snapshot.buttons[4:6], (1, 1))
            self.assertEqual(snapshot.axes[3], 1.0)
            self.assertEqual((snapshot.lb_generation, snapshot.rb_generation), (1, 1))
            self.assertEqual(snapshot.stamp_ns, 23)
        finally:
            reader.close()

    def test_overflow_failure_is_visible_to_ros_side(self):
        """读者解析内核重新同步状态时保留故障，快照端禁止读旧值。"""
        input_device = QueuedInput()
        input_device.feed(initial_state(lb=1) + initial_state())
        reader = guard.JoyReader(guard.JoyState(6, 6), input_device.wait_for_input,
                                 input_device.read)
        reader.start()
        try:
            reader._thread.join(timeout=1)
            self.assertFalse(reader._thread.is_alive())
            with self.assertRaisesRegex(RuntimeError, "积压"):
                reader.snapshot()
        finally:
            reader.close()

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux poll 和非阻塞 fd")
    def test_linux_poll_reads_pipe_and_rejects_peer_close(self):
        """用真实 poll/非阻塞读取验证线程运行和挂断错误转发。"""
        read_fd, write_fd = os.pipe2(os.O_NONBLOCK | os.O_CLOEXEC)
        stamped = Event()
        poller = guard.select.poll()
        poller.register(read_fd, guard.select.POLLIN)

        def stamp():
            """记录首个完整输入批次处理之后的时刻。"""
            stamped.set()
            return time.time_ns()

        with guard.ExitStack() as resources:
            resources.callback(os.close, read_fd)
            writer = resources.enter_context(os.fdopen(write_fd, "wb", buffering=0))
            writer.write(initial_state(rb=1))
            reader = guard.JoyReader(
                guard.JoyState(6, 6), lambda: guard.wait_for_input(poller),
                lambda: os.read(read_fd, guard.EVENT.size * 64), wall_clock=stamp,
            )
            resources.callback(reader.close)
            reader.start()
            self.assertTrue(stamped.wait(1))
            self.assertEqual(reader.snapshot().buttons[5], 1)
            writer.close()
            reader._thread.join(timeout=1)
            self.assertFalse(reader._thread.is_alive())
            with self.assertRaisesRegex(RuntimeError, "断开"):
                reader.snapshot()

    def test_idle_poll_refreshes_stamp_without_republishing_one_snapshot(self):
        """无事件的健康轮询保持静止快照新鲜，只有卡住时进入停机。"""
        steady, wall = [0], [11]
        reader = guard.JoyReader(guard.JoyState(6, 6), lambda: False, lambda: None,
                                 clock=lambda: steady[0], wall_clock=lambda: wall[0])
        self.assertTrue(reader._apply([initial_state(lb=1)]))
        snapshot = reader.snapshot()
        self.assertEqual(snapshot.stamp_ns, 11)
        self.assertEqual(snapshot.frame_id(17), "galbot_joy_v2/17/0/0/0/0/0/0/0")
        self.assertIsNone(reader.snapshot())
        steady[0], wall[0] = 100_000_000, 22
        self.assertTrue(reader._apply(()))
        snapshot = reader.snapshot()
        self.assertEqual(snapshot.stamp_ns, 22)
        self.assertEqual(snapshot.buttons[4], 1)
        steady[0] += guard.READER_TIMEOUT_NS
        with self.assertRaisesRegex(RuntimeError, "线程超时"):
            reader.snapshot()
        self.assertFalse(reader._apply(()))
        with self.assertRaisesRegex(RuntimeError, "线程超时"):
            reader.snapshot()

    def test_processing_gap_does_not_renew_a_held_snapshot(self):
        """取到合法包后若解析期间错过心跳期限，仍把超时锁存为故障。"""
        steady = [0]
        state = guard.JoyState(6, 6)
        reader = guard.JoyReader(state, lambda: False, lambda: None, clock=lambda: steady[0])
        self.assertTrue(reader._apply([initial_state(rb=1)]))
        steady[0] = guard.READER_TIMEOUT_NS - 1
        original = state.ingest

        def after_delay(packet):
            """模拟读取线程在解析过程中被调度暂停。"""
            steady[0] += 1
            original(packet)

        with patch.object(state, "ingest", side_effect=after_delay):
            self.assertFalse(reader._apply([event(guard.AXIS, 4, -32767)]))
        with self.assertRaisesRegex(RuntimeError, "线程超时"):
            reader.snapshot()

    def test_late_initial_state_is_required_and_wait_is_finite(self):
        """初次 INIT 可分批到达，缺最后一项时仍保有有限启动期限。"""
        now = [0]
        reader = guard.JoyReader(guard.JoyState(6, 6), lambda: False, lambda: None,
                                 clock=lambda: now[0])
        self.assertIsNone(reader.snapshot())
        initial = initial_state(rb=1)
        now[0] = 4_000_000_000
        self.assertTrue(reader._apply([initial[:-guard.EVENT.size]]))
        self.assertIsNone(reader.snapshot())
        self.assertTrue(reader._apply([initial[-guard.EVENT.size:]]))
        self.assertEqual(reader.snapshot().buttons[guard.RB_BUTTON], 1)
        slow = guard.JoyReader(guard.JoyState(6, 6), lambda: False, lambda: None,
                               clock=lambda: now[0])
        now[0] += guard.INITIAL_TIMEOUT_NS
        with self.assertRaisesRegex(RuntimeError, "初始状态接收超时"):
            slow.snapshot()


if __name__ == "__main__":
    unittest.main()
