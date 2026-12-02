"""用替身 SDK 和真实本地套接字验证桥接器的失效保护。"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import socket
import sys
from threading import Event
import time
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import galbot_base_bridge as bridge  # noqa: E402


def twist(x=0.0, z=0.0, y=0.0):
    """构造含全部六轴分量的轻量 Twist。"""
    return SimpleNamespace(
        linear=SimpleNamespace(x=x, y=y, z=0.0),
        angular=SimpleNamespace(x=0.0, y=0.0, z=z),
    )


class FakeRobot:
    """提供与真实 SDK 一致的接口，记录生命周期及 SDK 速度向量。"""

    def __init__(self, init_ok=True, velocity_status=0):
        """可模拟初始化失败或速度指令发送失败。"""
        self.calls = []
        self.init_ok = init_ok
        self.velocity_status = velocity_status

    def sdk(self):
        """返回替身 SDK 模块，只公开接入使用的接口。"""
        return SimpleNamespace(
            GalbotRobot=SimpleNamespace(get_instance=self.get_instance),
            MachineType=SimpleNamespace(G1="G1"),
            ControlStatus=SimpleNamespace(SUCCESS=0),
        )

    def get_instance(self, model):
        """记录机型，返回此假实例。"""
        self.calls.append(("instance", model))
        return self

    def init(self, components):
        """记录初始化组件，返回测试指定结果。"""
        self.calls.append(("init", components))
        return self.init_ok

    def is_running(self):
        """报告替身进程可用。"""
        return True

    def set_base_velocity(self, linear, angular, duration):
        """记录每次运动调用，包括时长。"""
        self.calls.append(("velocity", linear, angular, duration))
        return self.velocity_status

    def stop_base(self):
        """记录停车并返回成功。"""
        self.calls.append(("stop",))
        return 0

    def request_shutdown(self):
        """记录请求关闭。"""
        self.calls.append(("shutdown",))

    def wait_for_shutdown(self):
        """记录等待关闭。"""
        self.calls.append(("wait",))

    def destroy(self):
        """记录销毁实例。"""
        self.calls.append(("destroy",))


class FakeConnection:
    """模拟每次只有一条指令的套接字读取，也可注入异常和 EOF。"""

    def __init__(self, packets):
        """按时间顺序提供消息。"""
        self._packets = iter(packets)

    def settimeout(self, _period):
        """开启正常阻塞读取，下次读取返回一个包。"""
        self._blocking = True

    def setblocking(self, blocking):
        """非阻塞读取恒为空，把样本间隔模拟为没有积压。"""
        self._blocking = blocking

    def recv(self, _maximum):
        """返回下一包或者触发模拟的超时。"""
        if not self._blocking:
            raise BlockingIOError
        packet = next(self._packets)
        if isinstance(packet, Exception):
            raise packet
        return packet


class BridgeTest(unittest.TestCase):
    """覆盖 ROS 与独立 SDK 两侧的运动限制、超时和关闭。"""

    def test_twist_rejects_invalid_values(self):
        """拒绝意外轴、超限数值、无穷大和 NaN。"""
        for message in (twist(y=0.1), twist(y=float("nan")), twist(x=float("inf")),
                        twist(z=float("nan")), twist(x=0.151), twist(z=-0.31)):
            with self.subTest(message=message), self.assertRaises(ValueError):
                bridge.checked_twist(message)

    def test_dry_run_never_creates_sdk_worker(self):
        """干运行不初始化 SDK，只有见过零之后才输出模拟速度。"""
        messages = []

        def fail():
            """若访问 SDK，立即让测试失败。"""
            self.fail("dry-run attempted to create an SDK worker")

        node = bridge.BaseBridge(True, fail, lambda: 100, messages.append)
        node.receive(twist(0.15))
        node.receive(twist())
        node.receive(twist(0.15, -0.30))
        node.close()
        self.assertEqual(len(messages), 2)
        self.assertIn("angular.z=-0.300", messages[0])
        self.assertIn("linear.x=0.000", messages[1])

    def test_ros_timeout_sends_stop_and_aborts(self):
        """新消息先于定时器也无法绕过 300 ms 限制。"""
        now, sent = [0], []
        worker = SimpleNamespace(send=lambda cmd, stamp: sent.append((cmd, stamp)))
        node = bridge.BaseBridge(False, lambda: worker, lambda: now[0])
        node.receive(twist())
        node.receive(twist(0.15))
        now[0] = bridge.COMMAND_TIMEOUT_NS
        with self.assertRaisesRegex(RuntimeError, "输入超时"):
            node.receive(twist(-0.15))
        self.assertEqual(sent, [(bridge.STOP, 0), ((0.15, 0.0), 0),
                                (bridge.STOP, now[0])])

    def test_idle_zero_never_imports_sdk(self):
        """仅收到零时不会加载 SDK 或操作已有控制器。"""
        session = bridge.SdkSession(lambda: self.fail("SDK imported for idle input"))
        bridge.serve_sdk(FakeConnection([bridge.PACKET.pack(0, 0, 0), b""]), session, lambda: 0)

    def test_first_command_initializes_then_requires_fresh_zero(self):
        """首条速度仅初始化，旧零不使能。新零后才发送新非零并在 EOF 停止。"""
        fake = FakeRobot()
        clock = iter([1, 10, 11, 12, 13, 14, 15, 15])
        stamps = [(1, 0.15, 0), (2, 0, 0), (3, -0.15, 0), (13, 0.15, 0),
                  (14, 0, 0), (15, -0.15, 0.30)]
        packets = [bridge.PACKET.pack(*item) for item in stamps] + [b""]
        session = bridge.SdkSession(fake.sdk, lambda: next(clock))
        bridge.serve_sdk(FakeConnection(packets), session, lambda: next(clock))
        self.assertEqual(fake.calls, [
            ("instance", "G1"), ("init", set()), ("velocity", [-0.15, 0, 0], [0, 0, 0.30], 0.0),
            ("stop",), ("shutdown",), ("wait",), ("destroy",),
        ])

    def test_sdk_watchdog_stops_and_exits(self):
        """SDK 独立层超时退出，后续运动包不会发送。"""
        fake = FakeRobot()
        expired = bridge.COMMAND_TIMEOUT_NS
        times = iter([0, expired])
        connection = FakeConnection([bridge.PACKET.pack(0, 0.15, 0), socket.timeout(),
                                     bridge.PACKET.pack(expired, 0.15, 0)])
        session = bridge.SdkSession(fake.sdk, lambda: 0)
        session.connect()
        with self.assertRaisesRegex(RuntimeError, "输入超时"):
            bridge.serve_sdk(connection, session, lambda: next(times))
        self.assertEqual([call[0] for call in fake.calls],
                         ["instance", "init", "velocity", "stop", "shutdown", "wait", "destroy"])

    def test_speed_expires_immediately_before_sdk_call(self):
        """输入处理时新鲜、调用 SDK 时过期的速度也会触发退出。"""
        fake = FakeRobot()
        expired = bridge.COMMAND_TIMEOUT_NS
        session = bridge.SdkSession(fake.sdk, lambda: expired)
        session.connect()
        connection = FakeConnection([bridge.PACKET.pack(0, 0.15, 0)])
        with self.assertRaisesRegex(RuntimeError, "已超时"):
            bridge.serve_sdk(connection, session, lambda: expired - 1)
        self.assertEqual([call[0] for call in fake.calls],
                         ["instance", "init", "shutdown", "wait", "destroy"])

    def test_sdk_velocity_failure_attempts_stop_and_cleanup(self):
        """速度发送失败后尝试停车，不重试运动命令。"""
        fake = FakeRobot(velocity_status=2)
        session = bridge.SdkSession(fake.sdk, lambda: 0)
        session.connect()
        connection = FakeConnection([bridge.PACKET.pack(0, 0.15, 0)])
        with self.assertRaisesRegex(RuntimeError, "速度发送失败"):
            bridge.serve_sdk(connection, session, lambda: 0)
        self.assertEqual([call[0] for call in fake.calls],
                         ["instance", "init", "velocity", "stop", "shutdown", "wait", "destroy"])

    def test_sdk_init_failure_never_drives(self):
        """init 失败仅清理已创建的 SDK 实例。"""
        fake = FakeRobot(init_ok=False)
        connection = FakeConnection([bridge.PACKET.pack(0, 0.15, 0)])
        with self.assertRaisesRegex(RuntimeError, "初始化失败"):
            bridge.serve_sdk(connection, bridge.SdkSession(fake.sdk), lambda: 0)
        self.assertEqual([call[0] for call in fake.calls],
                         ["instance", "init", "shutdown", "wait", "destroy"])

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_real_socket_drops_commands_queued_inside_init(self):
        """初始化时真实入队 STOP 及多个运动，全部丢弃。"""
        fake = FakeRobot()
        processed_backlog = Event()
        now_calls = []
        original_init = fake.init
        sender, receiver = socket.socketpair(type=socket.SOCK_SEQPACKET)

        def queued_init(components):
            """模拟 SDK 初始化期间收到松键和其他运动帧。"""
            for command in ((0.15, 0), bridge.STOP, (-0.15, 0)):
                sender.send(bridge.PACKET.pack(time.monotonic_ns(), *command))
            return original_init(components)

        def clock():
            """第二次读时钟建立就绪边界，第三次在积压批次已读取后。"""
            stamp = time.monotonic_ns()
            now_calls.append(stamp)
            if len(now_calls) == 3:
                processed_backlog.set()
            return stamp

        with sender, receiver, ThreadPoolExecutor(max_workers=1) as executor:
            fake.init = queued_init
            sender.send(bridge.PACKET.pack(time.monotonic_ns(), 0.15, 0))
            future = executor.submit(bridge.serve_sdk, receiver, bridge.SdkSession(fake.sdk), clock)
            try:
                self.assertTrue(processed_backlog.wait(1.0))
                self.assertEqual([call[0] for call in fake.calls], ["instance", "init"])
            finally:
                sender.close()
                future.result(timeout=1.0)

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_real_socket_gives_queued_stop_priority(self):
        """已积压的停车指令优先于更早和更晚的运动。"""
        sender, receiver = socket.socketpair(type=socket.SOCK_SEQPACKET)
        with sender, receiver:
            for stamp, command in ((1, (0.15, 0.0)), (2, bridge.STOP), (3, (0.0, 0.30))):
                sender.send(bridge.PACKET.pack(stamp, *command))
            packet = receiver.recv(bridge.PACKET.size + 1)
            self.assertEqual(bridge.newest_command(receiver, packet, 0), (2, bridge.STOP))


if __name__ == "__main__":
    unittest.main()
