"""用替身 SDK 和真实本地套接字验证桥接器的失效保护。"""

from concurrent.futures import ThreadPoolExecutor
import math
import os
from pathlib import Path
import socket
import sys
from tempfile import TemporaryDirectory
from threading import Event
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import galbot_base_bridge as bridge  # noqa: E402
import galbot_torso_control as torso  # noqa: E402


def twist(x=0.0, z=0.0, y=0.0, torso=0.0, roll=0.0):
    """构造含全部六轴分量的轻量 Twist。"""
    return SimpleNamespace(
        linear=SimpleNamespace(x=x, y=y, z=torso),
        angular=SimpleNamespace(x=roll, y=0.0, z=z),
    )


def planar_packet(stamp, x=0.0, yaw=0.0):
    """将仅有前进和转向的测试样本包装为扩展后的完整指令。"""
    return bridge.PACKET.pack(stamp, x, 0.0, 0.0, yaw)


class FakeRobot:
    """提供与真实 SDK 一致的接口，记录生命周期及 SDK 速度向量。"""

    def __init__(self, init_ok=True, velocity_status=0):
        """可模拟初始化失败或速度指令发送失败。"""
        self.calls = []
        self.init_ok = init_ok
        self.velocity_status = velocity_status
        self.base_stop_status = 0
        self.clear_status = 0
        self.leg_stop_status = 0
        self.leg_height_status = 0
        self.pose = [0.1, 0.0, 1.41, 0.0, 0.0, 0.0, 1.0]
        self.now = time.time_ns

    def sdk(self):
        """返回替身 SDK 模块，只公开接入使用的接口。"""
        return SimpleNamespace(
            GalbotRobot=SimpleNamespace(get_instance=self.get_instance),
            MachineType=SimpleNamespace(G1="G1"),
            ControlStatus=SimpleNamespace(SUCCESS=0),
            TargetConfig=SimpleNamespace,
            TargetTaskTrajectory=SimpleNamespace,
            TargetGroupTrajectory=SimpleNamespace,
            SingoriXTarget=SimpleNamespace,
            TARGET_TYPE_CLEAR=2,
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
        return self.base_stop_status

    def get_transform(self, parent, child, query_stamp, timeout_ms):
        """记录 TF 读取并返回可替换位姿。"""
        self.calls.append(("tf", parent, child, query_stamp, timeout_ms))
        return (self.pose, self.now())

    def set_leg_height(self, height, duration, is_blocking):
        """记录厂家三关节高度目标和执行窗口。"""
        self.calls.append(("height", height, duration, is_blocking))
        return self.leg_height_status

    def publish_target(self, target):
        """记录两个指定名称与清除标志，模拟厂家发布结果。"""
        tasks = target.target_task_trajectory_map
        groups = target.target_group_trajectory_map
        self.calls.append(("clear", {key: val.target_config.target_type for key, val in tasks.items()},
                           {key: val.target_config.target_type for key, val in groups.items()}))
        return self.clear_status

    def stop_controller(self, group):
        """记录兜底停车作用域。"""
        self.calls.append(("fallback", group))
        return self.leg_stop_status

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
        self.sent = []

    def send(self, packet):
        """记录 SDK 就绪握手。"""
        self.sent.append(packet)
        return len(packet)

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
        for message in (twist(y=0.101), twist(y=float("nan")), twist(x=float("inf")),
                        twist(z=float("nan")), twist(x=0.151), twist(z=-0.31),
                        twist(x=0.15, y=0.05), twist(torso=0.021), twist(roll=0.01)):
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
        node.receive(twist(0.10, -0.30, y=-0.05, torso=0.01))
        node.close()
        self.assertEqual(len(messages), 2)
        self.assertIn("angular.z=-0.300", messages[0])
        self.assertIn("linear.y=-0.050 torso=0.010", messages[0])
        self.assertIn("linear.x=0.000", messages[1])

    def test_ros_timeout_sends_stop_and_aborts(self):
        """新消息先于定时器也无法绕过 300 ms 限制。"""
        now, sent = [0], []
        worker = SimpleNamespace(check=lambda: True,
                                 send=lambda cmd, stamp: sent.append((cmd, stamp)))
        node = bridge.BaseBridge(False, lambda: worker, lambda: now[0])
        node.tick()
        node.receive(twist())
        node.receive(twist(0.15))
        now[0] = bridge.COMMAND_TIMEOUT_NS
        with self.assertRaisesRegex(RuntimeError, "输入超时"):
            node.receive(twist(-0.15))
        self.assertEqual(sent, [(bridge.STOP, 0), ((0.15, 0.0, 0.0, 0.0), 0),
                                (bridge.STOP, now[0])])

    def test_sdk_idle_warms_up_but_sends_no_motion_or_stop(self):
        """预热连接 SDK，空闲时不会发送运动或停车。"""
        fake = FakeRobot()
        conn = FakeConnection([planar_packet(0), b""])
        bridge.serve_sdk(conn, bridge.SdkSession(fake.sdk), lambda: 0)
        self.assertEqual(conn.sent, [bridge.SDK_READY])
        self.assertEqual([call[0] for call in fake.calls],
                         ["instance", "init", "shutdown", "wait", "destroy"])

    def test_ros_drops_all_packets_until_worker_ready(self):
        """ROS 处理继续运行，预热期间的零无法让 SDK 就绪后的非零通过。"""
        ready, sent, announcements = [False], [], []
        worker = SimpleNamespace(check=lambda: ready[0],
                                 send=lambda cmd, stamp: sent.append(cmd))
        node = bridge.BaseBridge(False, lambda: worker, lambda: 0,
                                 on_ready=lambda: announcements.append(True))
        node.receive(twist())
        node.tick()
        ready[0] = True
        node.tick()
        node.receive(twist(0.15))
        self.assertEqual(sent, [])
        self.assertEqual(announcements, [True])
        node.receive(twist())
        node.receive(twist(-0.15))
        self.assertEqual(sent, [bridge.STOP, (-0.15, 0.0, 0.0, 0.0)])

    def test_sdk_environment_does_not_inherit_ros_discovery_limits(self):
        """只隔离 ROS 遥控话题，SDK 的进程环境不受父进程的发现限制。"""
        with TemporaryDirectory() as directory:
            library = Path(directory) / "libgalbot_sdk.so.1.10.0"
            library.touch()
            settings = {"ROS_LOCALHOST_ONLY": "1", "ROS_DOMAIN_ID": "79"}
            with patch.dict(os.environ, settings):
                env = bridge.sdk_environment(directory)
                self.assertEqual(os.environ["ROS_DOMAIN_ID"], "79")
                self.assertEqual(os.environ["ROS_LOCALHOST_ONLY"], "1")
            self.assertNotIn("ROS_LOCALHOST_ONLY", env)
            self.assertNotIn("ROS_DOMAIN_ID", env)
            self.assertEqual(env["LD_LIBRARY_PATH"], str(library.parent.resolve()))
            self.assertEqual(env["PYTHONPATH"], str(library.parent.resolve()))

    def test_worker_handshake_deadline(self):
        """无就绪通知时不阻塞 ROS，达到 30 秒即退出。"""
        worker = bridge.SdkWorker.__new__(bridge.SdkWorker)
        worker._ready = False
        now = [0]
        worker._clock = lambda: now[0]
        worker._startup_deadline_ns = bridge.SDK_STARTUP_TIMEOUT_NS
        worker._process = SimpleNamespace(poll=lambda: None)
        worker._connection = FakeConnection([])
        worker._connection.setblocking(False)
        self.assertFalse(worker.check())
        now[0] = bridge.SDK_STARTUP_TIMEOUT_NS
        with self.assertRaisesRegex(RuntimeError, "30 秒"):
            worker.check()

    def test_prewarm_requires_fresh_zero(self):
        """预热期运动和旧零不使能。新零后才发送新非零并在 EOF 停止。"""
        fake = FakeRobot()
        clock = iter([10, 11, 11, 12, 13, 14, 15, 15])
        stamps = [(1, 0.15, 0), (2, 0, 0), (3, -0.15, 0), (13, 0.15, 0),
                  (14, 0, 0), (15, -0.15, 0.30)]
        packets = [planar_packet(*item) for item in stamps] + [b""]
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
        times = iter([0, 0, 0, expired])
        connection = FakeConnection([planar_packet(0),
                                     planar_packet(0, 0.15), socket.timeout(),
                                     planar_packet(expired, 0.15)])
        session = bridge.SdkSession(fake.sdk, lambda: 0)
        with self.assertRaisesRegex(RuntimeError, "输入超时"):
            bridge.serve_sdk(connection, session, lambda: next(times))
        self.assertEqual([call[0] for call in fake.calls],
                         ["instance", "init", "velocity", "stop", "shutdown", "wait", "destroy"])

    def test_speed_expires_immediately_before_sdk_call(self):
        """输入处理时新鲜、调用 SDK 时过期的速度也会触发退出。"""
        fake = FakeRobot()
        expired = bridge.COMMAND_TIMEOUT_NS
        session = bridge.SdkSession(fake.sdk, lambda: expired)
        connection = FakeConnection([planar_packet(0),
                                     planar_packet(0, 0.15)])
        timestamps = iter([0, 0, expired - 1])
        with self.assertRaisesRegex(RuntimeError, "已超时"):
            bridge.serve_sdk(connection, session, lambda: next(timestamps))
        self.assertEqual([call[0] for call in fake.calls],
                         ["instance", "init", "shutdown", "wait", "destroy"])

    def test_sdk_velocity_failure_attempts_stop_and_cleanup(self):
        """速度发送失败后尝试停车，不重试运动命令。"""
        fake = FakeRobot(velocity_status=2)
        session = bridge.SdkSession(fake.sdk, lambda: 0)
        connection = FakeConnection([planar_packet(0),
                                     planar_packet(0, 0.15)])
        with self.assertRaisesRegex(RuntimeError, "速度发送失败"):
            bridge.serve_sdk(connection, session, lambda: 0)
        self.assertEqual([call[0] for call in fake.calls],
                         ["instance", "init", "velocity", "stop", "shutdown", "wait", "destroy"])

    def test_sdk_maps_only_planar_velocity_and_yaw(self):
        """躯干意图不得进入 SDK 底盘 z，横移可与前后、转向并行。"""
        fake = FakeRobot()
        wire = [
            planar_packet(0),
            bridge.PACKET.pack(0, 0.10, -0.05, 0.01, 0.20),
            bridge.PACKET.pack(0, 0.0, 0.0, 0.01, 0.0),
            b"",
        ]
        session = bridge.SdkSession(fake.sdk, lambda: 0)
        bridge.serve_sdk(FakeConnection(wire), session, lambda: 0)
        self.assertEqual(fake.calls[2], ("velocity", [0.10, -0.05, 0], [0, 0, 0.20], 0.0))
        self.assertEqual([call[0] for call in fake.calls], [
            "instance", "init", "velocity", "tf", "height", "stop", "clear",
            "shutdown", "wait", "destroy",
        ])

    def test_release_rb_clears_height_before_continuing_lb(self):
        """RB 归零先清任务，再发合法的 LB 速度，无底盘停车间隙。"""
        fake = FakeRobot()
        wire = [planar_packet(0), bridge.PACKET.pack(0, 0.10, 0.0, 0.01, 0.20),
                planar_packet(0, 0.10, 0.20), b""]
        bridge.serve_sdk(FakeConnection(wire), bridge.SdkSession(fake.sdk, lambda: 0), lambda: 0)
        self.assertEqual(fake.calls[5:8], [
            ("clear", {"leg_height": 2}, {"leg": 2}),
            ("velocity", [0.10, 0.0, 0], [0, 0, 0.20], 0.0),
            ("stop",),
        ])

    def test_failed_height_write_still_clears_targets(self):
        """可能部分生效的高度指令即使返回故障也尝试清除。"""
        fake = FakeRobot()
        fake.leg_height_status = 1
        wire = [planar_packet(0), bridge.PACKET.pack(0, 0.0, 0.0, 0.01, 0.0)]
        with self.assertRaisesRegex(RuntimeError, "高度发送失败"):
            bridge.serve_sdk(FakeConnection(wire), bridge.SdkSession(fake.sdk, lambda: 0), lambda: 0)
        self.assertEqual(fake.calls[4:],
                         [("clear", {"leg_height": 2}, {"leg": 2}),
                          ("shutdown",), ("wait",), ("destroy",)])

    def test_stop_attempts_base_and_torso_independently(self):
        """底盘和躯干均故障也会依次清理，并且只对 leg 做兜底停车。"""
        fake = FakeRobot()
        fake.base_stop_status = fake.clear_status = 7
        session = bridge.SdkSession(fake.sdk, lambda: 0)
        session.connect()
        session.drive((0.10, 0.05, 0.01, 0.20), 0)
        with self.assertRaisesRegex(RuntimeError, "底盘停车|银河 SDK 停车发送失败"):
            session.close()
        self.assertEqual(fake.calls[5:],
                         [("stop",), ("clear", {"leg_height": 2}, {"leg": 2}),
                          ("fallback", "leg"), ("shutdown",), ("wait",), ("destroy",)])

    def test_partial_release_has_priority_without_stopping_other_channels(self):
        """队列中的两组松键分别掩掉分量，不借用旧非零分量。"""
        before = bridge.PACKET.pack(100, 0.10, 0.04, 0.01, 0.20)
        after_left_release = bridge.PACKET.pack(101, 0.0, 0.04, 0.01, 0.0)
        latest = bridge.PACKET.pack(102, 0.08, 0.06, -0.01, -0.15)
        queued = iter([after_left_release, latest, BlockingIOError()])

        def recv(_maximum):
            """模拟有待消费成员的 IPC 批次。"""
            packet = next(queued)
            if isinstance(packet, Exception):
                raise packet
            return packet

        conn = SimpleNamespace(recv=recv, setblocking=lambda _: None, settimeout=lambda _: None)
        self.assertEqual(bridge.newest_command(conn, before, 0),
                         (102, (0.0, 0.06, -0.01, 0.0), None))

    def test_sdk_init_failure_never_drives(self):
        """init 失败仅清理已创建的 SDK 实例。"""
        fake = FakeRobot(init_ok=False)
        connection = FakeConnection([planar_packet(0, 0.15)])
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
            for command in ((0.10, 0.05, 0.01, 0.0), bridge.STOP, (-0.15, 0.0, 0.0, 0.0)):
                sender.send(bridge.PACKET.pack(time.monotonic_ns(), *command))
            return original_init(components)

        def clock():
            """第一次读时钟建立就绪边界，第二次在积压批次已读取后。"""
            stamp = time.monotonic_ns()
            now_calls.append(stamp)
            if len(now_calls) == 2:
                processed_backlog.set()
            return stamp

        with sender, receiver, ThreadPoolExecutor(max_workers=1) as executor:
            fake.init = queued_init
            sender.send(planar_packet(time.monotonic_ns(), 0.15))
            future = executor.submit(bridge.serve_sdk, receiver, bridge.SdkSession(fake.sdk), clock)
            try:
                sender.settimeout(3.0)
                self.assertEqual(sender.recv(len(bridge.SDK_READY)), bridge.SDK_READY)
                self.assertTrue(processed_backlog.wait(3.0))
                self.assertEqual([call[0] for call in fake.calls], ["instance", "init"])
            finally:
                sender.close()
                future.result(timeout=3.0)
            self.assertEqual([call[0] for call in fake.calls],
                             ["instance", "init", "shutdown", "wait", "destroy"])

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_real_socket_gives_queued_stop_priority(self):
        """已积压的停车指令优先于更早和更晚的运动。"""
        sender, receiver = socket.socketpair(type=socket.SOCK_SEQPACKET)
        with sender, receiver:
            commands = ((1, (0.10, 0.05, 0.01, 0.10)), (2, bridge.STOP),
                        (3, (0.10, 0.05, 0.01, 0.30)))
            for stamp, command in commands:
                sender.send(bridge.PACKET.pack(stamp, *command))
            packet = receiver.recv(bridge.PACKET.size + 1)
            self.assertEqual(bridge.newest_command(receiver, packet, 0), (3, bridge.STOP, 2))


class TorsoTest(unittest.TestCase):
    """验证局部高度目标和 TF 门禁。"""

    def test_up_down_targets_are_local_and_rate_limited(self):
        """前瞻最高 5 mm，第二条目标须新读当前高度并等 250 ms。"""
        fake = FakeRobot()
        steady, wall = [0], 1_000_000_000_000
        fake.now = lambda: wall
        driver = torso.TorsoController(fake, fake.sdk(), lambda: steady[0], lambda: wall)
        driver.move(0.02, lambda: None)
        self.assertEqual(fake.calls[0], ("tf", "base_link", "head_base_link", 0, 50))
        self.assertEqual(fake.calls[1], ("height", 1.41 + 0.005, 0.5, False))
        steady[0] = torso.UPDATE_NS - 1
        driver.move(0.02, lambda: None)
        self.assertEqual(len(fake.calls), 2)
        steady[0] = torso.UPDATE_NS
        fake.pose[2] = 1.40
        driver.move(-0.01, lambda: None)
        self.assertEqual(fake.calls[3], ("height", 1.40 - 0.005, 0.5, False))

    def test_soft_limit_allows_retreat_not_outward_motion(self):
        """达到软上下限时只接受朝有效范围的位移。"""
        self.assertIsNone(torso.target_height(0.98, -0.01))
        self.assertIsNone(torso.target_height(1.52, 0.01))
        self.assertAlmostEqual(torso.target_height(1.519, 0.02), 1.52)
        self.assertAlmostEqual(torso.target_height(0.981, -0.02), 0.98)
        self.assertAlmostEqual(torso.target_height(1.535, -0.02), 1.530)
        self.assertAlmostEqual(torso.target_height(0.965, 0.02), 0.970)

    def test_invalid_tf_prevents_leg_write(self):
        """过时、过早、数据不完整、缩放异常及倾斜的 TF 均拦截发令。"""
        wall = 1_000_000_000_000
        level = [0.0, 0.0, 1.41, 0.0, 0.0, 0.0, 1.0]
        tilted = level[:3] + [math.sin(0.04), 0.0, 0.0, math.cos(0.04)]
        both = math.sin(math.radians(2.5) / 2.0)
        mixed_tilt = level[:3] + [both, both, 0.0, math.sqrt(1.0 - 2.0 * both * both)]
        invalid = [
            (level, wall - torso.TF_MAX_AGE_NS),
            (level, wall + torso.TF_FUTURE_TOLERANCE_NS + 1),
            (level[:-1], wall),
            (level[:2] + [float("nan")] + level[3:], wall),
            (level[:-1] + [1.2], wall),
            (tilted, wall),
            (mixed_tilt, wall),
        ]
        for pose, stamp in invalid:
            with self.subTest(pose=pose, stamp=stamp):
                fake = FakeRobot()
                fake.pose = pose
                fake.now = lambda: stamp
                driver = torso.TorsoController(fake, fake.sdk(), wall_clock=lambda: wall)
                with self.assertRaises(RuntimeError):
                    driver.move(0.01, lambda: None)
                driver.stop()
                self.assertEqual([call[0] for call in fake.calls], ["tf"])

    def test_pure_yaw_does_not_count_as_tilt(self):
        """偏航改变时，躯干竖直方向仍允许升降。"""
        wall = 1_000_000_000_000
        pose = [0.0, 0.0, 1.41, 0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)]
        self.assertEqual(torso.measured_height((pose, wall), wall), 1.41)

    def test_checks_command_expiration_after_reading_tf(self):
        """TF 等待后指令失效时不调用 set_leg_height。"""
        fake = FakeRobot()
        driver = torso.TorsoController(fake, fake.sdk())

        def expired():
            """模拟 TF 读取期间速度失效。"""
            raise RuntimeError("超时")

        with self.assertRaisesRegex(RuntimeError, "超时"):
            driver.move(0.01, expired)
        self.assertEqual([call[0] for call in fake.calls], ["tf"])


if __name__ == "__main__":
    unittest.main()
