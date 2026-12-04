"""用替身 SDK 和真实本地套接字验证桥接器的失效保护。"""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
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
from galbot_base_runtime import BaseOnlySession  # noqa: E402
import galbot_torso_control as torso  # noqa: E402
import galbot_teleop_protocol as protocol  # noqa: E402
from galbot_arm_control import ArmController, IkPvtBackend  # noqa: E402
from test_galbot_joint_trajectory import trajectory_sdk  # noqa: E402

WALL_NS = 1_000_000_000_000


def as_message(command, stamp_ns=WALL_NS):
    """构造字段与冻结 ROS 接口一致的测试消息。"""
    sec, nanosec = divmod(stamp_ns, 1_000_000_000)
    x, waist, torso_rate, yaw = command.body
    linear = SimpleNamespace(**dict(zip(("x", "y", "z"), command.linear)))
    angular = SimpleNamespace(**dict(zip(("x", "y", "z"), command.angular)))
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
        epoch=command.epoch, mode=command.mode, arm=command.arm, enabled=command.enabled,
        rotation_mode=command.rotation_mode, precision=command.precision,
        base_linear=x, base_yaw=yaw, waist_rate=waist, torso_rate=torso_rate,
        arm_velocity=SimpleNamespace(linear=linear, angular=angular),
        gripper_rate=command.gripper,
    )


def body(x=0.0, z=0.0, torso=0.0, waist=0.0, stamp_ns=WALL_NS):
    """构造底盘模式的测试消息。"""
    rates = (x, waist, torso, z)
    return as_message(protocol.Command(enabled=any(rates), body=rates), stamp_ns)


def body_packet(stamp, x, waist, torso, yaw):
    """包装底盘模式的四分量 IPC 包。"""
    rates = (x, waist, torso, yaw)
    return protocol.pack(stamp, protocol.Command(enabled=any(rates), body=rates))


def planar_packet(stamp, x=0.0, yaw=0.0):
    """包装前进和转向 IPC 包。"""
    return body_packet(stamp, x, 0.0, 0.0, yaw)


def legacy_arm_factory(robot, sdk, clock, wall_clock):
    """Keep SDK-IK fault and hold tests on their explicit legacy planner fixture."""
    backend = IkPvtBackend(robot, sdk, wall_clock, clock=clock)
    return ArmController(robot, sdk, clock, wall_clock, backend_factory=lambda *_: backend)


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
        self.waist_status = 0
        self.switch_status = 0
        self.joints = dict(zip(torso.WAIST_JOINTS, (-0.20, 0.01)))
        self.pose = [0.1, 0.0, 1.41, 0.0, 0.0, 0.0, 1.0]
        self.now = time.time_ns

    def sdk(self):
        """返回替身 SDK 模块，只公开接入使用的接口。"""
        return SimpleNamespace(
            **trajectory_sdk(),
            GalbotRobot=SimpleNamespace(get_instance=self.get_instance),
            MachineType=SimpleNamespace(G1="G1"),
            ControlStatus=SimpleNamespace(SUCCESS=0),
            TargetConfig=SimpleNamespace,
            TargetTaskTrajectory=SimpleNamespace,
            TargetGroupTrajectory=SimpleNamespace,
            SingoriXTarget=lambda: SimpleNamespace(target_task_trajectory_map={},
                                                 target_group_trajectory_map={}),
            GroupCommand=SimpleNamespace,
            JointCommand=SimpleNamespace,
            TaskCommand=SimpleNamespace,
            FrameTriad=SimpleNamespace,
            Header=SimpleNamespace,
            Pose=lambda position, orientation: SimpleNamespace(position=position, orientation=orientation),
            TARGET_DATA_FRAME_POSE="frame",
            TARGET_DATA_JOINT_POSITION="position",
            TARGET_TYPE_PROVERRIDE="priority",
            TargetSampling=SimpleNamespace(TARGET_SAMPLING_S_CURVE_PROFILE="scurve",
                                           TARGET_SAMPLING_DIRECT_PASS="direct"),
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

    def switch_controller(self, name):
        """记录厂家腰部控制器切换。"""
        self.calls.append(("switch", name))
        return self.switch_status

    def get_joint_states(self, joint_names):
        """按查询名称返回带新鲜时间戳的有效关节反馈。"""
        self.calls.append(("joints", tuple(joint_names)))
        return [SimpleNamespace(joint_name=name, position=self.joints[name],
                                timestamp_ns=self.now()) for name in joint_names]

    def publish_target(self, target):
        """记录原生轨迹结构的字段和CLEAR范围。"""
        tasks = target.target_task_trajectory_map
        groups = target.target_group_trajectory_map
        task = tasks.get("leg_height")
        if task is not None and task.target_config.target_type != 2:
            self.calls.append(("height_task", target))
            return self.leg_height_status
        group = groups.get("leg")
        if group is not None and group.target_config.target_type != 2:
            self.calls.append(("waist", target))
            return self.waist_status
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


class QueuedConnection(FakeConnection):
    """允许替身 SDK 在等待过程中注入与真实非阻塞读取等价的队列。"""

    def __init__(self, packets):
        """保留常规阻塞读取数据及可随时填入的待收包。"""
        super().__init__(packets)
        self.pending = deque()

    def recv(self, maximum):
        """排空动态注入的待收包，再恢复正常 FakeConnection 读取。"""
        if self.pending:
            return self.pending.popleft()
        return super().recv(maximum)


class BridgeTest(unittest.TestCase):
    """覆盖 ROS 与独立 SDK 两侧的运动限制、超时和关闭。"""

    def test_base_rejects_invalid_values(self):
        """新接口保留底盘原有的有限值和硬速度检查。"""
        for message in (body(x=float("inf")), body(z=float("nan")), body(x=0.351),
                        body(z=-0.31), body(torso=0.021), body(waist=0.201),
                        body(waist=float("nan"))):
            with self.subTest(message=message), self.assertRaises(ValueError):
                protocol.from_ros(message)

    def test_dry_run_never_creates_sdk_worker(self):
        """干运行不初始化 SDK，只有见过零之后才输出模拟速度。"""
        messages = []

        def fail():
            """若访问 SDK，立即让测试失败。"""
            self.fail("dry-run attempted to create an SDK worker")

        node = bridge.BaseBridge(True, fail, lambda: 100, messages.append,
                                 wall_clock=lambda: WALL_NS)
        node.receive(body(0.15))
        node.receive(body())
        node.receive(body(0.35, -0.30, waist=-0.05, torso=0.01))
        node.close()
        self.assertIn("linear.x=0.000", messages[0])
        self.assertIn("angular.z=-0.300", messages[1])
        self.assertIn("waist=-0.050 torso=0.010", messages[1])
        self.assertIn("linear.x=0.000", messages[2])

    def test_ros_timeout_sends_stop_and_aborts(self):
        """新消息先于定时器也无法绕过 300 ms 限制。"""
        now, sent = [0], []
        worker = SimpleNamespace(check=lambda: True,
                                 send=lambda cmd, stamp, live: sent.append((cmd.body, stamp, live)))
        node = bridge.BaseBridge(False, lambda: worker, lambda: now[0], wall_clock=lambda: WALL_NS)
        node.tick()
        node.receive(body())
        node.receive(body(0.15))
        now[0] = bridge.COMMAND_TIMEOUT_NS
        with self.assertRaisesRegex(RuntimeError, "输入超时"):
            node.receive(body(-0.15))
        self.assertEqual(sent, [(protocol.ZERO4, 0, True), ((0.15, 0.0, 0.0, 0.0), 0, True),
                                (protocol.ZERO4, 0, False)])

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
                                 send=lambda cmd, stamp, live: sent.append((cmd.body, live)))
        node = bridge.BaseBridge(False, lambda: worker, lambda: 0,
                                 on_ready=lambda: announcements.append(True),
                                 wall_clock=lambda: WALL_NS)
        node.receive(body())
        node.tick()
        ready[0] = True
        node.tick()
        self.assertEqual(sent, [])
        self.assertEqual(announcements, [True])
        node.receive(body())
        node.receive(body(-0.15))
        self.assertEqual(sent, [(protocol.ZERO4, True), ((-0.15, 0.0, 0.0, 0.0), True)])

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

    def test_rejects_old_sdk_handshake(self):
        """旧IPC第二分量是横移，旧就绪标记必须拒绝。"""
        worker = bridge.SdkWorker.__new__(bridge.SdkWorker)
        worker._ready = False
        worker._clock = lambda: 0
        worker._startup_deadline_ns = bridge.SDK_STARTUP_TIMEOUT_NS
        worker._process = SimpleNamespace(poll=lambda: None)
        worker._connection = SimpleNamespace(recv=lambda maximum: b"ready")
        with self.assertRaisesRegex(RuntimeError, "就绪通知无效"):
            worker.check()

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

    def test_sdk_maps_base_x_and_yaw_with_waist_and_height(self):
        """同时操作也只向底盘发送 X 和偏航，四个分量分别处理。"""
        fake = FakeRobot()
        wire = [
            planar_packet(0),
            body_packet(0, 0.35, -0.05, 0.01, 0.20),
            body_packet(0, 0.0, 0.0, 0.01, 0.0),
            b"",
        ]
        session = bridge.SdkSession(fake.sdk, lambda: 0)
        bridge.serve_sdk(FakeConnection(wire), session, lambda: 0)
        self.assertEqual(fake.calls[3], ("velocity", [0.35, 0, 0], [0, 0, 0.20], 0.0))
        self.assertEqual([call[0] for call in fake.calls], [
            "instance", "init", "switch", "velocity", "tf", "height", "joints", "waist",
            "clear", "stop", "clear", "shutdown", "wait", "destroy",
        ])
        self.assertEqual(fake.calls[8], ("clear", {}, {"leg": 2}))
        self.assertEqual(fake.calls[10], ("clear", {"leg_height": 2}, {}))

    def test_first_waist_switch_stops_old_base_before_blocking(self):
        """首次切控制器之前停车；旧消息到期时禁止发送新底盘或躯干运动。"""
        fake = FakeRobot()
        now = [0]
        switch = fake.switch_controller

        def delayed_switch(name):
            """模拟切换阻塞超过速度看门狗的期限。"""
            status = switch(name)
            now[0] += bridge.COMMAND_TIMEOUT_NS
            return status

        fake.switch_controller = delayed_switch
        session = bridge.SdkSession(fake.sdk, clock=lambda: now[0])
        session.connect()
        session.drive((0.35, 0.0, 0.0, 0.0), 0)
        with self.assertRaisesRegex(RuntimeError, "指令已超时"):
            session.drive((0.20, 0.10, 0.01, 0.10), 0)
        session.close()
        self.assertEqual([call[0] for call in fake.calls],
                         ["instance", "init", "velocity", "stop", "switch",
                          "shutdown", "wait", "destroy"])

    def test_release_rb_clears_height_before_continuing_lb(self):
        """RB 归零先清任务，再发合法的 LB 速度，无底盘停车间隙。"""
        fake = FakeRobot()
        wire = [planar_packet(0), body_packet(0, 0.10, 0.0, 0.01, 0.20),
                planar_packet(0, 0.10, 0.20), b""]
        bridge.serve_sdk(FakeConnection(wire), bridge.SdkSession(fake.sdk, lambda: 0), lambda: 0)
        self.assertEqual(fake.calls[5:8], [
            ("clear", {"leg_height": 2}, {}),
            ("velocity", [0.10, 0.0, 0], [0, 0, 0.20], 0.0),
            ("stop",),
        ])

    def test_failed_height_write_still_clears_targets(self):
        """可能部分生效的高度指令即使返回故障也尝试清除。"""
        fake = FakeRobot()
        fake.leg_height_status = 1
        wire = [planar_packet(0), body_packet(0, 0.0, 0.0, 0.01, 0.0)]
        with self.assertRaisesRegex(RuntimeError, "高度发送失败"):
            bridge.serve_sdk(FakeConnection(wire), bridge.SdkSession(fake.sdk, lambda: 0), lambda: 0)
        self.assertEqual(fake.calls[4:],
                         [("clear", {"leg_height": 2}, {}),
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
        self.assertEqual(fake.calls[-7:],
                         [("stop",), ("clear", {"leg_height": 2}, {"leg": 2}),
                          ("fallback", "leg"), ("clear", {"leg_height": 2}, {"leg": 2}),
                          ("shutdown",), ("wait",), ("destroy",)])

    def test_partial_release_has_priority_without_stopping_other_channels(self):
        """队列中的两组松键分别掩掉分量，不借用旧非零分量。"""
        before = body_packet(100, 0.10, 0.04, 0.01, 0.20)
        after_left_release = body_packet(101, 0.0, 0.04, 0.01, 0.0)
        latest = body_packet(102, 0.08, 0.06, -0.01, -0.15)
        queued = iter([after_left_release, latest, BlockingIOError()])

        def recv(_maximum):
            """模拟有待消费成员的 IPC 批次。"""
            packet = next(queued)
            if isinstance(packet, Exception):
                raise packet
            return packet

        conn = SimpleNamespace(recv=recv, setblocking=lambda _: None, settimeout=lambda _: None)
        sample_ns, command, zero_ns, live, crossed, revoked, _, _ = bridge.newest_command(
            conn, before, 0,
        )
        self.assertFalse(revoked)
        self.assertEqual((sample_ns, command.body, zero_ns, live, crossed),
                         (102, (0.0, 0.06, -0.01, 0.0), None, True, False))

    def test_shutdown_attempts_arm_hold_even_if_body_stop_fails(self):
        """底盘或躯干清理失败也不能跳过已经属于本模块的独立手臂 hold。"""
        fake = FakeRobot()
        attempts = []

        def failed_hold():
            """记录末端清理，并模拟独立的厂家硬件错误。"""
            attempts.append("arm")
            raise RuntimeError("arm hold failed")

        armed = SimpleNamespace(stop=failed_hold, prepare=lambda: None)
        session = bridge.SdkSession(fake.sdk, clock=lambda: 0, arm_factory=lambda *_: armed)
        session.connect()
        session.drive((0.10, 0.0, 0.01, 0.0), 0)
        fake.base_stop_status = 7
        with self.assertRaisesRegex(RuntimeError, "arm hold failed"):
            session.close()
        self.assertEqual(attempts, ["arm"])
        self.assertEqual(fake.calls[-5:],
                         [("stop",), ("clear", {"leg_height": 2}, {}),
                          ("shutdown",), ("wait",), ("destroy",)])

    def test_motion_planner_finishes_before_sdk_ready_and_cold_samples_are_ignored(self):
        """在真实会话入口验证规划器预热、握手顺序，以及初始化失败不发就绪。"""
        for planner_succeeds in (True, False):
            with self.subTest(planner_succeeds=planner_succeeds):
                robot = FakeRobot()
                sdk = robot.sdk()
                now = [1_000]
                events = []

                def prepare_motion():
                    """模拟超过正常指令时限的原生只读预热。"""
                    self.assertEqual(robot.calls, [("instance", "G1"), ("init", set())])
                    events.append("motion_init_begin")
                    now[0] += 910_000_000
                    events.append("motion_init_end")
                    return planner_succeeds

                planner = SimpleNamespace(init=prepare_motion)
                sdk.GalbotMotion = SimpleNamespace(get_instance=lambda machine: planner)

                class OrderedConnection(FakeConnection):
                    """记录握手尝试发生时原生规划器的状态。"""

                    def send(self, packet):
                        """只允许在真正结束规划预热后发送就绪消息。"""
                        self.assert_init_ready()
                        events.append("ready")
                        return super().send(packet)

                    @staticmethod
                    def assert_init_ready():
                        """确保握手发生在返回成功的只读初始化之后。"""
                        if events[-1:] != ["motion_init_end"] or not planner_succeeds:
                            raise AssertionError("SDK_READY preceded the planner")

                session = bridge.SdkSession(lambda: sdk, clock=lambda: now[0], log=lambda _: None)
                connection = OrderedConnection([planar_packet(now[0], 0.05), b""])
                env = {"GALBOT_JOY_ARM_BACKEND": "ik_pvt", "GALBOT_JOY_GRIPPER_EFFORT": "5"}
                with patch.dict(os.environ, env), patch(
                        "galbot_arm_control._load_calibrated_model", return_value=object()):
                    if planner_succeeds:
                        bridge.serve_sdk(connection, session, lambda: now[0])
                        self.assertEqual(connection.sent, [bridge.SDK_READY])
                        self.assertEqual(events, ["motion_init_begin", "motion_init_end", "ready"])
                    else:
                        with self.assertRaisesRegex(RuntimeError, "运动规划 SDK 初始化失败"):
                            bridge.serve_sdk(connection, session, lambda: now[0])
                        self.assertEqual(connection.sent, [])
                        self.assertEqual(events, ["motion_init_begin", "motion_init_end"])
                self.assertEqual(robot.calls, [
                    ("instance", "G1"), ("init", set()), ("shutdown",), ("wait",), ("destroy",)
                ])

    def test_arm_epoch_requires_fresh_zero_and_stops_base_before_arm(self):
        """跨模式时先停车，跳过未经新代次零授权的 ARM 命令。"""
        fake = FakeRobot()
        routed = []

        class Arms:
            """在同一记录中验证手臂目标与底盘停车的先后。"""

            def prepare(self):
                """模拟只读初始化。"""

            def stop(self):
                """记录手臂清理调用。"""
                routed.append(("hold",))

            def drive(self, command, verify_current):
                """验证时效后记录选中手臂。"""
                verify_current()
                self.assert_stopped()
                routed.append(("arm", command.arm))

            @staticmethod
            def assert_stopped():
                """底盘在调用 ARM 后端前已经成功停车。"""
                if fake.calls[-1] != ("stop",):
                    raise AssertionError("base still active before arm motion")

        left = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                               linear=(0.01, 0, 0))
        right = protocol.Command(2, protocol.MODE_ARM, protocol.ARM_RIGHT, True,
                                linear=(0.0, 0.01, 0))
        packets = [planar_packet(0), planar_packet(0, 0.05), protocol.pack(0, left),
                   protocol.pack(0, left.stopped()),
                   protocol.pack(0, left), protocol.pack(0, right), b""]
        session = bridge.SdkSession(fake.sdk, clock=lambda: 0, arm_factory=lambda *_: Arms())
        bridge.serve_sdk(FakeConnection(packets), session, lambda: 0)
        self.assertEqual([item for item in routed if item[0] == "arm"],
                         [("arm", protocol.ARM_LEFT)])
        self.assertIn(("stop",), fake.calls)

    def test_transient_latest_arm_feedback_allows_next_fresh_frame_without_new_neutral(self):
        """Exercise the real worker gate with a single-frame fine-speed deferral and retry."""
        from test_galbot_arm_control import NativeArmRobot, NativePlanner, fake_sdk

        robot, planner = NativeArmRobot(), NativePlanner()
        planner.actual_pose = lambda: robot.pose
        robot.init = lambda _: True
        robot.is_running = lambda: True
        robot.request_shutdown = robot.wait_for_shutdown = robot.destroy = lambda: None
        sdk = fake_sdk(planner)
        sdk.GalbotRobot = SimpleNamespace(get_instance=lambda _: robot)
        original = robot.pose

        def drift():
            """Change both independent feedback sources during the first controller acquisition."""
            robot.pose = (original[0] - 0.000037, *original[1:])
            robot.joint_hook = lambda name: -0.000571 if name.startswith("left_arm") else 0.0

        robot.switch_hook = drift
        now = [1_000_000_000]
        fine = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                linear=(0.005, 0, 0))

        def packets():
            """Provide two distinct live stamps and one neutral frame, then disconnect."""
            yield protocol.pack(now[0], fine.stopped())
            yield protocol.pack(now[0], fine)
            self.assertEqual([op for op, *_ in robot.writes], ["switch"])
            now[0] += 50_000_000
            yield protocol.pack(now[0], fine)
            yield b""

        session = bridge.SdkSession(lambda: sdk, clock=lambda: now[0], log=lambda _: None,
                                    wall_clock=lambda: robot.ns, arm_factory=legacy_arm_factory)
        with patch.dict(os.environ, {"GALBOT_JOY_ARM_BACKEND": "ik_pvt"}):
            bridge.serve_sdk(FakeConnection(packets()), session, lambda: now[0])
        self.assertEqual([op for op, *_ in robot.writes], ["switch", "trajectory", "pose"])

    def test_one_held_lb_can_ramp_from_native_zero_solution_to_resolved_motion(self):
        """Live near-dead-zone frames must not lock a later intentional move in the same epoch."""
        from test_galbot_arm_control import NativeArmRobot, NativePlanner, fake_sdk

        for rotating, rates in ((False, (0.000227, 0.00040, 0.00065) * 3 + (0.01,)),
                                (True, tuple(math.radians(v)
                                             for v in (0.01, 0.025, 0.05) * 3 + (2.5,)))):
            with self.subTest(rotating=rotating):
                robot, planner = NativeArmRobot(), NativePlanner()
                planner.actual_pose = lambda: robot.pose
                robot.init = lambda _: True
                robot.is_running = lambda: True
                robot.request_shutdown = robot.wait_for_shutdown = robot.destroy = lambda: None
                sdk = fake_sdk(planner)
                sdk.GalbotRobot = SimpleNamespace(get_instance=lambda _: robot)
                now = [1_000_000_000]

                def packets():
                    """Release once, then keep LB down while native IK starts returning motion."""
                    neutral = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT,
                                               rotation_mode=rotating)
                    yield protocol.pack(now[0], neutral)
                    for index, rate in enumerate(rates):
                        now[0] += 50_000_000
                        planner.result_override = ({"left_arm": [0.0] * 7}
                                                   if index < len(rates) - 1 else None)
                        kwargs = ({"angular": (rate, 0, 0)} if rotating else {"linear": (rate, 0, 0)})
                        moving = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                                  rotation_mode=rotating, **kwargs)
                        yield protocol.pack(now[0], moving)
                        if index < len(rates) - 1:
                            self.assertEqual(robot.writes, [])
                    yield b""

                session = bridge.SdkSession(lambda: sdk, clock=lambda: now[0], log=lambda _: None,
                                            wall_clock=lambda: robot.ns, arm_factory=legacy_arm_factory)
                with patch.dict(os.environ, {"GALBOT_JOY_ARM_BACKEND": "ik_pvt"}):
                    bridge.serve_sdk(FakeConnection(packets()), session, lambda: now[0])
                self.assertEqual([op for op, *_ in robot.writes], ["switch", "trajectory", "pose"])

    def test_persistent_arm_start_mismatch_stays_in_session_and_rearms_after_lb_release(self):
        """A localized start rejection holds the arm and accepts real release and new motion."""
        from test_galbot_arm_control import NativeArmRobot, NativePlanner, fake_sdk

        robot, planner = NativeArmRobot(), NativePlanner()
        planner.actual_pose = lambda: robot.pose
        robot.init = lambda _: True
        robot.is_running = lambda: True
        robot.request_shutdown = robot.wait_for_shutdown = robot.destroy = lambda: None
        sdk = fake_sdk(planner)
        sdk.GalbotRobot = SimpleNamespace(get_instance=lambda _: robot)
        now = [1_000_000_000]
        fine = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                linear=(0.005, 0, 0))

        def drift():
            """Invalidate each start through selected-arm motion beyond stationary noise."""
            robot.joint_hook = lambda name: 0.002 if name.startswith("left_arm") else 0.0

        def packets():
            """Keep LB active through the timeout, then release and press with fresh stamps."""
            yield protocol.pack(now[0], fine.stopped())
            for ticks in range(7):
                now[0] = 1_000_000_000 + ticks * 50_000_000
                robot.joint_hook = lambda _: 0.0
                yield protocol.pack(now[0], fine)
            self.assertEqual([op for op, *_ in robot.writes], ["switch", "pose"])
            robot.joint_hook = lambda _: 0.0
            planner.collision_hook = lambda: None
            now[0] += 50_000_000
            yield protocol.pack(now[0], fine)
            self.assertEqual([op for op, *_ in robot.writes], ["switch", "pose"])
            now[0] += 50_000_000
            yield protocol.pack(now[0], fine.stopped())
            now[0] += 50_000_000
            yield protocol.pack(now[0], fine)
            yield b""

        planner.collision_hook = drift
        session = bridge.SdkSession(lambda: sdk, clock=lambda: now[0], log=lambda _: None,
                                    wall_clock=lambda: robot.ns, arm_factory=legacy_arm_factory)
        with patch.dict(os.environ, {"GALBOT_JOY_ARM_BACKEND": "ik_pvt"}):
            bridge.serve_sdk(FakeConnection(packets()), session, lambda: now[0])
        self.assertEqual([op for op, *_ in robot.writes], ["switch", "pose", "trajectory", "pose"])

    def test_rejected_arm_stays_locked_until_fresh_release_and_body_stays_available(self):
        """启用零帧与取消心跳都不能解除手臂闭锁，之后仍可操作底盘。"""
        fake = FakeRobot()
        routed = []

        class Arms:
            """先拒绝一个正常不可达目标，再接受经过松键的姿态指令。"""

            def prepare(self):
                """记录握手前的只读准备。"""
                routed.append("prepare")

            def stop(self):
                """记录释放旧手臂目标的调用。"""
                routed.append("hold")

            def drive(self, command, verify_current):
                """只拒绝首个实际被路由的手臂目标。"""
                verify_current()
                routed.append(command.arm)
                if routed.count(command.arm) == 1:
                    raise bridge.ArmPlanRejected("simulated IK failure")

        sample = 1_000
        left = protocol.Command(2, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                linear=(0.01, 0, 0))
        enabled_zero = protocol.Command(2, protocol.MODE_ARM, protocol.ARM_LEFT, True)
        body_move = protocol.Command(3, enabled=True, body=(0.05, 0, 0, 0))
        now = [sample]

        def packets():
            """Give each successful source observation a distinct timestamp within its epoch."""
            commands = (left.stopped(), left, enabled_zero, left, None, left, left.stopped(),
                        left, body_move.stopped(), body_move)
            for offset, command in enumerate(commands):
                now[0] = sample + offset
                yield (protocol.pack(0, left.stopped(), False) if command is None
                       else protocol.pack(now[0], command))
            yield b""

        session = bridge.SdkSession(fake.sdk, clock=lambda: now[0], arm_factory=lambda *_: Arms())
        connection = FakeConnection(packets())
        bridge.serve_sdk(connection, session, lambda: now[0])
        self.assertEqual(connection.sent, [bridge.SDK_READY])
        self.assertEqual(routed[0], "prepare")
        self.assertEqual(routed.count(protocol.ARM_LEFT), 2)
        self.assertIn(("velocity", [0.05, 0, 0], [0, 0, 0], 0.0), fake.calls)

    def test_conflicting_arm_frame_cancels_a_later_motion_in_the_same_ipc_batch(self):
        """A changed command on the same timestamp forces a hold until a genuine neutral."""
        fake = FakeRobot()
        writes = []
        now = [1_000_000]
        move = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True, linear=(0.01, 0, 0))

        class Arms:
            """Track which authorized updates reach the fake arm and when it holds."""

            def __init__(self):
                """Start with no arm motion in flight."""
                self.moving = False

            def prepare(self):
                """Leave startup read-only."""

            def drive(self, command, verify_current):
                """Record a write only after the worker's pending-queue check."""
                verify_current()
                self.moving = command.moving
                writes.append("move")

            def stop(self):
                """Record a hold once for each interval of motion."""
                if self.moving:
                    writes.append("hold")
                self.moving = False

        def frames():
            """Yield a replay in the same batch ahead of fresh motion, then a genuine release."""
            yield protocol.pack(now[0], move.stopped())
            original = now[0]
            yield protocol.pack(original, move)
            now[0] += 50_000_000
            connection.pending.append(protocol.pack(now[0], move))
            conflicting = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                           linear=(0.015, 0, 0))
            yield protocol.pack(original, conflicting)
            now[0] += 50_000_000
            yield protocol.pack(now[0], move)
            yield protocol.pack(now[0], move.stopped())
            now[0] += 50_000_000
            yield protocol.pack(now[0], move)
            yield b""

        connection = QueuedConnection(frames())
        session = bridge.SdkSession(fake.sdk, clock=lambda: now[0], arm_factory=lambda *_: Arms())
        bridge.serve_sdk(connection, session, lambda: now[0])
        self.assertEqual(writes, ["move", "hold", "move", "hold"])

    def test_identical_ros_scoped_repeats_neither_revoke_nor_extend_watchdogs(self):
        """ROS retransmits a Joy sample; only a new original stamp reaches the arm."""
        fake = FakeRobot()
        now = [1_000_000]
        writes = []
        moving = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                  linear=(0.01, 0, 0))

        class Arms:
            """Record command and hold boundaries without connecting a robot."""

            def __init__(self):
                """Begin without an active native target."""
                self.active = False

            def prepare(self):
                """Keep initialization read-only."""

            def drive(self, command, verify_current):
                """Verify pending packets and record each accepted nonzero frame."""
                if not writes:
                    connection.pending.append(protocol.pack(now[0], command))
                verify_current()
                self.active = command.moving
                writes.append(("move", now[0]))

            def stop(self):
                """Hold only when a routed command had previously taken ownership."""
                if self.active:
                    writes.append(("hold", now[0]))
                self.active = False

        def frames():
            """Repeat one ROS stamp in the pending batch and again while holding the joystick."""
            yield protocol.pack(now[0], moving.stopped())
            first = protocol.pack(now[0], moving)
            yield first
            now[0] += 50_000_000
            yield first
            second = protocol.pack(now[0], moving)
            yield second
            for _ in range(6):
                now[0] += 50_000_000
                yield second

        connection = QueuedConnection(frames())
        session = bridge.SdkSession(fake.sdk, clock=lambda: now[0], arm_factory=lambda *_: Arms())
        with self.assertRaisesRegex(RuntimeError, "输入超时"):
            bridge.serve_sdk(connection, session, lambda: now[0])
        self.assertEqual(writes, [("move", 1_000_000), ("move", 51_000_000),
                                  ("hold", 351_000_000)])
    def test_live_expired_arm_does_not_restart_and_requires_a_fresh_release(self):
        """覆盖读取旧包、SDK准备中超期，排队非零既不能调用SDK也不能恢复许可。"""
        for expiry_at in ("received", "planner"):
            for arm in (protocol.ARM_LEFT, protocol.ARM_RIGHT):
                with self.subTest(expiry_at=expiry_at, arm=arm):
                    fake = FakeRobot()
                    writes = []
                    now = [1_000_000]
                    expired_stamp = [None]
                    move = protocol.Command(1, protocol.MODE_ARM, arm, True,
                                            linear=(0.01, 0, 0), gripper=-0.005)

                    class Arms:
                        """模拟已有持物，和规划内等待期间收到更新的输入。"""

                        def __init__(self):
                            """保留所属臂与实际写入记录。"""
                            self.owned = False

                        def prepare(self):
                            """启动不写入控制器。"""

                        def drive(self, command, verify_current):
                            """只有验证前后仍有新鲜来源的命令才能写入。"""
                            verify_current()
                            if expiry_at == "planner" and expired_stamp[0] == now[0]:
                                now[0] += protocol.COMMAND_TIMEOUT_NS
                                connection.pending.append(protocol.pack(now[0], command))
                                verify_current()
                            self.owned = True
                            writes.append(("move", command.arm, now[0]))

                        def stop(self):
                            """仅模拟所属臂保持，夹爪保留当前抓握。"""
                            if self.owned:
                                writes.append(("hold", arm, now[0]))
                            self.owned = False

                    def frames():
                        """提供实际发令、超期、余下非零、真实回中和新移动的序列。"""
                        yield protocol.pack(now[0], replace(move.stopped(), physical_neutral=True))
                        now[0] += 50_000_000
                        yield protocol.pack(now[0], move)
                        now[0] += 50_000_000
                        expired_stamp[0] = now[0]
                        if expiry_at == "received":
                            now[0] += protocol.COMMAND_TIMEOUT_NS
                        yield protocol.pack(expired_stamp[0], move)
                        now[0] += 50_000_000
                        yield protocol.pack(now[0], move)
                        now[0] += 50_000_000
                        yield protocol.pack(now[0], replace(move.stopped(), physical_neutral=True))
                        now[0] += 50_000_000
                        yield protocol.pack(now[0], move)
                        yield protocol.pack(now[0], protocol.Command(2))
                        now[0] += 50_000_000
                        with_body = protocol.Command(2, enabled=True, body=(0.10, 0, 0, 0))
                        yield protocol.pack(now[0], with_body)
                        yield b""

                    connection = QueuedConnection(frames())
                    session = bridge.SdkSession(fake.sdk, clock=lambda: now[0],
                                                arm_factory=lambda *_: Arms())
                    bridge.serve_sdk(connection, session, lambda: now[0], arm_expiry_local=True)
                    self.assertEqual(connection.sent, [protocol.SDK_READY])
                    self.assertEqual(writes, [("move", arm, 51_000_000), ("hold", arm, 401_000_000),
                                              ("move", arm, 551_000_000), ("hold", arm, 551_000_000)])
                    self.assertIn(("velocity", [0.10, 0, 0], [0, 0, 0], 0.0), fake.calls)

    def test_arm_expiry_requires_physical_neutral_across_layers_and_grip_holds(self):
        """Replay Linux joystick events through the standalone source and private IPC gate."""
        from galbot_base_runtime import RuntimeConfig, StandaloneInput
        from galbot_joy_device_guard import (
            AXIS, B_BUTTON, BUTTON, FACE_BUTTONS, INITIAL, LB_BUTTON, RB_BUTTON,
            X_BUTTON, Y_BUTTON, JoySnapshot, JoyState,
        )
        from test_galbot_standalone_input import PATH, raw_event, shoulder, stick, tap

        for side, button in ((protocol.ARM_LEFT, X_BUTTON), (protocol.ARM_RIGHT, B_BUTTON)):
            for gesture in ("layer", "gripper"):
                with self.subTest(side=side, gesture=gesture):
                    now = [1_000_000_000]
                    writes = []
                    raw = JoyState(8, 6, check_hat_at_press=True)
                    axes = (0, 0, -32767, 0, 0, -32767, 0, 0)
                    raw.ingest(b"".join(raw_event(AXIS | INITIAL, i, v) for i, v in enumerate(axes))
                               + b"".join(raw_event(BUTTON | INITIAL, i, 0) for i in range(6)))
                    config = RuntimeConfig.from_env({"GALBOT_JOY_DEVICE_PATH": PATH,
                                                    "GALBOT_JOY_ARM_BACKEND": "ik_pvt"})
                    source = StandaloneInput(config, arm_points=False)

                    def sample(*events):
                        """Decode original evdev-order events and marshal the actual source frame."""
                        raw.ingest(b"".join(events))
                        now[0] += 50_000_000
                        wall = WALL_NS + now[0]
                        joy = JoySnapshot(tuple(raw.axes), tuple(raw.buttons),
                                          raw.release_generation[LB_BUTTON],
                                          raw.release_generation[RB_BUTTON],
                                          tuple(raw.press_generation[face] for face in FACE_BUTTONS),
                                          raw.eligible_mask, wall, raw.lb_pressed_with_trigger)
                        command, stamp = source.consume(joy, now[0], wall)
                        return protocol.pack(stamp or 0, command, stamp is not None)

                    class Arms:
                        """Trace only actions authorized by the real child packet gate."""

                        def __init__(self):
                            """Start without a controller owned."""
                            self.active = False

                        def prepare(self):
                            """No physical initialization."""

                        def drive(self, command, verify_current):
                            """Pass the production queue/source checks before recording."""
                            verify_current()
                            self.active = True
                            writes.append(("move", command.arm))

                        def stop(self):
                            """Record the scoped hold exactly once."""
                            if self.active:
                                writes.append(("hold", side))
                            self.active = False

                    def frames():
                        """Try a held-LB fake zero, then coalesce real release with a new nonzero."""
                        yield sample()
                        yield sample(tap(Y_BUTTON))
                        yield sample(tap(button))
                        if gesture == "layer":
                            yield sample(shoulder(LB_BUTTON, 1), stick(1, 1))
                        else:
                            yield sample(stick(2, -1))
                            yield sample(shoulder(LB_BUTTON, 1))
                        delayed = sample()
                        now[0] += protocol.COMMAND_TIMEOUT_NS
                        yield delayed
                        if gesture == "layer":
                            layer_zero = sample(shoulder(RB_BUTTON, 1))
                            self.assertFalse(protocol.unpack(layer_zero)[1].physical_neutral)
                            yield layer_zero
                            yield sample(stick(1, 0))
                            yield sample(stick(1, 1))
                        else:
                            grip_zero = sample(stick(1, 1))
                            self.assertFalse(protocol.unpack(grip_zero)[1].physical_neutral)
                            yield grip_zero
                            yield sample(stick(1, 0))
                        self.assertEqual(raw.release_generation[LB_BUTTON], 0)
                        self.assertEqual(writes, [("move", side), ("hold", side)])
                        neutral = sample(shoulder(LB_BUTTON, 0), shoulder(RB_BUTTON, 0),
                                         stick(1, 0), stick(2, 1))
                        self.assertTrue(protocol.unpack(neutral)[1].physical_neutral)
                        queued_motion = sample(shoulder(LB_BUTTON, 1), stick(1, 1))
                        connection.pending.append(queued_motion)
                        yield neutral
                        self.assertEqual(writes, [("move", side), ("hold", side)])
                        yield queued_motion
                        self.assertEqual(writes, [("move", side), ("hold", side)])
                        yield sample()
                        yield b""

                    connection = QueuedConnection(frames())
                    session = bridge.SdkSession(FakeRobot().sdk, clock=lambda: now[0],
                                                arm_factory=lambda *_: Arms(), log=lambda _: None)
                    bridge.serve_sdk(connection, session, lambda: now[0], arm_expiry_local=True)
                    self.assertEqual(writes,
                                     [("move", side), ("hold", side), ("move", side), ("hold", side)])

    def test_raw_point_queue_accepts_new_edge_without_stopping_arm_and_cancels_only_the_tool(self):
        """原始短拨和松扳机经过 v5 队列，真正松肩才完整保持当前臂。"""
        from galbot_joy_device_guard import B_BUTTON, LB_BUTTON, X_BUTTON, Y_BUTTON
        from test_galbot_standalone_input import StandaloneInputTest, shoulder, stick, tap

        for side, selector in ((protocol.ARM_LEFT, X_BUTTON), (protocol.ARM_RIGHT, B_BUTTON)):
            with self.subTest(side=side):
                trace = StandaloneInputTest()
                trace.configure(arm_points=True)
                writes = []
                point_ids = []

                def packet(*events):
                    """从真实 joydev 事件组装原始快照，并经父入口门禁打包。"""
                    command = trace.step(*events)
                    return protocol.pack(trace.now, command), command

                class Arms:
                    """Probe the receiver contract while an earlier authorized point is busy."""

                    def __init__(self):
                        """Start without arm or gripper ownership."""
                        self.active = 0
                        self.tool = False

                    def prepare(self):
                        """Leave initialization read-only."""

                    def drive(self, command, verify_current, *, verify_tool=None):
                        """During point preparation, receive a grip release and later point."""
                        verify_current()
                        if command.point_id and not self.active:
                            release, centered = packet(stick(1, 0), stick(2, 1))
                            later, second = packet(stick(4, -1))
                            self.assert_kept_point(command, centered, second)
                            point_ids.extend((command.point_id, second.point_id))
                            connection.pending.extend((release, later))
                            verify_current()
                            self.active = command.point_id
                            writes.append(("pose", command.arm, command.point_id))
                        elif command.point_id and command.point_id != self.active:
                            writes.append(("busy_drop", command.arm, command.point_id))
                        if command.gripper:
                            (verify_tool or verify_current)()
                            self.tool = True
                            writes.append(("grip", command.arm))
                        else:
                            self.stop_tool()

                    @staticmethod
                    def assert_kept_point(command, centered, second):
                        """Verify center keeps authorization and the next legitimate edge is new."""
                        if centered.point_id != command.point_id or second.point_id <= centered.point_id:
                            raise AssertionError("point edge lost its original identifier")

                    def stop_tool(self):
                        """Freeze the current opening only, without affecting an active point."""
                        if self.tool:
                            writes.append(("tool_hold", side))
                        self.tool = False

                    def stop(self):
                        """Hold the owned pose only for a real scoped interruption."""
                        self.stop_tool()
                        if self.active:
                            writes.append(("pose_hold", side))
                        self.active = 0

                def frames():
                    """Provide valid grip while LB is held, then a point and eventual LB release."""
                    yield packet()[0]
                    yield packet(tap(Y_BUTTON))[0]
                    yield packet(tap(selector))[0]
                    yield packet(shoulder(LB_BUTTON, 1), stick(2, -1))[0]
                    yield packet(stick(1, 1))[0]
                    # The regular transport advances after the dynamic drain has delivered the new id.
                    yield packet(stick(4, 0), shoulder(LB_BUTTON, 0))[0]
                    yield b""

                connection = QueuedConnection(frames())
                session = bridge.SdkSession(FakeRobot().sdk, clock=lambda: trace.now,
                                            arm_factory=lambda *_: Arms(), log=lambda _: None)
                bridge.serve_sdk(connection, session, lambda: trace.now, arm_expiry_local=True)
                self.assertEqual(connection.sent, [protocol.SDK_READY])
                self.assertEqual(writes, [("grip", side), ("pose", side, point_ids[0]),
                                          ("tool_hold", side), ("busy_drop", side, point_ids[1]),
                                          ("pose_hold", side)])

    def test_expired_point_cannot_be_replayed_with_new_sample_time_after_release_batch(self):
        """过期恢复批只解锁，回中后的后续新采样也不能续订已经被屏蔽的旧点。"""
        now = [1_000]
        writes = []
        arm = protocol.ARM_LEFT

        class Arms:
            """Trace routed point identifiers at the actual child ingress."""

            def prepare(self):
                """Keep fake preparation read-only."""

            def drive(self, command, verify_current):
                """Record only writes authorized after queue and freshness checks."""
                verify_current()
                writes.append(command.point_id)

            def stop(self):
                """No physical hold for this ingress-only probe."""

        def frames():
            """Expire one point, release with a coalesced tap, then re-tap after the fence."""
            zero = protocol.Command(1, protocol.MODE_ARM, arm, physical_neutral=True)
            yield protocol.pack(now[0], zero)
            now[0] += 50_000_000
            point = replace(zero, enabled=True, physical_neutral=False, linear=(0.030, 0, 0),
                            point_id=now[0])
            yield protocol.pack(now[0], point)
            now[0] += protocol.COMMAND_TIMEOUT_NS
            yield protocol.pack(point.point_id + 1, point)
            now[0] += 50_000_000
            rearm = replace(zero, epoch=2)
            zero_packet = protocol.pack(now[0], rearm)
            now[0] += 50_000_000
            frozen = replace(point, epoch=2, point_id=now[0])
            connection.pending.append(protocol.pack(now[0], frozen))
            yield zero_packet
            now[0] += 50_000_000
            yield protocol.pack(now[0], frozen)
            now[0] += 50_000_000
            yield protocol.pack(now[0], replace(frozen, point_id=now[0]))
            yield b""

        connection = QueuedConnection(frames())
        session = bridge.SdkSession(FakeRobot().sdk, clock=lambda: now[0],
                                    arm_factory=lambda *_: Arms(), log=lambda _: None)
        bridge.serve_sdk(connection, session, lambda: now[0], arm_expiry_local=True)
        self.assertEqual(writes, [50_001_000, 550_001_000])

    def test_idle_no_usb_cancels_without_rearming_or_restarting_transport(self):
        """取消心跳多次跨过 300 ms 仍待命，只有新鲜真零授权后才运动。"""
        fake = FakeRobot()
        ready = 10_000_000
        tick = 50_000_000
        times = [ready] + [ready + index * tick for index in range(1, 15)]
        cancellation = protocol.pack(0, protocol.Command(), False)
        packets = [cancellation] * 11 + [
            planar_packet(times[12], 0.15), planar_packet(times[13]),
            planar_packet(times[14], 0.10), b"",
        ]
        wall_ticks = iter(times)
        last = [ready]

        def clock():
            """给 SDK 处理循环和命令发送阶段使用同一单调时刻。"""
            last[0] = next(wall_ticks)
            return last[0]

        session = bridge.SdkSession(fake.sdk, clock=lambda: last[0])
        bridge.serve_sdk(FakeConnection(packets), session, clock)
        self.assertEqual([call for call in fake.calls if call[0] == "velocity"],
                         [("velocity", [0.10, 0, 0], [0, 0, 0], 0.0)])

    def test_ros_cancels_stale_zero_without_republishing_it_as_fresh(self):
        """等待 USB 和 Joy 超时均给独立进程发仅撤销的输运心跳。"""
        packets = []
        worker = SimpleNamespace(check=lambda: True,
                                 send=lambda cmd, stamp, live: packets.append((cmd, stamp, live)))
        steady = [1_000_000_000]
        wall = [WALL_NS]
        node = bridge.BaseBridge(False, lambda: worker, lambda: steady[0],
                                 wall_clock=lambda: wall[0])
        node.tick()
        node.receive(body(stamp_ns=0))
        node.receive(body(stamp_ns=WALL_NS - bridge.COMMAND_TIMEOUT_NS))
        self.assertEqual(packets, [(protocol.Command(), 0, False)] * 2)
        node.receive(body(stamp_ns=WALL_NS))
        self.assertEqual(packets[-1], (protocol.Command(), steady[0], True))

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
            for command in ((0.10, 0.05, 0.01, 0.0), protocol.ZERO4, (-0.15, 0.0, 0.0, 0.0)):
                sender.send(body_packet(time.monotonic_ns(), *command))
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
            commands = ((1, (0.10, 0.05, 0.01, 0.10)), (2, protocol.ZERO4),
                        (3, (0.10, 0.05, 0.01, 0.30)))
            for stamp, command in commands:
                sender.send(body_packet(stamp, *command))
            packet = receiver.recv(bridge.PACKET.size + 1)
            sample_ns, command, zero_ns, live, crossed, revoked, _, _ = bridge.newest_command(
                receiver, packet, 0,
            )
            self.assertFalse(revoked)
            self.assertEqual((sample_ns, command.body, zero_ns, live, crossed),
                             (3, protocol.ZERO4, 2, True, False))


    def exercise_arm_socket(self, command, updates, *, owned=False, recover=None,
                            delay_ms=20, inject_at="plan", expected_error=None,
                            capture_close=False, followed=False):
        """Inject real sequenced packets during an operation or before the next batch read."""
        from test_galbot_arm_control import NativeArmRobot, NativePlanner, fake_sdk

        tool_feedback_reads = []

        class Robot(NativeArmRobot):
            """Supply the bridge lifecycle without any hardware."""

            def init(self, _components):
                return True

            def is_running(self):
                return True

            def request_shutdown(self):
                pass

            def wait_for_shutdown(self):
                pass

            def destroy(self):
                pass

            def get_gripper_state(self, side):
                if inject_at == "grip":
                    inject_updates()
                feedback = super().get_gripper_state(side)
                tool_feedback_reads.append((side, feedback.width, feedback.timestamp_ns))
                return feedback

            def set_gripper_command(self, *args, **kwargs):
                status = super().set_gripper_command(*args, **kwargs)
                first_grip.set()
                return status

        neutral_processed, first_grip, updates_sent, idle = (Event() for _ in range(4))
        recovery_events = None
        robot, planner = Robot(), NativePlanner()
        sdk = fake_sdk(planner)
        sdk.GalbotRobot = SimpleNamespace(get_instance=lambda _machine: robot)
        now = [1_000_000_000]
        sender, receiver = socket.socketpair(type=socket.SOCK_SEQPACKET)

        class Session(bridge.SdkSession):
            """Notify the test when the first genuine neutral frame has been processed."""

            def stop(self):
                super().stop()
                neutral_processed.set()

        class ObservedSocket:
            """Observe a real socket's next idle wait after the injected packets."""

            def __getattr__(self, name):
                return getattr(receiver, name)

            def recv(self, size):
                if inject_at == "batch" and first_grip.is_set() and receiver.gettimeout():
                    inject_updates()
                try:
                    packet = receiver.recv(size)
                    events = recovery_events
                    if packet and events is not None:
                        events[0].set()
                    return packet
                except socket.timeout:
                    events = recovery_events
                    if events is None and updates_sent.is_set():
                        idle.set()
                    elif events is not None and events[0].is_set():
                        events[1].set()
                    raise

        def send_recovery():
            """Wait for this particular packet to be consumed before observing native writes."""
            nonlocal recovery_events
            read, processed = recovery_events = Event(), Event()
            now[0] += 60_000_000
            sender.sendall(protocol.pack(now[0], recover))
            self.assertTrue(processed.wait(2))
            self.assertTrue(read.is_set())

        def inject_updates():
            """Queue an ordinary update first and all later changes while native work is pending."""
            if updates_sent.is_set():
                return
            if owned and not first_grip.is_set():
                return
            now[0] += delay_ms * 1_000_000
            if followed:
                robot.position = 0.001
            for update, live in updates:
                sender.sendall(protocol.pack(now[0] if live else 0, update, live))
            updates_sent.set()

        if inject_at == "plan":
            planner.collision_hook = inject_updates
        elif inject_at == "switch":
            robot.switch_hook = inject_updates
        elif inject_at == "submit":
            robot.submit_hook = inject_updates
        elif inject_at == "status":
            robot.execution_hook = inject_updates
        session = Session(lambda: sdk, clock=lambda: now[0], log=lambda _: None,
                          wall_clock=lambda: robot.ns, arm_factory=legacy_arm_factory)
        env = {"GALBOT_JOY_ARM_BACKEND": "ik_pvt"}
        with patch.dict(os.environ, env), sender, receiver, ThreadPoolExecutor(max_workers=1) as pool:
            sender.settimeout(2)
            future = pool.submit(bridge.serve_sdk, ObservedSocket(), session, lambda: now[0])
            future.add_done_callback(lambda _: idle.set())
            try:
                self.assertEqual(sender.recv(len(bridge.SDK_READY)), bridge.SDK_READY)
                sender.sendall(protocol.pack(now[0], command.stopped()))
                self.assertTrue(neutral_processed.wait(2))
                sender.sendall(protocol.pack(now[0], command))
                if owned and inject_at != "batch":
                    self.assertTrue(first_grip.wait(2))
                    now[0] += 250_000_000
                    sender.sendall(protocol.pack(now[0], command))
                self.assertTrue(idle.wait(2))
                if capture_close:
                    sender.close()
                    future.result(timeout=2)
                writes = list(robot.writes)
                if recover:
                    grip_reads_before = len(tool_feedback_reads)
                    robot.ns += 60_000_000
                    send_recovery()
                    if owned and recover.gripper < 0:
                        # Confirm the old sample was read, but authorized only arm recovery.
                        stale_end = len(robot.writes)
                        grasp, = [entry for entry in writes if entry[0] == "grip"]
                        self.assertEqual(tool_feedback_reads[grip_reads_before:],
                                         [(grasp[1], 0.05, robot.gripper.timestamp_ns)])
                        self.assertEqual([op for op, *_ in robot.writes[len(writes):stale_end]],
                                         ["trajectory"])
                        # Model completion of the retained grasp before supplying new feedback.
                        robot.gripper.width = grasp[2]
                        robot.gripper.is_moving = False
                        robot.ns += 60_000_000
                        robot.gripper.timestamp_ns = robot.ns
                        send_recovery()
                        fresh, = [entry for entry in robot.writes[stale_end:] if entry[0] == "grip"]
                        self.assertEqual(fresh[1], grasp[1])
                        self.assertAlmostEqual(fresh[2], grasp[2] + recover.gripper * 0.25)
                    return writes, list(robot.writes)
                return writes
            finally:
                sender.close()
                if expected_error:
                    with self.assertRaisesRegex(RuntimeError, expected_error):
                        future.result(timeout=2)
                else:
                    future.result(timeout=2)

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_arm_pending_cancellation_precedes_first_controller_and_grip_write(self):
        """A normal update before a stop cannot hide the stop inside the native planning call."""
        active = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                  linear=(0.005, 0, 0), gripper=0.005)
        for stop, live in (
            (active.stopped(), False),
            (protocol.Command(2, protocol.MODE_ARM, protocol.ARM_LEFT), True),
            (protocol.Command(2, protocol.MODE_ARM, protocol.ARM_RIGHT), True),
            (protocol.Command(2), True),
            (protocol.Command(2, protocol.MODE_ARM, protocol.ARM_LEFT,
                              rotation_mode=True), True),
            (active.stopped(), True),
            (protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                              gripper=0.005), True),
            (protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                              linear=(-0.005, 0, 0), gripper=0.005), True),
            (protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                              linear=(0.005, 0, 0), gripper=-0.005), True),
        ):
            with self.subTest(stop=stop, live=live):
                later = protocol.Command(stop.epoch, protocol.MODE_ARM, stop.arm, True,
                                         linear=active.linear, gripper=active.gripper)
                updates = [(active, True), (stop, live)]
                if later.scope == stop.scope:
                    updates.append((later, True))
                writes = self.exercise_arm_socket(active, updates)
                self.assertEqual(writes, [])

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_arm_pending_boundary_holds_only_owned_scope_and_preserves_grasp(self):
        """The already owned right arm holds, with no extra pose or close command."""
        active = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True,
                                  linear=(0.005, 0, 0), gripper=-0.005)
        release = protocol.Command(2, protocol.MODE_ARM, protocol.ARM_RIGHT)
        pressed = protocol.Command(2, protocol.MODE_ARM, protocol.ARM_RIGHT, True,
                                   linear=active.linear, gripper=active.gripper)
        writes, recovered = self.exercise_arm_socket(active,
            [(active, True), (release, True), (pressed, True)], owned=True, recover=pressed)
        self.assertEqual([op for op, *_ in writes],
                         ["switch", "trajectory", "grip", "pose"])
        groups = writes[-1][1].target_group_trajectory_map
        self.assertEqual(tuple(groups), ("right_arm",))
        hold = groups["right_arm"]
        self.assertTrue(all(joint.velocity == 0.0 and joint.position == 0.0
                            for joint in hold.group_commands[0].joint_commands))
        self.assertEqual([op for op, *_ in recovered[len(writes):]], ["trajectory", "grip"])

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_arm_pending_same_direction_does_not_abort_the_motion(self):
        """Compatible live input leaves time for planning and preserves the pending packet."""
        active = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                  linear=(0.005, 0, 0), gripper=0.005)
        compatible = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                      linear=(0.003, 0, 0), gripper=0.005)
        writes = self.exercise_arm_socket(active, [(compatible, True)], delay_ms=60)
        self.assertEqual([op for op, *_ in writes], ["switch", "trajectory", "grip"])


    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_arm_pending_stop_while_switching_allows_only_measured_hold(self):
        """A stop during the native switch allows cleanup on return, but no motion send."""
        active = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                  linear=(0.005, 0, 0))
        updates = [(active, True), (active.stopped(), True)]
        writes = self.exercise_arm_socket(active, updates, inject_at="switch")
        self.assertEqual([op for op, *_ in writes], ["switch", "pose"])
        groups = writes[-1][1].target_group_trajectory_map
        self.assertEqual(tuple(groups), ("left_arm",))
        hold = groups["left_arm"]
        self.assertTrue(all(joint.position == 0.0 for joint in hold.group_commands[0].joint_commands))

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_release_during_native_submit_holds_without_sending_gripper_goal(self):
        """A release queued during submission must be seen before the next native write."""
        active = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                  linear=(0.005, 0, 0), gripper=-0.005)
        writes = self.exercise_arm_socket(active, [(active.stopped(), True)], inject_at="submit")
        self.assertEqual([op for op, *_ in writes], ["switch", "trajectory", "pose"])
        group, = writes[-1][1].target_group_trajectory_map
        self.assertEqual(group, "left_arm")

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_release_during_status_query_and_eof_hold_only_once(self):
        """Even a completed status cannot release a newer segment after a queued cancel and EOF."""
        active = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_RIGHT, True,
                                  linear=(0.005, 0, 0), gripper=-0.005)
        writes = self.exercise_arm_socket(active, [(active.stopped(), True)], owned=True,
                                         inject_at="status", capture_close=True)
        self.assertEqual([op for op, *_ in writes], ["switch", "trajectory", "grip", "pose"])
        group, = writes[-1][1].target_group_trajectory_map
        self.assertEqual(group, "right_arm")

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_arm_pending_gripper_stop_cannot_rearm_on_same_batch_zero(self):
        """A genuine zero behind a transport cancellation cannot rearm its batch or the next move."""
        active = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True, gripper=0.005)
        next_move = protocol.Command(2, protocol.MODE_ARM, protocol.ARM_LEFT, True, gripper=0.005)
        updates = [(active, True), (active.stopped(), False),
                   (next_move.stopped(), True), (next_move, True)]
        writes, recovered = self.exercise_arm_socket(active, updates, recover=next_move,
                                                    inject_at="grip")
        self.assertEqual(writes, [])
        self.assertEqual(recovered, [])


    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_arm_pending_fresh_update_does_not_renew_expired_original(self):
        """A new compatible packet cannot extend the 300 ms deadline of a slow plan."""
        active = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                  linear=(0.005, 0, 0))
        writes = self.exercise_arm_socket(active, [(active, True)], delay_ms=300,
                                          expected_error="发送前指令已超时")
        self.assertEqual(writes, [])


    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_arm_first_drain_latches_active_component_release_or_reversal(self):
        """A partial stop in the initial drain must hold before any later stable input moves."""
        active = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                  linear=(0.005, 0.005, 0), gripper=-0.005)
        reversed_x = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                      linear=(-0.005, 0.005, 0), gripper=-0.005)
        halted_x = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                    linear=(0, 0.005, 0), gripper=-0.005)
        for updates in ((reversed_x,), (reversed_x, active), (halted_x, active)):
            with self.subTest(updates=updates):
                writes, recovered = self.exercise_arm_socket(
                    active, [(command, True) for command in updates],
                    inject_at="batch", owned=True, delay_ms=60, recover=reversed_x,
                )
                self.assertEqual([op for op, *_ in writes],
                                 ["switch", "trajectory", "grip", "pose"])
                groups = writes[-1][1].target_group_trajectory_map
                self.assertEqual(tuple(groups), ("left_arm",))
                hold = groups["left_arm"]
                self.assertTrue(all(joint.position == 0.0
                                    for joint in hold.group_commands[0].joint_commands))
                self.assertEqual([op for op, *_ in recovered[len(writes):]], ["trajectory", "grip"])

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_arm_first_drain_gripper_release_freezes_opening_and_stops_owned_pose(self):
        """A short gripper release with a still-deflected stick freezes the tool and holds the arm."""
        active = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                  linear=(0.005, 0, 0), gripper=0.005)
        released_grip = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                         linear=active.linear)
        writes = self.exercise_arm_socket(
            active, [(released_grip, True), (active, True)], inject_at="batch",
            owned=True, delay_ms=60,
        )
        self.assertEqual([op for op, *_ in writes],
                         ["switch", "trajectory", "grip", "pose", "grip"])
        self.assertGreater(writes[2][2], 0.05)
        self.assertEqual(writes[-1], ("grip", "left_gripper", 0.05, 0.005, 5.0, False))

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_arm_first_drain_same_direction_keeps_active_scope(self):
        """A compatible frame in the next drain continues motion without a hold or a new switch."""
        active = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                  linear=(0.005, 0.005, 0), gripper=-0.005)
        compatible = protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True,
                                      linear=(0.002, 0.003, 0), gripper=-0.005)
        writes = self.exercise_arm_socket(active, [(compatible, True)], inject_at="batch",
                                          owned=True, delay_ms=220, followed=True)
        self.assertEqual([op for op, *_ in writes], ["switch", "trajectory", "grip", "trajectory"])


class StandaloneBodyTest(unittest.TestCase):
    """以独立 SDK 子进程入口检查准备、发布、待收帧与清理的时序。"""

    def setUp(self):
        """从启用躯干、禁用机械臂的替身和可控单调时钟开始。"""
        self.robot = FakeRobot()
        self.now = 100
        env = patch.dict(os.environ, {"GALBOT_JOY_ARM_BACKEND": "disabled"})
        env.start()
        self.addCleanup(env.stop)

    def session(self, enabled=True):
        """创建和实际子进程使用相同的受限执行会话。"""
        return BaseOnlySession(self.robot.sdk, clock=lambda: self.now, log=lambda _: None,
                               torso_enabled=enabled)

    def serve(self, connection, enabled=True):
        """执行握手、命令循环及显式清理，使用独立入口的队列策略。"""
        session = self.session(enabled)
        bridge.serve_sdk(connection, session, lambda: self.now,
                         validate_command=session.validate_command,
                         apply_body=session.apply_buffered_body if enabled else None)

    def test_native_height_preparation_stops_previous_base_and_then_places_target(self):
        """只升降也显式选腿高控制器，发布厂家原生 task 后才恢复本帧底盘。"""
        self.serve(FakeConnection([
            planar_packet(100), planar_packet(100, 0.05),
            body_packet(100, 0.08, 0.0, 0.01, 0.12), b"",
        ]))
        names = [call[0] for call in self.robot.calls]
        self.assertEqual(names, ["instance", "init", "velocity", "stop", "switch", "tf",
                                 "height_task", "velocity", "stop", "clear", "shutdown",
                                 "wait", "destroy"])
        self.assertEqual(self.robot.calls[4], ("switch", "leg_height_ctrl"))
        task = self.robot.calls[6][1].target_task_trajectory_map["leg_height"]
        self.assertEqual((task.group_names, task.subtask_names), (["leg"], ["leg_height_task"]))
        self.assertEqual(vars(task.target_config), dict(target_data="frame", target_type="priority",
                                                       target_sampling="scurve"))
        command, = task.task_commands
        frame, = command.subtask_commands
        self.assertEqual(command.time_from_start_s, 0.5)
        self.assertEqual((frame.header.frame_id, frame.body_frame_id, frame.reference_frame_id),
                         ("group_base", "head_base_link", "base_link"))
        self.assertEqual(frame.pose.position[:2], [0.0, 0.0])
        self.assertAlmostEqual(frame.pose.position[2], 1.415)
        self.assertEqual(frame.pose.orientation, [0.0, 0.0, 0.0, 1.0])
        self.assertEqual(self.robot.calls[7], ("velocity", [0.08, 0, 0], [0, 0, 0.12], 0.0))

    def test_normal_axis_and_shoulder_releases_clear_only_their_active_targets(self):
        """右杆分轴回中独立 CLEAR，RB 松开后 LB 可继续行驶。"""
        self.serve(FakeConnection([
            planar_packet(100), body_packet(100, 0.05, 0.1, 0.01, 0.0),
            body_packet(100, 0.05, 0.0, 0.01, 0.0), planar_packet(100, 0.05), b"",
        ]))
        motion = [call for call in self.robot.calls if call[0] in ("velocity", "clear", "stop")]
        driving = ("velocity", [0.05, 0, 0], [0, 0, 0.0], 0.0)
        self.assertEqual(motion, [driving, ("clear", {}, {"leg": 2}), driving,
                                  ("clear", {"leg_height": 2}, {}), driving, ("stop",)])

    def test_periodic_torso_feedback_does_not_stop_continuously_held_base(self):
        """完成首个腿高切换后，两个躯干更新周期之间底盘无需停车。"""
        def packets():
            """按两次 250 ms 间隔发送同时按住两肩的移动样本。"""
            yield planar_packet(self.now)
            yield body_packet(self.now, 0.05, 0.1, 0.01, 0.20)
            self.now += torso.UPDATE_NS
            yield body_packet(self.now, 0.05, 0.1, 0.01, 0.20)
            yield b""

        self.serve(FakeConnection(packets()))
        names = [call[0] for call in self.robot.calls]
        self.assertEqual(names, ["instance", "init", "switch", "tf", "height_task", "joints",
                                 "waist", "velocity", "tf", "height_task", "joints", "waist",
                                 "velocity", "stop", "clear", "shutdown", "wait", "destroy"])

    def test_release_while_switching_does_not_publish_stale_height_or_stop_held_left(self):
        """切换返回时拒绝同批松 RB 后恢复的旧高度，仍接收左杆。"""
        connection = QueuedConnection([
            planar_packet(100), planar_packet(100, 0.05),
            body_packet(100, 0.05, 0.0, 0.01, 0.0), b"",
        ])
        switch = self.robot.switch_controller

        def release(name):
            """把松键和重新请求都安排在阻塞切换的返回前。"""
            self.assertEqual(self.robot.calls[-1], ("stop",))
            connection.pending.extend([planar_packet(100, 0.06),
                                       body_packet(100, 0.06, 0.0, 0.01, 0.0)])
            return switch(name)

        self.robot.switch_controller = release
        self.serve(connection)
        self.assertEqual([call[0] for call in self.robot.calls], [
            "instance", "init", "velocity", "stop", "switch", "velocity", "stop",
            "shutdown", "wait", "destroy",
        ])
        self.assertEqual(self.robot.calls[5], ("velocity", [0.06, 0, 0], [0, 0, 0.0], 0.0))

    def test_reversal_and_restore_during_tf_leave_no_height_target_in_buffered_batch(self):
        """只有反向帧、没有零帧时也撤销正在准备的高度。"""
        connection = QueuedConnection([
            planar_packet(100), body_packet(100, 0.0, 0.0, 0.01, 0.0), b"",
        ])
        get_transform = self.robot.get_transform

        def reverse_height(*args):
            """在 TF 调用中注入反向再恢复原向的两帧。"""
            connection.pending.extend([body_packet(100, 0.0, 0.0, -0.01, 0.0),
                                       body_packet(100, 0.0, 0.0, 0.01, 0.0)])
            return get_transform(*args)

        self.robot.get_transform = reverse_height
        self.serve(connection)
        self.assertEqual([call[0] for call in self.robot.calls],
                         ["instance", "init", "switch", "tf", "shutdown", "wait", "destroy"])

    def test_left_release_during_tf_preserves_right_without_consuming_throttle(self):
        """无效旧候选不更新节流，左侧撤销后缓冲的右侧双轴可立即继续。"""
        connection = QueuedConnection([
            planar_packet(100), body_packet(100, 0.05, 0.1, 0.01, 0.20), b"",
        ])
        get_transform = self.robot.get_transform

        def release_left(*args):
            """第一份反馈返回前松开左肩，右侧保持双轴动作。"""
            if not any(call[0] == "tf" for call in self.robot.calls):
                connection.pending.append(body_packet(100, 0, 0.1, 0.01, 0))
            return get_transform(*args)

        self.robot.get_transform = release_left
        self.serve(connection)
        self.assertEqual([call[0] for call in self.robot.calls], [
            "instance", "init", "switch", "tf", "tf", "height_task", "joints", "waist",
            "clear", "shutdown", "wait", "destroy",
        ])

    @unittest.skipUnless(sys.platform == "linux", "需要 Linux SOCK_SEQPACKET")
    def test_real_socket_rb_release_during_transform_never_sends_target(self):
        """原生套接字在 TF 阻塞窗口收进松 RB 帧，随后无非零 SDK 写入。"""
        waiting = Event()
        drained_release = Event()
        reading_tf = Event()
        finish_tf = Event()
        sender, receiver = socket.socketpair(type=socket.SOCK_SEQPACKET)
        get_transform = self.robot.get_transform

        class ObservedSocket:
            """用真实套接字读写，标记首个真实零已经经过初始门禁。"""

            def __init__(self):
                """仅记录已开始的阻塞读取次数。"""
                self.completed_reads = 0

            def __getattr__(self, name):
                """除接收观察点外，原样调用实际套接字操作。"""
                return getattr(receiver, name)

            def recv(self, maximum):
                """让测试线程在 SDK 循环处理完首个零帧后再发运动。"""
                blocking = receiver.gettimeout() != 0.0
                if blocking:
                    if self.completed_reads == 1:
                        waiting.set()
                    if self.completed_reads == 2:
                        drained_release.set()
                packet = receiver.recv(maximum)
                if blocking:
                    self.completed_reads += 1
                return packet

        def pause_transform(*args):
            """模拟 SDK 尚在读取反馈的窗口，等待外部送入松肩帧。"""
            reading_tf.set()
            if not finish_tf.wait(2.0):
                raise AssertionError("测试未释放 TF 等待")
            return get_transform(*args)

        self.robot.get_transform = pause_transform
        with sender, receiver, ThreadPoolExecutor(max_workers=1) as executor:
            sender.settimeout(2.0)
            future = executor.submit(self.serve, ObservedSocket())
            try:
                self.assertEqual(sender.recv(len(bridge.SDK_READY) + 1), bridge.SDK_READY)
                sender.sendall(planar_packet(100))
                self.assertTrue(waiting.wait(2.0))
                sender.sendall(body_packet(100, 0, 0.1, 0.01, 0))
                self.assertTrue(reading_tf.wait(2.0))
                sender.sendall(planar_packet(100))
                finish_tf.set()
                self.assertTrue(drained_release.wait(2.0))
                sender.shutdown(socket.SHUT_WR)
                future.result(2.0)
            finally:
                finish_tf.set()
                sender.close()
        self.assertEqual([call[0] for call in self.robot.calls],
                         ["instance", "init", "switch", "tf", "shutdown", "wait", "destroy"])

    def test_input_failure_or_eof_during_feedback_blocks_all_writes(self):
        """接收器取消心跳和传输 EOF 都阻止等待反馈的目标及同帧底盘。"""
        cancel = protocol.pack(0, protocol.Command(), False)
        for pending in (cancel, b""):
            with self.subTest(pending=pending):
                self.robot = FakeRobot()
                connection = QueuedConnection([
                    planar_packet(100), body_packet(100, 0.10, 0.10, 0.01, 0.20), b"",
                ])
                read = self.robot.get_transform

                def disconnect(*args):
                    """在反馈读取快返回时取消当前接收器连接。"""
                    connection.pending.append(pending)
                    return read(*args)

                self.robot.get_transform = disconnect
                self.serve(connection)
                self.assertEqual([call[0] for call in self.robot.calls],
                                 ["instance", "init", "switch", "tf", "shutdown", "wait", "destroy"])

    def test_new_same_direction_input_never_renews_original_deadline_after_tf(self):
        """原采样恰满 300 ms 时禁止发布，队列里同方向新包不续期。"""
        connection = QueuedConnection([
            planar_packet(100), body_packet(100, 0.0, 0.0, 0.01, 0.0), b"",
        ])
        get_transform = self.robot.get_transform

        def expire(*args):
            """推进单调时钟到硬时限，再插入同向的真正新样本。"""
            self.now += protocol.COMMAND_TIMEOUT_NS
            connection.pending.append(body_packet(self.now, 0, 0, 0.01, 0))
            return get_transform(*args)

        self.robot.get_transform = expire
        with self.assertRaisesRegex(RuntimeError, "发送前指令已超时"):
            self.serve(connection)
        self.assertEqual([call[0] for call in self.robot.calls],
                         ["instance", "init", "switch", "tf", "shutdown", "wait", "destroy"])

    def test_waist_canceled_during_joint_read_does_not_latch_q5(self):
        """未发布的腰部候选不得锁存旧 q5，下一次激活重新取实测反馈。"""
        def packets():
            """提供一批取消后、超过腰部节流期限的新鲜命令。"""
            yield planar_packet(100)
            yield body_packet(100, 0, 0.1, 0, 0)
            self.now += torso.UPDATE_NS
            self.robot.joints["leg_joint5"] = 0.03
            yield body_packet(self.now, 0, 0.1, 0, 0)
            yield b""

        connection = QueuedConnection(packets())
        get_joints = self.robot.get_joint_states

        def release(*args, **kwargs):
            """首个关节反馈返回前让右杆回中。"""
            if not any(call[0] == "joints" for call in self.robot.calls):
                connection.pending.append(planar_packet(100))
            return get_joints(*args, **kwargs)

        self.robot.get_joint_states = release
        self.serve(connection)
        target, = [call[1] for call in self.robot.calls if call[0] == "waist"]
        group = target.target_group_trajectory_map["leg"]
        self.assertEqual(group.group_commands[0].joint_commands[1].position, 0.03)

    def test_queue_rejects_selected_and_coalesced_unapproved_routes(self):
        """即使非法帧在批次内被合法 BASE 覆盖，SDK 仍拒绝执行。"""
        commands = (protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT),
                    protocol.Command(1, protocol.MODE_ARM, protocol.ARM_LEFT, True, gripper=0.01))
        for enabled, rejected in ((True, commands[0]), (True, commands[1]),
                                  (False, protocol.Command(enabled=True, body=(0, 0, 0.01, 0)))):
            with self.subTest(enabled=enabled, rejected=rejected):
                self.robot = FakeRobot()
                connection = QueuedConnection([b""])
                connection.pending.extend([planar_packet(100), protocol.pack(100, rejected),
                                           planar_packet(100, 0.05)])
                with self.assertRaisesRegex(ValueError, "未授权的执行器指令"):
                    self.serve(connection, enabled)
                self.assertEqual([call[0] for call in self.robot.calls],
                                 ["instance", "init", "shutdown", "wait", "destroy"])


class TorsoTest(unittest.TestCase):
    """验证局部高度目标和 TF 门禁。"""

    def test_up_down_targets_are_local_and_rate_limited(self):
        """前瞻最高 5 mm，第二条目标须新读当前高度并等 250 ms。"""
        fake = FakeRobot()
        steady, wall = [0], 1_000_000_000_000
        fake.now = lambda: wall
        driver = torso.TorsoController(fake, fake.sdk(), lambda: steady[0], lambda: wall)
        driver.move(0.02, 0.0, lambda: None)
        self.assertEqual(fake.calls[0], ("tf", "base_link", "head_base_link", 0, 50))
        self.assertEqual(fake.calls[1], ("height", 1.41 + 0.005, 0.5, False))
        steady[0] = torso.UPDATE_NS - 1
        driver.move(0.02, 0.0, lambda: None)
        self.assertEqual(len(fake.calls), 2)
        steady[0] = torso.UPDATE_NS
        fake.pose[2] = 1.40
        driver.move(-0.01, 0.0, lambda: None)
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
            (level, wall - torso.FEEDBACK_MAX_AGE_NS),
            (level, wall + torso.FEEDBACK_FUTURE_TOLERANCE_NS + 1),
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
                    driver.move(0.01, 0.0, lambda: None)
                driver.stop()
                self.assertEqual([call[0] for call in fake.calls], ["tf"])

    def test_pure_yaw_does_not_count_as_tilt(self):
        """偏航改变时，躯干竖直方向仍允许升降。"""
        wall = 1_000_000_000_000
        pose = [0.0, 0.0, 1.41, 0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)]
        self.assertEqual(torso.measured_height((pose, wall), wall), 1.41)

    def test_waist_commands_have_native_shape_and_hold_q5_until_release(self):
        """转腰只构造两个原生关节位置，换向继续保持 q5，松键后重新锁存。"""
        fake = FakeRobot()
        steady, wall = [0], 1_000_000_000_000
        fake.now = lambda: wall
        driver = torso.TorsoController(fake, fake.sdk(), lambda: steady[0], lambda: wall)
        driver.move(0.0, 0.20, lambda: None)
        self.assertEqual([call[0] for call in fake.calls], ["switch", "tf", "joints", "waist"])
        target = fake.calls[3][1]
        self.assertEqual(target.target_task_trajectory_map, {})
        self.assertEqual(list(target.target_group_trajectory_map), ["leg"])
        group = target.target_group_trajectory_map["leg"]
        self.assertEqual(group.joint_names, ["leg_joint4", "leg_joint5"])
        self.assertEqual(vars(group.target_config), dict(target_data="position",
                                                         target_type="priority",
                                                         target_sampling="scurve"))
        command, = group.group_commands
        self.assertEqual(command.time_from_start_s, 0.50)
        self.assertAlmostEqual(command.joint_commands[0].position, -0.15)
        self.assertEqual(command.joint_commands[1].position, 0.01)

        steady[0] = torso.UPDATE_NS - 1
        driver.move(0.0, -0.10, lambda: None)
        self.assertEqual(len(fake.calls), 4)
        steady[0] += 1
        fake.joints.update(leg_joint4=0.20, leg_joint5=0.08)
        driver.move(0.0, -0.10, lambda: None)
        reverse = fake.calls[-1][1].target_group_trajectory_map["leg"].group_commands[0]
        self.assertAlmostEqual(reverse.joint_commands[0].position, 0.15)
        self.assertEqual(reverse.joint_commands[1].position, 0.01)
        driver.stop(height=False)
        self.assertEqual(fake.calls[-1], ("clear", {}, {"leg": 2}))
        steady[0] += torso.UPDATE_NS
        driver.move(0.0, 0.10, lambda: None)
        resumed = fake.calls[-1][1].target_group_trajectory_map["leg"].group_commands[0]
        self.assertEqual(resumed.joint_commands[1].position, 0.08)
        self.assertEqual([call[0] for call in fake.calls].count("switch"), 1)

    def test_waist_limits_block_outward_and_allow_inward(self):
        """两端软限禁止继续外转，向内仍按最多 0.05 rad 的局部目标恢复。"""
        for sign in (1.0, -1.0):
            with self.subTest(sign=sign):
                fake = FakeRobot()
                fake.joints["leg_joint4"] = 1.57 * sign
                now = [0]
                driver = torso.TorsoController(fake, fake.sdk(), clock=lambda: now[0])
                driver.move(0.0, 0.10 * sign, lambda: None)
                self.assertNotIn("waist", [call[0] for call in fake.calls])
                now[0] = torso.UPDATE_NS
                driver.move(0.0, -0.10 * sign, lambda: None)
                command = fake.calls[-1][1].target_group_trajectory_map["leg"].group_commands[0]
                self.assertAlmostEqual(command.joint_commands[0].position, 1.52 * sign)

    def test_waist_feedback_checks_each_joint_and_timestamp(self):
        """乱序的正确反馈按名处理，异常反馈不能用于发腰部目标。"""
        wall = 1_000_000_000_000
        q4 = SimpleNamespace(joint_name="leg_joint4", position=-0.20, timestamp_ns=wall)
        q5 = SimpleNamespace(joint_name="leg_joint5", position=0.01, timestamp_ns=wall)
        self.assertEqual(torso.measured_waist([q5, q4], wall), (-0.20, 0.01))
        bad = (
            [q4, q4], [q4], [q5],
            [q4, SimpleNamespace(joint_name="arm_joint5", position=0.0, timestamp_ns=wall)],
            [q4, SimpleNamespace(joint_name="leg_joint5", position=0.17, timestamp_ns=wall)],
            [q4, SimpleNamespace(joint_name="leg_joint5", position=float("nan"), timestamp_ns=wall)],
            [q4, SimpleNamespace(joint_name="leg_joint5", position=0.01,
                                 timestamp_ns=wall - torso.FEEDBACK_MAX_AGE_NS)],
        )
        for states in bad:
            with self.subTest(states=states):
                with self.assertRaises(RuntimeError):
                    torso.measured_waist(states, wall)
        fake = FakeRobot()
        fake.joints["leg_joint4"] = float("nan")
        driver = torso.TorsoController(fake, fake.sdk())
        with self.assertRaisesRegex(RuntimeError, "角度超出范围"):
            driver.move(0.0, 0.10, lambda: None)
        self.assertEqual([call[0] for call in fake.calls], ["switch", "tf", "joints"])

    def test_switch_controller_then_checks_freshness_before_any_target(self):
        """控制模式切换期间失效的命令不能读反馈或发送目标。"""
        fake = FakeRobot()
        driver = torso.TorsoController(fake, fake.sdk())

        def current():
            """切换调用后模拟原始消息到期。"""
            if fake.calls:
                raise RuntimeError("命令超时")

        with self.assertRaisesRegex(RuntimeError, "超时"):
            driver.move(0.01, 0.10, current)
        self.assertEqual(fake.calls, [("switch", "leg_height_ctrl")])

    def test_releasing_height_does_not_clear_waist_and_exit_clears_active_group(self):
        """右杆纵轴回中只清升降，同一会话结束再清仍在用的腰部组。"""
        fake = FakeRobot()
        session = bridge.SdkSession(fake.sdk, clock=lambda: 0)
        session.connect()
        session.drive((0.0, 0.1, 0.01, 0.0), 0)
        session.drive((0.0, 0.1, 0.0, 0.0), 0)
        self.assertEqual(fake.calls[-1], ("clear", {"leg_height": 2}, {}))
        session.close()
        self.assertEqual(fake.calls[-4:],
                         [("clear", {}, {"leg": 2}), ("shutdown",), ("wait",), ("destroy",)])

    def test_failed_waist_write_still_clears_its_group(self):
        """腰部发布失败后只清尝试过的组目标并清理 SDK。"""
        fake = FakeRobot()
        fake.waist_status = 7
        packets = [planar_packet(0), body_packet(0, 0.0, 0.1, 0.0, 0.0)]
        session = bridge.SdkSession(fake.sdk, clock=lambda: 0)
        with self.assertRaisesRegex(RuntimeError, "腰部目标发送失败"):
            bridge.serve_sdk(FakeConnection(packets), session, lambda: 0)
        self.assertEqual(fake.calls[-4:],
                         [("clear", {}, {"leg": 2}), ("shutdown",), ("wait",), ("destroy",)])

    def test_checks_command_expiration_after_reading_tf(self):
        """TF 等待后指令失效时不调用 set_leg_height。"""
        fake = FakeRobot()
        driver = torso.TorsoController(fake, fake.sdk())

        def expired():
            """模拟 TF 读取期间速度失效。"""
            raise RuntimeError("超时")

        with self.assertRaisesRegex(RuntimeError, "超时"):
            driver.move(0.01, 0.0, expired)
        self.assertEqual([call[0] for call in fake.calls], ["tf"])


class LeanRobot(FakeRobot):
    """模拟 leg 组的独立活动控制器、五关节反馈及有限 PVT 目标。"""

    def __init__(self):
        """从厂家升降曲线上的实测五轴姿态开始。"""
        super().__init__()
        self.joints.update(zip(torso.LEG_JOINTS, (0.37, 1.11, 0.74, -0.2, 0.01)))
        self.active = torso.HEIGHT_CONTROLLER
        self.pitch = self.roll = 0.0
        self.joint_velocities = dict.fromkeys(torso.LEG_JOINTS, 0.0)
        self.lower_pivot = [0.0, 0.0, 0.55, math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)]
        self.upper_pivot = [0.0, 0.0, 0.90, -math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)]

    def get_active_controller(self, group):
        """提供与真 SDK 相同的按组控制器查询。"""
        self.calls.append(("active", group))
        return self.active

    def switch_controller(self, name):
        """切换后才让读回反映新组控制器。"""
        status = super().switch_controller(name)
        if status == 0:
            self.active = name
        return status

    def get_transform(self, parent, child, query_stamp, timeout_ms):
        """使用实际观测的腿参考帧返回俯仰和滚转四元数。"""
        if child == "leg_link2":
            self.calls.append(("tf", parent, child, query_stamp, timeout_ms))
            return self.lower_pivot, self.now()
        if child == "leg_link3":
            self.calls.append(("tf", parent, child, query_stamp, timeout_ms))
            return self.upper_pivot, self.now()
        if child != "leg_link4":
            return super().get_transform(parent, child, query_stamp, timeout_ms)
        self.calls.append(("tf", parent, child, query_stamp, timeout_ms))
        sx, cx = math.sin(self.roll / 2.0), math.cos(self.roll / 2.0)
        sy, cy = math.sin(self.pitch / 2.0), math.cos(self.pitch / 2.0)
        return [0.0, 0.0, 1.0, sx * cy, cx * sy, -sx * sy, cx * cy], self.now()

    def get_joint_states(self, joint_names):
        """生产形状的五轴速度仅用于跨控制器交接检查。"""
        states = super().get_joint_states(joint_names)
        for state in states:
            state.velocity = self.joint_velocities[state.joint_name]
        return states

    def set_joint_commands_batch(self, trajectory):
        """记录关节列表和完整离散轨迹，便于复核步幅、速率和余轴。"""
        self.calls.append(("leg_pvt", trajectory))
        return 0

    def check_trajectory_execution_status(self, groups):
        """在模拟有限尾段完成后允许继续请求下一个位置。"""
        self.calls.append(("trajectory_status", groups))
        return ["completed"]

    def publish_target(self, target):
        """捕获覆盖有限段的直接实测保持，其余命令由共用替身检查。"""
        group = target.target_group_trajectory_map.get(torso.LEG_GROUP)
        if group is not None and getattr(group.target_config, "target_sampling", None) == "direct":
            self.calls.append(("leg_hold", target))
            return self.waist_status
        return super().publish_target(target)


class NativeLeanTest(unittest.TestCase):
    """通过独立进程真实路由和队列逻辑校验五轴 PVT 的有限目标和交接。"""

    def setUp(self):
        """注入时钟，防止测试依赖 SDK、ROS、飞智设备或实机。"""
        self.robot = LeanRobot()
        self.now = 1_000_000_000
        self.robot.now = lambda: WALL_NS + self.now
        env = patch.dict(os.environ, {"GALBOT_JOY_ARM_BACKEND": "disabled"})
        env.start()
        self.addCleanup(env.stop)

    def command(self, rate=0.04, epoch=1):
        """构造新鲜俯仰命令，其余执行器保持零。"""
        return protocol.Command(epoch, protocol.MODE_LEAN, enabled=bool(rate), lean=rate)

    def wire(self, command, live=True):
        """按真实时间戳与取消分别编码 IPC。"""
        return protocol.pack(self.now if live else 0, command, live)

    def serve(self, connection):
        """执行生产原样的握手、源时间、作用域和排队撤销。"""
        session = BaseOnlySession(self.robot.sdk, clock=lambda: self.now,
                                   wall_clock=lambda: WALL_NS + self.now, log=lambda _: None,
                                   torso_enabled=True, lean_enabled=True)
        bridge.serve_sdk(connection, session, lambda: self.now,
                         apply_body=session.apply_buffered_body)

    def controller(self, **kwargs):
        """构造和生产同配置的腿部控制器，用于独立姿态与组交接校验。"""
        return torso.TorsoController(self.robot, self.robot.sdk(), lambda: self.now,
                                     lambda: WALL_NS + self.now, native_height=True,
                                     lean_enabled=True, **kwargs)

    def calls(self, operation):
        """按操作筛选测试与实际腿组相关的 SDK 调用。"""
        return [call[1] for call in self.robot.calls if call[0] == operation]

    def recovery_feedback(self, positions):
        """把所发关节末点当作下一帧的假实测，保持两个俯仰轴的实际符号。"""
        self.robot.joints.update(zip(torso.LEG_JOINTS, positions))
        q1, q2, q3, _, _ = positions
        self.robot.pitch = (q3 - 2 * q1) - (q2 - 3 * q1) + 0.0017

    def test_height_recovery_aligns_both_axes_then_hands_off_from_measured_stillness(self):
        """只改 q2/q3，保持比例和峰速，到位且静止后的下一帧才升降。"""
        for initial in ((0.4994, 1.474, 0.997, -0.2, 0.01),
                        (0.4994, 1.5242, 0.980, -0.2, 0.01)):
            with self.subTest(initial=initial):
                self.robot = LeanRobot()
                self.robot.now = lambda: WALL_NS + self.now
                self.recovery_feedback(initial)
                driver = self.controller(auto_height_recovery=True)

                def brake():
                    """记录调用方在新腿控制输出前制动的时序。"""
                    self.robot.calls.append(("brake",))

                measured = initial
                for _ in range(40):
                    count = len(self.calls("leg_pvt"))
                    self.assertIs(driver.move(0.02, 0.1, lambda: None, before_switch=brake), True)
                    self.assertEqual(self.calls("height_task") + self.calls("waist"), [])
                    if len(self.calls("leg_pvt")) == count:
                        break
                    batch = self.calls("leg_pvt")[-1]
                    self.assertEqual(batch.joint_names, list(torso.LEG_JOINTS))
                    previous = measured
                    for point in batch.points:
                        values = tuple(cmd.position for cmd in point.joint_command_vec)
                        self.assertEqual((values[0], *values[3:]), (initial[0], *initial[3:]))
                        angular = tuple(abs(a - b) for a, b in zip(values[1:3], previous[1:3]))
                        self.assertLessEqual(angular[0], 0.02 * 0.008 + 1e-12)
                        self.assertLessEqual(angular[1], 0.04 * 0.008 + 1e-12)
                        self.assertLessEqual(sum(angular), 0.04 * 0.008 + 1e-12)
                        previous = values
                    reference = (3 * initial[0], 2 * initial[0])
                    fractions = tuple((new - old) / (target - old)
                                      for new, old, target in zip(previous[1:3], measured[1:3], reference))
                    self.assertAlmostEqual(*fractions)
                    self.assertTrue(0.0 < fractions[0] <= 1.0)
                    measured = previous
                    self.recovery_feedback(measured)
                    self.now += 150_000_000
                    if max(abs(q - ref) for q, ref in zip(measured[1:3], reference)) <= 0.004:
                        self.robot.joint_velocities["leg_joint4"] = 0.03
                        self.assertIs(driver.move(0.02, 0.1, lambda: None, before_switch=brake), True)
                        self.assertEqual(self.calls("height_task"), [])
                        self.assertEqual(self.calls("leg_hold"), [])
                        self.robot.joint_velocities["leg_joint4"] = 0.0
                        self.now += 50_000_000
                self.assertGreater(len(self.calls("leg_pvt")), 1)
                self.assertEqual(len(self.calls("leg_hold")), 1)
                self.assertEqual(self.calls("switch"), [torso.PVT_CONTROLLER])
                self.now += 50_000_000
                self.assertIsNot(driver.move(0.02, 0.0, lambda: None, before_switch=brake), True)
                self.assertEqual(self.calls("switch"), [torso.PVT_CONTROLLER, torso.HEIGHT_CONTROLLER])
                self.assertEqual(len(self.calls("height_task")), 1)
                operations = [op for op, *_ in self.robot.calls]
                self.assertLess(operations.index("brake"), operations.index("leg_pvt"))
                self.assertLess(operations.index("leg_hold"), operations.index("height_task"))

    def test_height_recovery_safe_height_keeps_existing_feedback_path(self):
        """已在厂家曲线上直接升降，没有回正PVT或两个轴枢纽读回。"""
        driver = self.controller(auto_height_recovery=True)
        self.assertIsNot(driver.move(0.02, 0.0, lambda: None), True)
        self.assertEqual(len(self.calls("height_task")), 1)
        self.assertEqual(self.calls("leg_pvt") + self.calls("leg_hold"), [])
        children = {call[2] for call in self.robot.calls if call[0] == "tf"}
        self.assertEqual(children, {"leg_link4", "head_base_link"})

    def test_height_recovery_just_height_release_clears_axis_ownership(self):
        """腰转和俯仰通道撤销不能误停回正，真实高度松键覆盖五轴。"""
        self.recovery_feedback((0.4994, 1.474, 0.997, -0.2, 0.01))
        driver = self.controller(auto_height_recovery=True)
        self.assertIs(driver.move(0.02, 0.0, lambda: None), True)
        self.assertTrue(driver.height_recovery_active)
        driver.stop(height=False, waist=True, lean=True)
        self.assertTrue(driver.height_recovery_active)
        self.assertEqual(self.calls("leg_hold"), [])
        self.robot.joints["leg_joint2"] += 0.0006
        driver.stop(height=True, waist=False, lean=False)
        self.assertFalse(driver.height_recovery_active)
        hold, = self.calls("leg_hold")
        group = hold.target_group_trajectory_map["leg"]
        self.assertEqual(tuple(joint.position for joint in group.group_commands[0].joint_commands),
                         tuple(self.robot.joints[name] for name in torso.LEG_JOINTS))
        self.assertEqual(len(self.calls("leg_pvt")), 1)
        self.assertEqual(self.calls("height_task"), [])

    def test_height_recovery_near_height_edge_allows_only_an_inward_checked_pair(self):
        """同一组待回正关节按实际轴和头位判断，不靠固定方向猜测高度。"""
        self.recovery_feedback((0.4994, 1.474, 0.997, -0.2, 0.01))
        self.robot.pose[2] = 0.963962
        driver = self.controller(auto_height_recovery=True)
        self.robot.pose[0] = -0.1
        self.assertIs(driver.move(0.02, 0.0, lambda: None), True)
        self.assertEqual(self.calls("switch") + self.calls("leg_pvt"), [])
        self.robot.pose[0] = 0.1
        self.assertIs(driver.move(0.02, 0.0, lambda: None), True)
        self.assertEqual(len(self.calls("leg_pvt")), 1)
        self.assertEqual(self.calls("height_task"), [])

    def test_height_recovery_rechecks_all_joints_after_four_transform_reads(self):
        """在切至 PVT 后规划期间移动的任一轴都不能被拉回旧起点。"""
        for name in ("leg_joint2", "leg_joint4"):
            with self.subTest(name=name):
                self.robot = LeanRobot()
                self.robot.now = lambda: WALL_NS + self.now
                self.recovery_feedback((0.4994, 1.474, 0.997, -0.2, 0.01))
                transform = self.robot.get_transform

                def drift_after_plan(*args):
                    """第一次规划后正常切组，第二次 TF 后注入新的实际位置。"""
                    feedback = transform(*args)
                    if args[1] == "head_base_link" and self.robot.active == torso.PVT_CONTROLLER:
                        self.robot.joints[name] += 0.003
                    return feedback

                self.robot.get_transform = drift_after_plan
                driver = self.controller(auto_height_recovery=True)
                self.assertIs(driver.move(0.02, 0.0, lambda: None), True)
                self.assertEqual(self.calls("switch"), [torso.PVT_CONTROLLER])
                self.assertEqual(self.calls("leg_pvt") + self.calls("height_task"), [])
                hold, = self.calls("leg_hold")
                group = hold.target_group_trajectory_map["leg"]
                expected = tuple(self.robot.joints[joint] for joint in torso.LEG_JOINTS)
                self.assertEqual(tuple(joint.position for joint in group.group_commands[0].joint_commands),
                                 expected)

    def test_height_recovery_revocation_after_switch_never_publishes_motion(self):
        """SDK 切组期间松键，刚取得的 leg 控权只允许实测保持。"""
        self.recovery_feedback((0.4994, 1.474, 0.997, -0.2, 0.01))
        driver = self.controller(auto_height_recovery=True)

        def verify_current():
            """新控制组读回前拒绝继续原帧。"""
            if self.robot.active == torso.PVT_CONTROLLER:
                raise RuntimeError("release")

        with self.assertRaisesRegex(RuntimeError, "release"):
            driver.move(0.02, 0.0, verify_current)
        self.assertEqual(self.calls("leg_pvt") + self.calls("height_task"), [])
        driver.stop(height=True, waist=False, lean=False)
        self.assertEqual(len(self.calls("leg_hold")), 1)

    def test_height_recovery_outside_pose_or_stationary_sdk_does_not_late_start(self):
        """越界与完成信号未带来实测进展时保持，不补发升降。"""
        self.recovery_feedback((0.4994, 1.474, 0.997, -0.2, 0.01))
        self.robot.roll = math.radians(3.2)
        driver = self.controller(auto_height_recovery=True)
        self.assertIs(driver.move(-0.02, 0.1, lambda: None), True)
        self.assertEqual(self.calls("switch") + self.calls("leg_pvt"), [])
        self.robot.roll = 0.0
        self.assertIs(driver.move(-0.02, 0.1, lambda: None), True)
        self.now += 350_000_000
        self.assertIs(driver.move(-0.02, 0.1, lambda: None), True)
        self.assertEqual(len(self.calls("leg_hold")), 1)
        self.now += 300_000_000
        self.assertIs(driver.move(-0.02, 0.1, lambda: None), True)
        self.assertEqual(len(self.calls("leg_pvt")), 1)
        self.assertEqual(self.calls("height_task"), [])

    def test_lower_lean_updates_only_q2_and_releases_to_actual_five_axis_hold(self):
        """正向下轴减角，反向加角，两边均按 0.02 rad/s 校验并用实测保持。"""
        for rate in (0.02, -0.02):
            with self.subTest(rate=rate):
                self.robot = LeanRobot()
                self.robot.now = lambda: WALL_NS + self.now
                driver = self.controller()
                actual = tuple(self.robot.joints[name] for name in torso.LEG_JOINTS)
                with self.assertRaisesRegex(ValueError, "超速"):
                    driver.lean(0.020001, lambda: None, lower=True)
                self.assertEqual(self.calls("switch") + self.calls("leg_pvt"), [])
                driver.lean(rate, lambda: None, lower=True)
                trajectory, = self.calls("leg_pvt")
                self.assertEqual(trajectory.joint_names, list(torso.LEG_JOINTS))
                previous = actual
                for point in trajectory.points:
                    joints = tuple(command.position for command in point.joint_command_vec)
                    self.assertEqual((joints[0], *joints[2:]), (actual[0], *actual[2:]))
                    delta = joints[1] - previous[1]
                    self.assertLessEqual(abs(delta), 0.02 * 0.008 + 1e-12)
                    self.assertLessEqual(delta * rate, 0.0)
                    previous = joints
                self.assertAlmostEqual(previous[1] - actual[1], -rate * torso.TRAVEL_SECONDS)
                self.robot.joints["leg_joint2"] -= math.copysign(0.0005, rate)
                self.robot.joints["leg_joint5"] += 0.001
                if rate > 0:
                    driver.lean(0.0, lambda: None, lower=True)
                else:
                    driver.stop()
                driver.stop()
                hold, = self.calls("leg_hold")
                group = hold.target_group_trajectory_map["leg"]
                self.assertEqual(group.joint_names, list(torso.LEG_JOINTS))
                self.assertEqual(group.target_config.target_priority, 1)
                self.assertEqual(tuple(joint.position for joint in group.group_commands[0].joint_commands),
                                 tuple(self.robot.joints[name] for name in torso.LEG_JOINTS))
                self.assertEqual(self.calls("switch"), [torso.PVT_CONTROLLER])

    def test_lower_lean_intersects_pitch_curve_and_physical_limits(self):
        """厂家曲线之外只准回退，正向命令也不能穿越硬限或总俯仰余量。"""
        neutral = (0.37, 1.11, 0.74, -0.2, 0.01)
        pitch_limit = torso.LEAN_PITCH_RAD - torso.LEAN_MARGIN_RAD
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                angles = (neutral[0], neutral[1] - sign * 0.041, *neutral[2:])
                self.assertEqual(torso.lean_goal(angles, 0.0, 0.0, sign * 0.02, lower=True), angles)
                restored = torso.lean_goal(angles, sign * pitch_limit, 0.0, -sign * 0.02, lower=True)
                self.assertGreater(sign * (restored[1] - angles[1]), 0.0)
                self.assertEqual(torso.lean_goal(neutral, sign * pitch_limit, 0.0, sign * 0.02,
                                                 lower=True), neutral)
                boundary = (neutral[0], neutral[1] - sign * 0.0399, *neutral[2:])
                clipped = torso.lean_goal(boundary, 0.0, 0.0, sign * 0.02, lower=True)
                self.assertAlmostEqual(clipped[1] - 3 * neutral[0], -sign * 0.04)
        mechanical_limit = (0.0, 0.0001, *neutral[2:])
        self.assertEqual(torso.lean_goal(mechanical_limit, 0.0, 0.0, 0.02, lower=True)[1], 0.0)
        self.assertEqual(torso.lean_goal(neutral, 0.0, torso.LEAN_ROLL_RAD, 0.02, lower=True), neutral)

    def test_upper_angle_cannot_accumulate_past_curve_while_other_axis_offsets_pitch(self):
        """即使总俯仰被下轴抵消，上轴偏移也只能在自身软限内或向内回退。"""
        limit = torso.LEAN_PITCH_RAD - torso.LEAN_MARGIN_RAD + torso.HEIGHT_CURVE_TOLERANCE_RAD
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                angles = (0.37, 1.11 + sign * 0.04, 0.74 + sign * (limit + 0.001), -0.2, 0.01)
                self.assertEqual(torso.lean_goal(angles, 0.0, 0.0, sign * 0.04), angles)
                restored = torso.lean_goal(angles, 0.0, 0.0, -sign * 0.04)
                self.assertLess(sign * (restored[2] - angles[2]), 0.0)
                self.assertEqual(restored[:2] + restored[3:], angles[:2] + angles[3:])

    def test_lower_lean_holds_outward_at_either_height_edge_without_limiting_upper_lean(self):
        """下轴不能继续向高度边界移动，上轴保持原高度路径。"""
        for height, outward in ((torso.SDK_MIN_HEIGHT + 0.003, 0.02),
                                 (torso.SDK_MAX_HEIGHT - 0.003, -0.02)):
            with self.subTest(height=height):
                self.robot = LeanRobot()
                self.robot.now = lambda: WALL_NS + self.now
                self.robot.pose[2] = height
                driver = self.controller()
                driver.lean(outward, lambda: None, lower=True)
                self.assertEqual(self.calls("switch") + self.calls("leg_pvt"), [])
                self.robot.pose[2] = 1.41
                driver.lean(outward, lambda: None, lower=True)
                self.robot.pose[2] = height
                self.now += 150_000_000
                driver.lean(outward, lambda: None, lower=True)
                self.assertEqual(len(self.calls("leg_pvt")), 1)
                self.assertEqual(len(self.calls("leg_hold")), 1)
                driver.lean(0.04, lambda: None)
                self.assertEqual(len(self.calls("leg_pvt")), 2)
                self.assertEqual(self.calls("switch"), [torso.PVT_CONTROLLER])

    def test_lower_lean_cannot_enter_height_margin_but_recovers_on_either_side(self):
        """已在软边以内时挡向外跨边，软边外的正反向回退仍按同轴发送。"""
        for hard_edge, outward in ((torso.SDK_MIN_HEIGHT, 0.02), (torso.SDK_MAX_HEIGHT, -0.02)):
            with self.subTest(hard_edge=hard_edge):
                self.robot = LeanRobot()
                self.robot.now = lambda: WALL_NS + self.now
                driver = self.controller()
                inward_sign = math.copysign(1.0, outward)
                soft_edge = hard_edge + inward_sign * 0.004
                self.robot.pose[2] = soft_edge + inward_sign * 0.00004
                driver.lean(outward, lambda: None, lower=True)
                self.assertEqual(self.calls("switch") + self.calls("leg_pvt"), [])
                self.robot.pose[2] = hard_edge - inward_sign * 0.00001
                driver.lean(-outward, lambda: None, lower=True)
                self.assertEqual(self.calls("switch") + self.calls("leg_pvt"), [])
                self.robot.pose[2] = soft_edge - inward_sign * 0.000038
                self.robot.joints["leg_joint2"] -= inward_sign * 0.04
                driver.lean(-outward, lambda: None, lower=True)
                trajectory, = self.calls("leg_pvt")
                end = trajectory.points[-1].joint_command_vec[1].position
                self.assertAlmostEqual(end - self.robot.joints["leg_joint2"], outward * torso.TRAVEL_SECONDS)

    def test_lower_lean_refuses_a_height_excursion_between_legal_endpoints(self):
        """原点和端点等高时，单步中间的轴旋转极值也必须留在允许范围。"""
        driver = self.controller()
        pitch_delta = 0.02 * torso.TRAVEL_SECONDS
        self.robot.pose[2] = 1.536 - 0.00000001
        vertical = self.robot.pose[2] - self.robot.lower_pivot[2]
        self.robot.pose[0] = vertical * math.tan(pitch_delta / 2)
        driver.lean(-0.02, lambda: None, lower=True)
        self.assertEqual(self.calls("switch") + self.calls("leg_pvt"), [])

    def test_lower_lean_refuses_invalid_pivot_and_revocation_during_its_read(self):
        """轴枢纽 TF 无效或回读时撤销时，初次检查不会取得控制权。"""
        for failure in ("stale", "invalid", "release"):
            with self.subTest(failure=failure):
                self.robot = LeanRobot()
                self.robot.now = lambda: WALL_NS + self.now
                transform = self.robot.get_transform
                canceled = False

                def pivot_feedback(*args):
                    """只干预下轴枢纽读回，保留新鲜腿部和头部反馈。"""
                    nonlocal canceled
                    pose, stamp = transform(*args)
                    if args[1] != "leg_link2":
                        return pose, stamp
                    if failure == "stale":
                        return pose, stamp - torso.LEAN_FEEDBACK_NS
                    if failure == "invalid":
                        return pose[:3] + [0.0] * 4, stamp
                    canceled = True
                    return pose, stamp

                def verify_current():
                    """模拟枢纽查询挂起期间已收到撤销。"""
                    if canceled:
                        raise RuntimeError("release")

                self.robot.get_transform = pivot_feedback
                with self.assertRaisesRegex(RuntimeError, "过期|四元数|release"):
                    self.controller().lean(0.02, verify_current, lower=True)
                self.assertEqual(self.calls("switch") + self.calls("leg_pvt") + self.calls("leg_hold"), [])

    def test_lower_lean_requires_a_fresh_independent_head_height(self):
        """旧的头高 TF 即使和有效腿部姿态同批返回也不能授权下轴切换。"""
        transform = self.robot.get_transform

        def stale_height(*args):
            """使 head_base_link 的时间刚超限，保持其余 TF 时间正常。"""
            pose, stamp = transform(*args)
            return (pose, stamp - torso.LEAN_FEEDBACK_NS) if args[1] == "head_base_link" else (pose, stamp)

        self.robot.get_transform = stale_height
        driver = self.controller()
        with self.assertRaisesRegex(RuntimeError, "已过期"):
            driver.lean(-0.02, lambda: None, lower=True)
        self.assertEqual(self.calls("switch") + self.calls("leg_pvt") + self.calls("leg_hold"), [])

    def test_lower_to_upper_handover_holds_then_resumes_from_new_measurement(self):
        """换轴先撤上一有限段，再由新鲜五轴快照发新的单轴段。"""
        driver = self.controller()
        driver.lean(0.02, lambda: None, lower=True)
        self.now += 25_000_000
        self.robot.joints["leg_joint2"] -= 0.0005
        driver.lean(0.04, lambda: None)
        self.assertEqual(len(self.calls("leg_pvt")), 1)
        self.assertEqual(len(self.calls("leg_hold")), 1)
        self.now += 50_000_000
        driver.lean(0.04, lambda: None)
        self.assertEqual([op for op, *_ in self.robot.calls if op in ("leg_pvt", "leg_hold")],
                         ["leg_pvt", "leg_hold", "leg_pvt"])
        end = self.calls("leg_pvt")[-1].points[-1].joint_command_vec
        self.assertEqual(end[1].position, self.robot.joints["leg_joint2"])
        self.assertGreater(end[2].position, self.robot.joints["leg_joint3"])
        self.assertEqual(self.calls("switch"), [torso.PVT_CONTROLLER])

    def test_live_zero_then_lean_returns_measured_hold_on_each_revocation(self):
        """松肩、取消帧或套接字 EOF 都覆盖有限尾段，保持实测而非原目标。"""
        for stop in ("zero", "cancel", "eof", "watchdog"):
            with self.subTest(stop=stop):
                self.robot = LeanRobot()
                self.now = 1_000_000_000
                self.robot.now = lambda: WALL_NS + self.now
                initial = tuple(self.robot.joints[name] for name in torso.LEG_JOINTS)

                def packets():
                    """发送真零与独占速度后移动反馈，随后注入一种撤销原因。"""
                    yield self.wire(protocol.Command())
                    yield self.wire(protocol.Command(enabled=True, body=(0.05, 0, 0, 0)))
                    yield self.wire(self.command(0))
                    self.now += 50_000_000
                    yield self.wire(self.command())
                    self.robot.joints["leg_joint3"] += 0.001
                    self.robot.joints["leg_joint4"] += 0.001
                    self.now += 50_000_000
                    if stop == "zero":
                        yield self.wire(protocol.Command(2))
                    elif stop == "cancel":
                        yield self.wire(protocol.Command(2), False)
                    elif stop == "watchdog":
                        self.now += protocol.COMMAND_TIMEOUT_NS
                        yield socket.timeout()
                    yield b""

                connection = FakeConnection(packets())
                if stop == "watchdog":
                    with self.assertRaisesRegex(RuntimeError, "超时"):
                        self.serve(connection)
                else:
                    self.serve(connection)
                self.assertEqual(connection.sent, [protocol.SDK_READY])
                batch, = self.calls("leg_pvt")
                hold, = self.calls("leg_hold")
                group = hold.target_group_trajectory_map["leg"]
                expected = (initial[0], initial[1], 0.741, -0.199, initial[4])
                self.assertEqual(tuple(joint.position for joint in group.group_commands[0].joint_commands),
                                 expected)
                self.assertEqual(group.target_config.target_priority, 1)
                self.assertEqual(hold.target_task_trajectory_map, {})
                self.assertEqual(batch.joint_names, list(torso.LEG_JOINTS))
                previous = initial
                for point in batch.points:
                    positions = tuple(joint.position for joint in point.joint_command_vec)
                    self.assertEqual(positions[:2] + positions[3:], initial[:2] + initial[3:])
                    self.assertTrue(0 <= positions[2] - previous[2] <= 0.04 * 0.008 + 1e-12)
                    previous = positions
                self.assertAlmostEqual(previous[2] - initial[2], 0.04 * torso.TRAVEL_SECONDS)
                self.assertLess(previous[2] - initial[2], 0.010)
                operations = [op for op, *_ in self.robot.calls]
                self.assertLess(operations.index("stop"), operations.index("switch"))
                self.assertEqual(self.calls("switch"), [torso.PVT_CONTROLLER])
                self.assertEqual(self.calls("fallback"), [])
                self.assertEqual(self.calls("height_task"), [])

    def test_queued_revocation_during_switch_holds_only_owned_leg_and_suppresses_target(self):
        """切换完成前已排队的松键阻止旧目标，刚切换的 leg 仍要保持。"""
        connection = QueuedConnection([
            self.wire(self.command(0)), self.wire(self.command()), b"",
        ])
        switch = self.robot.switch_controller

        def release(name):
            """在 SDK 确认切换期间送入松键和下一代中立帧。"""
            status = switch(name)
            self.now += 50_000_000
            connection.pending.append(self.wire(protocol.Command(2)))
            return status

        self.robot.switch_controller = release
        self.serve(connection)
        self.assertEqual(self.calls("switch"), [torso.PVT_CONTROLLER])
        self.assertEqual(self.calls("leg_pvt"), [])
        self.assertEqual(len(self.calls("leg_hold")), 1)
        self.assertEqual(self.calls("fallback"), [])

    def test_tilted_or_off_curve_height_cannot_switch_but_waist_holds_pitch(self):
        """离开曲线或倾斜时保留 PVT 腰转，完全恢复实测后才允许升降。"""
        driver = self.controller()
        driver.lean(0.04, lambda: None)
        self.robot.joints["leg_joint3"] = 0.79
        self.robot.pitch = math.radians(3.8)
        driver.stop()
        self.now += 250_000_000
        driver.move(0.01, 0.10, lambda: None)
        self.assertEqual(self.calls("switch"), [torso.PVT_CONTROLLER])
        self.assertEqual(self.calls("height_task"), [])
        first, waist = self.calls("leg_pvt")
        self.assertGreater(first.points[-1].joint_command_vec[2].position, 0.74)
        angles = tuple(joint.position for joint in waist.points[-1].joint_command_vec)
        expected = tuple(self.robot.joints[name] for name in torso.LEG_JOINTS)
        self.assertEqual(angles[:3] + angles[4:], expected[:3] + expected[4:])
        self.assertGreater(angles[3], expected[3])
        driver.stop()
        self.now += 250_000_000
        self.robot.pitch = 0.0
        driver.move(0.01, 0.0, lambda: None)
        self.assertEqual(self.calls("height_task"), [])
        self.now += 250_000_000
        self.robot.joints["leg_joint3"] = 0.74
        self.robot.pitch = math.radians(-2.0)
        driver.move(0.01, 0.0, lambda: None)
        self.assertEqual(self.calls("height_task"), [])
        self.now += 250_000_000
        self.robot.pitch = 0.0
        driver.move(0.01, 0.0, lambda: None)
        self.assertEqual(self.calls("switch"), [torso.PVT_CONTROLLER, torso.HEIGHT_CONTROLLER])
        self.assertEqual(len(self.calls("height_task")), 1)

    def test_lean_cannot_act_without_a_fresh_zero_for_its_epoch(self):
        """旧 BASE 的零并不能授权后续未见到作用域零的腿部命令。"""
        packets = [self.wire(protocol.Command()), self.wire(self.command()), b""]
        self.serve(FakeConnection(packets))
        self.assertEqual(self.calls("switch") + self.calls("leg_pvt") + self.calls("leg_hold"), [])

    def test_height_rechecks_pose_after_stopping_the_base_before_switch(self):
        """准备切换时状态偏离直立，停车前有效的姿态不能授权升降。"""
        driver = self.controller()
        self.robot.active = torso.PVT_CONTROLLER

        def brake_base():
            """在停车检查点模拟随后测到的实际俯仰变化。"""
            self.robot.pitch = math.radians(2.0)

        driver.move(0.01, 0.0, lambda: None, before_switch=brake_base)
        self.assertEqual(self.calls("switch") + self.calls("height_task"), [])

    def test_controller_switch_waits_for_five_axes_without_blocking_same_group_waist(self):
        """五轴任一仍在运动时不得交接，同组腰转与松键保持继续有效。"""
        driver = self.controller()
        self.robot.joint_velocities["leg_joint2"] = 0.03
        driver.lean(0.04, lambda: None)
        self.assertEqual(self.calls("switch") + self.calls("leg_pvt"), [])
        self.robot.joint_velocities["leg_joint2"] = 0.0
        driver.lean(0.04, lambda: None)
        self.robot.joint_velocities["leg_joint3"] = 0.03
        driver.stop()
        self.assertEqual(len(self.calls("leg_hold")), 1)
        self.now += 250_000_000
        driver.move(0.01, 0.0, lambda: None)
        self.assertEqual(self.calls("switch"), [torso.PVT_CONTROLLER])
        self.assertEqual(self.calls("height_task"), [])
        driver.move(0.0, 0.10, lambda: None)
        self.assertEqual(len(self.calls("leg_pvt")), 2)
        self.assertEqual(self.calls("switch"), [torso.PVT_CONTROLLER])

    def test_pvt_waist_stops_outside_its_envelope_but_lean_can_return_inward(self):
        """超俯仰、横滚和厂家高度范围时只持腿组，恢复俯仰仍用独占 q3。"""
        for pitch, roll, height in ((5.1, 0, 1.41), (0.0, 3.1, 1.41), (0.0, 0.0, 1.55)):
            with self.subTest(pitch=pitch, roll=roll, height=height):
                self.robot = LeanRobot()
                self.robot.active = torso.PVT_CONTROLLER
                self.robot.now = lambda: WALL_NS + self.now
                driver = self.controller()
                driver.move(0.0, 0.10, lambda: None)
                self.robot.pitch = math.radians(pitch)
                self.robot.roll = math.radians(roll)
                self.robot.pose[2] = height
                self.now += 150_000_000
                driver.move(0.0, 0.10, lambda: None)
                self.assertEqual(len(self.calls("leg_pvt")), 1)
                self.assertEqual(len(self.calls("leg_hold")), 1)
                self.assertEqual(self.calls("height_task"), [])
                if pitch:
                    driver.lean(-0.04, lambda: None)
                    self.assertEqual(len(self.calls("leg_pvt")), 2)

    def test_bad_pose_limits_and_missing_controller_never_grant_forward_motion(self):
        """过俯仰软限时只回内，横滚超限或过期反馈均不能切组。"""
        self.robot.pitch = math.radians(5.1)
        driver = self.controller()
        driver.lean(0.04, lambda: None)
        self.assertEqual(self.calls("leg_pvt"), [])
        self.robot.roll = math.radians(5)
        driver.lean(-0.04, lambda: None)
        self.assertEqual(self.calls("switch"), [])
        self.robot.roll = 0.0
        driver.lean(-0.04, lambda: None)
        trajectory, = self.calls("leg_pvt")
        self.assertLess(trajectory.points[-1].joint_command_vec[2].position, 0.74)
        driver.stop()
        self.robot.active = "unknown"
        with self.assertRaisesRegex(RuntimeError, "当前控制器未知"):
            driver.lean(-0.04, lambda: None)
        self.robot.active = torso.PVT_CONTROLLER
        self.now += 150_000_000
        self.robot.now = lambda: WALL_NS + self.now - 150_000_000
        with self.assertRaisesRegex(RuntimeError, "已过期"):
            driver.lean(-0.04, lambda: None)
        self.assertEqual(len(self.calls("leg_pvt")), 1)

    def test_pvt_hold_rechecks_transient_unknown_and_does_not_touch_other_controller(self):
        """未知读回仅重查，明确交接时不对新控制器发布任何目标或 CLEAR。"""
        driver = self.controller()
        driver.lean(0.04, lambda: None)
        statuses = iter(("", torso.PVT_CONTROLLER))
        self.robot.get_active_controller = lambda _group: next(statuses)
        driver.stop()
        self.assertEqual(len(self.calls("leg_hold")), 1)
        # 再申请一个已确认的 PVT 有限段，之后模拟外部已切到升降。
        self.robot.get_active_controller = lambda _group: torso.PVT_CONTROLLER
        driver.lean(0.04, lambda: None)
        self.robot.get_active_controller = lambda _group: torso.HEIGHT_CONTROLLER
        with self.assertRaisesRegex(RuntimeError, "已交给升降作用域"):
            driver.stop()
        self.assertEqual(len(self.calls("leg_hold")), 1)
        self.assertEqual(self.calls("fallback"), [])
        self.assertFalse(any(call[0] == "clear" for call in self.robot.calls))

    def test_pvt_stop_retries_ownership_lookup_without_writing_unknown_group(self):
        """查询持续失败时不发送运动目标；反馈恢复后仍会完成按组实测保持。"""
        driver = self.controller()
        driver.lean(0.04, lambda: None)

        def unavailable(_group):
            """模拟厂家控制器状态 RPC 暂时失败。"""
            raise TimeoutError("controller state")

        self.robot.get_active_controller = unavailable
        with self.assertRaisesRegex(RuntimeError, "无法复核腿部 PVT 所有权"):
            driver.stop()
        self.assertEqual(self.calls("leg_hold") + self.calls("fallback"), [])
        self.robot.get_active_controller = lambda _group: torso.PVT_CONTROLLER
        driver.stop()
        self.assertEqual(len(self.calls("leg_hold")), 1)

    def test_pvt_hold_failure_stops_and_clears_only_leg(self):
        """实测保持请求被拒绝时清空 leg 队列，错误仍传给入口。"""
        driver = self.controller()
        driver.lean(0.04, lambda: None)
        self.robot.waist_status = 7
        with self.assertRaisesRegex(RuntimeError, "实测关节保持发送"):
            driver.stop()
        self.assertEqual(self.calls("fallback"), ["leg"])
        self.assertIn(("clear", {}, {"leg": 2}), self.robot.calls)
        driver.stop()
        self.assertEqual(self.calls("fallback"), ["leg"])


if __name__ == "__main__":
    unittest.main()
