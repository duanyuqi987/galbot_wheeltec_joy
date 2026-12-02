#!/usr/bin/python3
"""将银河专用的速度话题转换为独立进程中的 G1 底盘 SDK 调用。"""

from importlib import import_module
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import sys
import time

from galbot_torso_control import TorsoController

MAX_LINEAR = 0.35
MAX_WAIST = 0.20
MAX_TORSO = 0.02
MAX_ANGULAR = 0.30
COMMAND_TIMEOUT_NS = 300_000_000
WATCHDOG_PERIOD = 0.02
SDK_DEFAULT_DIR = "/data/galbot/lib"
STOP = (0.0, 0.0, 0.0, 0.0)
# 单调时戳，底盘前后，腰部旋转，躯干升降，底盘偏航。
PACKET = struct.Struct("!Qdddd")
# 旧版第二分量是底盘横移，拒绝与旧 SDK 子进程或 ROS 桥混用。
SDK_READY = b"galbot-joy-ready/waist-1"
SDK_STARTUP_TIMEOUT_NS = 30_000_000_000


def checked_velocity(linear_x, waist_rate, torso_rate, angular_z):
    """限制四个遥控分量，拒绝非有限值和超限请求。"""
    if not (abs(linear_x) <= MAX_LINEAR and abs(waist_rate) <= MAX_WAIST and
            abs(torso_rate) <= MAX_TORSO and abs(angular_z) <= MAX_ANGULAR):
        raise ValueError("底盘、腰部或升降速度超限，或包含非有限数值")
    return (linear_x, waist_rate, torso_rate, angular_z)


def checked_twist(message):
    """从私有 Twist 解出腰部和升降意图，拒绝任何底盘横移分量。"""
    if message.linear.y != 0.0 or message.angular.x != 0.0:
        raise ValueError("遥控指令禁止底盘横移和滚转")
    return checked_velocity(
        message.linear.x, message.angular.y, message.linear.z, message.angular.z
    )


class CommandWatchdog:
    """以单调时钟监控 ROS 或进程间链路，只在收到零后接受恢复的速度。"""

    def __init__(self, ready=False):
        """启动默认等待零指令，SDK 子进程由已经完成检查的桥接器启动。"""
        self.ready = ready
        self.last_command_ns = None

    def accept(self, command, sent_ns, now_ns):
        """记录有效的新指令，过期指令会撤销本次使能。"""
        if not 0 <= now_ns - sent_ns < COMMAND_TIMEOUT_NS:
            self.reject()
            return False
        if command == STOP:
            self.ready = True
            self.last_command_ns = sent_ns
            return True
        if self.ready:
            self.last_command_ns = sent_ns
        return self.ready

    def expired(self, now_ns):
        """连续指令中断达到 300 ms 后清除记录并且只报告一次超时。"""
        if self.last_command_ns is None or now_ns - self.last_command_ns < COMMAND_TIMEOUT_NS:
            return False
        self.reject()
        return True

    def reject(self):
        """使失效链路只能从下一条新的零指令恢复。"""
        self.ready = False
        self.last_command_ns = None


class SdkSession:
    """在独立进程内创建 G1 SDK 实例，初始化期间只连接服务。"""

    def __init__(self, load_sdk, clock=time.monotonic_ns, connected=lambda: True,
                 log=print, wall_clock=time.time_ns):
        """保存延迟加载器和单调时钟，不调用 SDK。"""
        self._load_sdk = load_sdk
        self._clock = clock
        self._wall_clock = wall_clock
        self._connected = connected
        self._log = log
        self._sdk = None
        self._robot = None
        self._stop_needed = False
        self._torso = None

    def connect(self):
        """启动 SDK，初始化失败交给调用者统一清理并退出。"""
        self._sdk = self._load_sdk()
        self._robot = self._sdk.GalbotRobot.get_instance(self._sdk.MachineType.G1)
        if self._robot is None or not self._robot.init(set()) or not self._robot.is_running():
            raise RuntimeError("银河 G1 SDK 初始化失败")

        self._torso = TorsoController(self._robot, self._sdk, self._clock, self._wall_clock)
        self._log("银河 G1 SDK 已就绪。请松开 LB 和 RB 并将双摇杆归中，再使用对应肩键操作。")

    def _require_current(self, sent_ns):
        """在每次 SDK 运动发送前重新验证指令时效和父进程连接。"""
        if not self._connected() or not 0 <= self._clock() - sent_ns < COMMAND_TIMEOUT_NS:
            raise RuntimeError("银河 SDK 发送前指令已超时或连接断开。请重启遥控入口。")

    def drive(self, command, sent_ns):
        """分别清除已归零的躯干目标，然后独立控制底盘和躯干。"""
        if not self._connected():
            return False
        linear_x, waist_rate, torso_rate, angular_z = command
        self._torso.stop(height=not torso_rate, waist=not waist_rate)
        verify_current = lambda: self._require_current(sent_ns)
        # 首次切换可能阻塞。此时底盘须已停，原命令过期时不会发出新的底盘运动。
        self._torso.prepare_waist(waist_rate, verify_current, self._stop_base)
        if linear_x or angular_z:
            self._drive_base(linear_x, angular_z, sent_ns)
        else:
            self._stop_base()
        if torso_rate or waist_rate:
            self._torso.move(torso_rate, waist_rate, verify_current)
        return True

    def _drive_base(self, linear_x, angular_z, sent_ns):
        """底盘仅前后和偏航，SDK 线速度的 y/z 恒为零。"""
        self._require_current(sent_ns)
        self._stop_needed = True
        status = self._robot.set_base_velocity([linear_x, 0, 0], [0, 0, angular_z], 0.0)
        if status != self._sdk.ControlStatus.SUCCESS:
            raise RuntimeError(f"银河 SDK 速度发送失败 {status!r}")

    def _stop_base(self):
        """仅在此前发送过底盘指令时停车。"""
        if self._stop_needed:
            status = self._robot.stop_base()
            if status != self._sdk.ControlStatus.SUCCESS:
                raise RuntimeError(f"银河 SDK 停车发送失败 {status!r}")
            self._stop_needed = False

    def stop(self):
        """底盘停车与厂家升降目标清除分别尝试，一项失败不跳过另一项。"""
        if self._torso is None:
            return
        errors = []
        for operation in (self._stop_base, self._torso.stop):
            try:
                operation()
            except Exception as error:
                errors.append(str(error))
        if errors:
            raise RuntimeError("。 ".join(errors))

    def close(self):
        """优先停车，随后逐项释放 SDK。清理中的一次失败不会跳过后续步骤。"""
        if self._robot is None:
            return
        errors = []
        for action in ("stop", "request_shutdown", "wait_for_shutdown", "destroy"):
            try:
                operation = self.stop if action == "stop" else getattr(self._robot, action)
                operation()
            except Exception as error:
                errors.append(f"{action} {error}")
        self._robot = None
        if errors:
            raise RuntimeError("银河 SDK 清理失败。 " + "。 ".join(errors))


def load_galbot_sdk():
    """只由 SDK 子进程执行，记录实际加载的模块来源。"""
    sdk = import_module("galbot_sdk")
    print(f"银河 SDK 模块 {sdk.__file__}", flush=True)
    return sdk


def check_sdk_watchdog(watchdog, session, now_ns):
    """SDK 侧进程独立计时，ROS 停滞或 IPC 无数据时也可主动停车。"""
    if watchdog.expired(now_ns):
        session.stop()
        raise RuntimeError("银河 SDK 指令输入超时。请重启遥控入口。")


def newest_command(connection, first_packet, ready_ns):
    """取最新速度，保留同批各轴的零值，返回最后一条真实全零帧的时间。"""
    packet = first_packet
    latest = None
    stop_ns = None
    stopped_axes = [False] * len(STOP)
    connection.setblocking(False)
    try:
        for _ in range(256):
            if not packet:
                return None
            sent_ns, *values = PACKET.unpack(packet)
            command = checked_velocity(*values)
            if sent_ns >= ready_ns:
                if latest is not None and sent_ns < latest[0]:
                    raise RuntimeError("银河 SDK 指令时间倒退")
                latest = (sent_ns, command)
                stopped_axes = [seen or value == 0.0 for seen, value in zip(stopped_axes, command)]
                if command == STOP:
                    stop_ns = sent_ns
            try:
                packet = connection.recv(PACKET.size + 1)
            except BlockingIOError:
                break
        else:
            raise RuntimeError("银河 SDK 指令队列积压过多")
    finally:
        connection.settimeout(WATCHDOG_PERIOD)
    if latest is None:
        return None
    sent_ns, command = latest
    bounded = tuple(0.0 if stopped else value for stopped, value in zip(stopped_axes, command))
    return sent_ns, bounded, stop_ns


def serve_sdk(connection, session, clock=time.monotonic_ns):
    """先预热 SDK，随后丢弃就绪之前的消息，异常或断开时停车。"""
    watchdog = CommandWatchdog()
    connection.settimeout(WATCHDOG_PERIOD)
    try:
        session.connect()
        ready_ns = clock()
        if connection.send(SDK_READY) != len(SDK_READY):
            raise RuntimeError("银河 SDK 就绪通知未完整发送")
        while True:
            try:
                packet = connection.recv(PACKET.size + 1)
            except socket.timeout:
                check_sdk_watchdog(watchdog, session, clock())
                continue
            if not packet:
                return
            latest = newest_command(connection, packet, ready_ns)
            now_ns = clock()
            check_sdk_watchdog(watchdog, session, now_ns)
            if latest is None:
                continue
            sent_ns, command, stop_ns = latest
            if not 0 <= now_ns - sent_ns < COMMAND_TIMEOUT_NS:
                session.stop()
                raise RuntimeError("银河 SDK 收到过期速度。请重启遥控入口。")
            if not watchdog.ready and (
                stop_ns is None or not 0 <= now_ns - stop_ns < COMMAND_TIMEOUT_NS
            ):
                continue
            if not watchdog.accept(command, sent_ns, now_ns) or command == STOP:
                session.stop()
            elif not session.drive(command, sent_ns):
                return
    finally:
        session.close()


def sdk_environment(sdk_dir):
    """独立设置 SDK 搜索路径，阻止 ROS 和旧 SDK 的库搜索路径继承到 SDK 进程。"""
    library = Path(sdk_dir).resolve(strict=True)
    if not library.is_dir() or not (library / "libgalbot_sdk.so.1.10.0").is_file():
        raise ValueError(f"找不到银河 SDK 1.10.0 库目录 {library}")
    env = os.environ.copy()
    env["PYTHONPATH"] = str(library)
    env["LD_LIBRARY_PATH"] = str(library)
    env["PYTHONNOUSERSITE"] = "1"
    env.pop("LD_PRELOAD", None)
    env.pop("PYTHONHOME", None)
    # ROS 图只在本机独立域，银河 SDK 不继承遥控服务的 DDS 发现约束。
    env.pop("ROS_LOCALHOST_ONLY", None)
    env.pop("ROS_DOMAIN_ID", None)
    return env


class SdkWorker:
    """在 ROS 外创建 SDK 进程。只有当前桥接器可以通过本地套接字发送速度。"""

    def __init__(self, clock=time.monotonic_ns):
        """启动 SDK 子进程后立即返回，后续由 ROS 定时器检查握手。"""
        self._env = sdk_environment(os.environ.get("GALBOT_SDK_DIR", SDK_DEFAULT_DIR))
        self._process = None
        self._connection = None
        self._clock = clock
        self._startup_deadline_ns = clock() + SDK_STARTUP_TIMEOUT_NS
        self._ready = False
        self._start()

    def _start(self):
        """在隔离解释器中通行同一份源码的 SDK 模式，避免导入 rclpy。"""
        parent, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
        try:
            with child:
                self._process = subprocess.Popen(
                    ["/usr/bin/python3", str(Path(__file__).resolve()), "--sdk-worker",
                     str(child.fileno())],
                    env=self._env, pass_fds=(child.fileno(),), start_new_session=True,
                )
            parent.setblocking(False)
        except BaseException:
            parent.close()
            raise
        self._connection = parent

    def check(self):
        """非阻塞处理就绪通知，在 30 秒内等到握手，子进程失效则结束桥接。"""
        if self._process.poll() is not None:
            raise RuntimeError(f"银河 SDK 进程已退出，状态码 {self._process.returncode}")
        if self._ready:
            return True
        if self._clock() >= self._startup_deadline_ns:
            raise RuntimeError("银河 SDK 预热超过 30 秒，请检查 SDK 与厂家服务")
        try:
            packet = self._connection.recv(len(SDK_READY) + 1)
        except BlockingIOError:
            return False
        if packet != SDK_READY:
            raise RuntimeError("银河 SDK 就绪通知无效或连接已断开")
        self._ready = True
        return True

    def send(self, command, sent_ns):
        """通过单个完整数据包传递已校验速度和接收时间，不阻塞 ROS。"""
        if not self.check():
            raise RuntimeError("银河 SDK 尚未就绪")
        packet = PACKET.pack(sent_ns, *command)
        if self._connection.send(packet) != len(packet):
            raise RuntimeError("银河 SDK 指令未完整发送")

    def close(self):
        """关闭套接字通知子进程停车，等待 SDK 完成清理并报告异常退出。"""
        if self._connection is not None:
            self._connection.close()
        if self._process is None:
            return
        try:
            status = self._process.wait(timeout=3.0)
        except subprocess.TimeoutExpired as error:
            self._process.kill()
            self._process.wait()
            raise RuntimeError("银河 SDK 停车和释放超时，需确认实际底盘状态") from error
        if status != 0:
            raise RuntimeError(f"银河 SDK 停车或释放失败，状态码 {status}")


class BaseBridge:
    """在 ROS 侧验证速度、管理超时，并允许完全无 SDK 的干运行。"""

    def __init__(self, dry_run, worker_factory=SdkWorker, clock=time.monotonic_ns,
                 log=print, on_ready=lambda: None):
        """干运行时不创建 SDK 子进程，不加载 SDK 或检查 SDK 路径。"""
        self._worker = None if dry_run else worker_factory()
        self._watchdog = CommandWatchdog()
        self._clock = clock
        self._log = log
        self._last_command = STOP
        self._ready = dry_run
        self._on_ready = on_ready

    def receive(self, message):
        """只将收到的合法新指令传给 SDK，报告异常给 ROS 退出流程。"""
        if not self._ready:
            return
        command = checked_twist(message)
        now = self._clock()
        self._check_timeout(now)
        if self._watchdog.accept(command, now, now):
            self._send(command, now)

    def tick(self):
        """由 ROS wall timer 调用，即使没有 Twist 回调也检查超时及子进程。"""
        if self._worker is not None and self._worker.check() and not self._ready:
            self._ready = True
            self._on_ready()
        self._check_timeout(self._clock())

    def close(self):
        """停机时让 SDK 子进程停车并释放，干运行只记录状态变化。"""
        if self._worker is not None:
            self._worker.close()
        else:
            self._send(STOP, self._clock())

    def _check_timeout(self, now):
        """速度链路超时后停车并退出，重启后由手柄状态机要求重新使能。"""
        if self._watchdog.expired(now):
            self._send(STOP, now)
            raise RuntimeError("银河底盘速度输入超时。请重启遥控入口。")

    def _send(self, command, now):
        """真实模式转发本次命令。干运行仅记录速度变化，便于验证操作。"""
        if self._worker is not None:
            self._worker.send(command, now)
        elif command != self._last_command:
            x, waist, torso, yaw = command
            self._log(f"干运行 linear.x={x:.3f} waist={waist:.3f} torso={torso:.3f} angular.z={yaw:.3f}")
        self._last_command = command


def make_ros_node(Node, ParameterDescriptor, Twist, Bool, qos, ready_qos, Clock, ClockType):
    """创建 Foxy 桥接节点，SDK 子进程不会进入此分支。"""
    node = Node("galbot_base_bridge")
    bridge = None
    try:
        readonly = ParameterDescriptor(read_only=True)
        dry_run = node.declare_parameter("dry_run", True, readonly).value
        if type(dry_run) is not bool:
            raise ValueError("dry_run 必须为布尔值")
        ready = node.create_publisher(Bool, "/galbot_joy/sdk_ready", ready_qos)
        bridge = BaseBridge(dry_run, log=node.get_logger().info,
                            on_ready=lambda: ready.publish(Bool(data=True)))
        node.create_subscription(Twist, "/galbot_joy/cmd_vel", bridge.receive, qos)
        node.create_timer(WATCHDOG_PERIOD, bridge.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
    except BaseException:
        try:
            if bridge is not None:
                bridge.close()
        finally:
            node.destroy_node()
        raise
    return node, bridge


def run_ros_bridge():
    """运行 ROS 入口，退出前优先停车并关闭 SDK 进程。"""
    import rclpy
    from geometry_msgs.msg import Twist
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
    from std_msgs.msg import Bool

    qos = QoSProfile(
        depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.VOLATILE,
    )
    ready_qos = QoSProfile(
        depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )
    rclpy.init()
    signal.signal(signal.SIGTERM, stop_on_signal)
    node = None
    try:
        node, bridge = make_ros_node(
            Node, ParameterDescriptor, Twist, Bool, qos, ready_qos, Clock, ClockType
        )
        try:
            rclpy.spin(node)
        finally:
            bridge.close()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def stop_on_signal(_signum, _frame):
    """让收到 SIGTERM 的进程按和 Ctrl-C 相同的路径执行停车清理。"""
    raise KeyboardInterrupt


def main():
    """在 ROS 桥和独立 SDK 进程间分流，并返回失败状态供 launch 关闭整组节点。"""
    try:
        if len(sys.argv) == 3 and sys.argv[1] == "--sdk-worker":
            # systemd 给整组发 SIGINT，SDK 依赖父进程断开 IPC 后完成停车和清理。
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            signal.signal(signal.SIGTERM, stop_on_signal)
            with socket.socket(fileno=int(sys.argv[2])) as connection:
                monitor = select.poll()
                monitor.register(connection, select.POLLHUP | select.POLLERR)
                session = SdkSession(load_galbot_sdk, connected=lambda: not monitor.poll(0),
                                     log=lambda message: print(message, flush=True))
                serve_sdk(connection, session)
        else:
            run_ros_bridge()
    except KeyboardInterrupt:
        return 0
    except Exception as error:
        print(f"银河底盘桥接失败。 {error}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
