#!/usr/bin/python3
"""只从指定 by-id 的飞智接收器发布 Joy，设备消失即结束本次连接。"""

from contextlib import ExitStack
import os
from pathlib import Path
import select
import stat
import struct
import sys
import time

EVENT = struct.Struct("=IhBB")
BUTTON, AXIS, INITIAL = 0x01, 0x02, 0x80
BY_ID = Path("/dev/input/by-id")
EVENT_SUFFIX = "-event-joystick"
LB_BUTTON = 4


def joystick_path(event_path):
    """从稳定的 evdev 路径推导同一接收器的 joydev 路径。"""
    if event_path.parent != BY_ID or not event_path.name.endswith(EVENT_SUFFIX):
        raise ValueError("必须指定 /dev/input/by-id/...-event-joystick")
    return event_path.with_name(event_path.name[:-len(EVENT_SUFFIX)] + "-joystick")


def device_identity(metadata):
    """比较设备节点身份，拔插即使复用了原编号，也不继承已打开状态。"""
    if not stat.S_ISCHR(metadata.st_mode):
        raise ValueError("接收器路径不是字符设备")
    return (metadata.st_dev, metadata.st_ino, metadata.st_rdev)


def input_parent(metadata):
    """按设备号定位到 sysfs input 节点，确认两个接口来自同一输入设备。"""
    device = f"{os.major(metadata.st_rdev)}:{os.minor(metadata.st_rdev)}"
    return (Path("/sys/dev/char") / device).resolve(strict=True).parent


def joydev_info(fd):
    """从 Linux joydev 获取设备名及轴和按钮数量。"""
    import fcntl

    name_size = 128
    name = fcntl.ioctl(fd, 0x80006A13 | (name_size << 16), bytes(name_size))
    axes = fcntl.ioctl(fd, 0x80016A11, bytes(1))[0]
    buttons = fcntl.ioctl(fd, 0x80016A12, bytes(1))[0]
    return name.split(b"\x00", 1)[0].decode("utf-8"), axes, buttons


class JoyState:
    """新连接收到完整初始化帧后才允许发布，沿用 SDL 坐标和比例。"""

    def __init__(self, axes, buttons, deadzone=0.12):
        """至少需要左摇杆的两条轴和 LB 的第五个按钮。"""
        if axes < 2 or buttons <= LB_BUTTON or not 0.0 <= deadzone < 1.0:
            raise ValueError("接收器缺少左摇杆或 LB 按钮，或死区无效")
        self.axes = [0.0] * axes
        self.buttons = [0] * buttons
        self._initial = set()
        self._deadzone = deadzone
        self._released_lb = False
        self.release_generation = 0

    @property
    def complete(self):
        """只有每个轴、按钮的初始状态都已收到才对外发布。"""
        return len(self._initial) == len(self.axes) + len(self.buttons)

    def requires_neutral(self):
        """同批松键又按住时保留停车门禁，直到真实松键并归中。"""
        if self._released_lb and not self.buttons[LB_BUTTON] and all(
            abs(axis) <= self._deadzone for axis in self.axes[:2]
        ):
            self._released_lb = False
        return self._released_lb

    def ingest(self, packet):
        """应用完整的 joydev 事件，丢包导致内核重发 INIT 时要求重启。"""
        established = self.complete
        for _, value, kind, index in EVENT.iter_unpack(packet):
            initial = bool(kind & INITIAL)
            if established and initial:
                raise RuntimeError("手柄事件积压，等待重建连接")
            kind &= ~INITIAL
            if kind == AXIS:
                self.axes[index] = -max(-32767, value) / 32767.0
            elif kind == BUTTON and value in (0, 1):
                if not initial and index == LB_BUTTON and value == 0:
                    self._released_lb = True
                    self.release_generation += 1
                self.buttons[index] = value
            else:
                raise ValueError("接收器事件格式异常")
            if initial:
                self._initial.add((kind, index))


class BoundReceiver:
    """保持唯一的设备身份和当前按键，拔出后交给 systemd 重新启动。"""

    def __init__(self, event_path, expected_name, resources, deadzone):
        """只读打开两个 by-id 接口并验证设备名及相同的物理输入节点。"""
        self._paths = (event_path, joystick_path(event_path))
        self._fds = [self._open(path, resources) for path in self._paths]
        metadata = [os.fstat(fd) for fd in self._fds]
        self._identities = [device_identity(item) for item in metadata]
        if input_parent(metadata[0]) != input_parent(metadata[1]):
            raise RuntimeError("两个 by-id 接口来自不同接收器")
        name, axes, buttons = joydev_info(self._fds[1])
        # SDL 显示名通常少一个空格，joydev 在内核中显示 X-Box 360。
        if name.replace(" ", "") != expected_name.replace(" ", ""):
            raise RuntimeError(f"收到非预期手柄 {name!r}")
        self.state = JoyState(axes, buttons, deadzone)
        self._initialization_deadline = time.monotonic() + 5.0
        self._poll = select.poll()
        for fd in self._fds:
            self._poll.register(fd, select.POLLERR | select.POLLHUP)

    @staticmethod
    def _open(path, resources):
        """非阻塞打开字符设备，创建任何异常时都能释放之前的文件。"""
        fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
        resources.callback(os.close, fd)
        return fd

    def sample(self):
        """若设备改变、掉线或积压异常，退出当前连接，禁止旧输入续用。"""
        if self._poll.poll(0) or [
            device_identity(path.stat()) for path in self._paths
        ] != self._identities:
            raise RuntimeError("飞智接收器已断开或重新枚举")
        for _ in range(4):
            try:
                packet = os.read(self._fds[1], EVENT.size * 64)
            except BlockingIOError:
                if not self.state.complete and time.monotonic() >= self._initialization_deadline:
                    raise RuntimeError("飞智接收器初始状态接收超时")
                return self.state if self.state.complete else None
            if not packet:
                raise RuntimeError("飞智接收器已断开")
            self.state.ingest(packet)
        raise RuntimeError("飞智接收器事件持续积压")


def open_first_connection(path, name, resources, deadzone):
    """首次等待期间允许晚插入设备，失败的打开不会泄漏文件描述符。"""
    try:
        with ExitStack() as attempt:
            receiver = BoundReceiver(path, name, attempt, deadzone)
            resources.enter_context(attempt.pop_all())
            return receiver
    except (FileNotFoundError, PermissionError):
        return None


def run():
    """读取绑定设备并以 20 Hz 主动发布，在任何断开时结束驱动节点。"""
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
    from sensor_msgs.msg import Joy

    rclpy.init()
    node = Node("galbot_joy_device")
    try:
        path = Path(node.declare_parameter("device_path", "").value)
        name = node.declare_parameter("device_name", "Microsoft X-Box360 pad").value
        deadzone = node.declare_parameter("deadzone", 0.12).value
        qos = QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        publisher = node.create_publisher(Joy, "/galbot_joy/joy", qos)
        joystick_path(path)
        with ExitStack() as resources:
            receiver = None
            next_attempt = 0.0
            receiver_id = time.monotonic_ns()
            node.get_logger().info(f"等待飞智接收器 {path}")

            def publish():
                """首次连接前等待；连接成功后按快照发布，断开则退出。"""
                nonlocal receiver, next_attempt
                if receiver is None:
                    now = time.monotonic()
                    if now < next_attempt:
                        return
                    next_attempt = now + 0.25
                    receiver = open_first_connection(path, name, resources, deadzone)
                    if receiver is None:
                        return
                    node.get_logger().info(f"已绑定飞智接收器 {path}")
                try:
                    state = receiver.sample()
                except (OSError, RuntimeError, ValueError, IndexError):
                    # 空 Joy 清除 C++ 使能并停车，不会被当成归中。
                    publisher.publish(Joy())
                    raise
                if state is not None:
                    msg = Joy()
                    if not state.requires_neutral():
                        # 若 DDS 合并了中间停车帧，后续帧的使能周期仍会变化。
                        msg.header.frame_id = f"galbot_joy/{receiver_id}/{state.release_generation}"
                        msg.header.stamp = node.get_clock().now().to_msg()
                        msg.axes = state.axes
                        msg.buttons = state.buttons
                    publisher.publish(msg)

            node.create_timer(0.05, publish, clock=Clock(clock_type=ClockType.STEADY_TIME))
            rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    """设备节点失败时退出并让 launch 关闭剩余节点。"""
    try:
        run()
    except KeyboardInterrupt:
        return 0
    except Exception as error:
        print(f"飞智接收器连接结束。 {error}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
