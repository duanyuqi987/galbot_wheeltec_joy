#!/usr/bin/python3
"""只从指定 by-id 的飞智接收器发布 Joy，设备消失即结束本次连接。"""

from contextlib import ExitStack
import os
from pathlib import Path
import select
import stat
import struct
import sys
import threading
import time
from typing import NamedTuple

EVENT = struct.Struct("=IhBB")
BUTTON, AXIS, INITIAL = 0x01, 0x02, 0x80
BY_ID = Path("/dev/input/by-id")
EVENT_SUFFIX = "-event-joystick"
A_BUTTON, B_BUTTON, X_BUTTON, Y_BUTTON, LB_BUTTON, RB_BUTTON = range(6)
SHOULDERS = (LB_BUTTON, RB_BUTTON)
FACE_BUTTONS = (A_BUTTON, B_BUTTON, X_BUTTON, Y_BUTTON)
STICK_AXES = (0, 1, 3, 4)
TRIGGER_AXES = (2, 5)
HAT_AXES = (6, 7)
HAT_INPUT_CODES = (0x10, 0x11)  # Linux ABS_HAT0X, ABS_HAT0Y
TRIGGER_DEADZONE = 0.05
POLL_TIMEOUT_MS = 25
READER_TIMEOUT_NS = 150_000_000
INITIAL_TIMEOUT_NS = 5_000_000_000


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


def verify_hat_mapping(fd, axes, required):
    """核对 joydev 轴 6/7 的内核映射，缺少必需的十字键或映射不符时拒绝绑定。"""
    import fcntl

    if axes <= HAT_AXES[-1]:
        if required or axes > HAT_AXES[0]:
            raise ValueError("接收器缺少完整的十字键轴 6/7")
        return
    mapping = fcntl.ioctl(fd, 0x80406A32, bytes(64))  # JSIOCGAXMAP
    if tuple(mapping[index] for index in HAT_AXES) != HAT_INPUT_CODES:
        raise ValueError("接收器的十字键轴 6/7 映射与 ABS_HAT0X/Y 不符")


def hat_centered(axes):
    """有十字键时必须严格回中。旧设备没有十字轴时允许通过。"""
    return all(axes[index] == 0.0 for index in HAT_AXES if index < len(axes))


class JoyState:
    """新连接收到完整初始化帧后才允许发布，沿用 SDL 坐标和比例。"""

    def __init__(self, axes, buttons, deadzone=0.12, *, check_hat_at_press=False):
        """检查飞智固定轴键映射，使用与控制节点一致的摇杆死区。"""
        if axes <= max(TRIGGER_AXES) or buttons <= RB_BUTTON:
            raise ValueError("接收器缺少摇杆、肩键或扳机")
        if not 0.0 <= deadzone < 1.0:
            raise ValueError("摇杆死区必须在 [0, 1) 内")
        self._deadzone = deadzone
        self._check_hat_at_press = check_hat_at_press
        self.axes = [0.0] * axes
        self.buttons = [0] * buttons
        self._initial = set()
        self.release_generation = {button: 0 for button in SHOULDERS}
        self.press_generation = {button: 0 for button in FACE_BUTTONS}
        self.eligible_mask = 0
        self.lb_pressed_with_trigger = False

    def _trigger_held(self):
        """返回当前至少一个扳机已经超过压力死区。"""
        return any((1.0 - self.axes[index]) / 2 > TRIGGER_DEADZONE
                   for index in TRIGGER_AXES)

    def _neutral_at_press(self):
        """检查按下面键这一刻的肩键、摇杆与扳机状态。"""
        return (
            self.complete
            and not any(self.buttons[index] for index in SHOULDERS)
            and all(abs(self.axes[index]) <= self._deadzone for index in STICK_AXES)
            and not self._trigger_held()
            and (not self._check_hat_at_press or hat_centered(self.axes))
        )

    def _update_button(self, index, value, initial):
        """保留真实的肩键释放和面键按下，初始化与重复值不产生新沿。"""
        previous = self.buttons[index]
        if not initial and previous != value:
            if index == LB_BUTTON:
                self.lb_pressed_with_trigger = bool(value and self._trigger_held())
            if index in self.release_generation and not value:
                self.release_generation[index] += 1
            if index in self.press_generation and value:
                self.press_generation[index] += 1
                bit = 1 << index
                self.eligible_mask &= ~bit
                if self._neutral_at_press():
                    self.eligible_mask |= bit
        self.buttons[index] = value

    @property
    def complete(self):
        """只有每个轴、按钮的初始状态都已收到才对外发布。"""
        return len(self._initial) == len(self.axes) + len(self.buttons)

    def ingest(self, packet):
        """应用完整的 joydev 事件，丢包导致内核重发 INIT 时要求重启。"""
        for _, value, kind, index in EVENT.iter_unpack(packet):
            initial = bool(kind & INITIAL)
            if initial and self.complete:
                raise RuntimeError("手柄事件积压，等待重建连接")
            kind &= ~INITIAL
            if kind == AXIS:
                self.axes[index] = -max(-32767, value) / 32767.0
            elif kind == BUTTON and value in (0, 1):
                self._update_button(index, value, initial)
            else:
                raise ValueError("接收器事件格式异常")
            if initial:
                self._initial.add((kind, index))


class JoySnapshot(NamedTuple):
    """读取线程确认的一份不可变输入，时间戳随快照一起保留。"""

    axes: tuple
    buttons: tuple
    lb_generation: int
    rb_generation: int
    press_generations: tuple
    eligible_mask: int
    stamp_ns: int
    lb_pressed_with_trigger: bool = False

    def frame_id(self, receiver_id):
        """序列化接收器、两肩键释放、四面键按下和最新按下的中立资格。"""
        fields = (receiver_id, self.lb_generation, self.rb_generation,
                  *self.press_generations, self.eligible_mask)
        return "galbot_joy_v2/" + "/".join(str(value) for value in fields)


class JoyReader:
    """独占读取手柄设备，ROS 定时器只复制最近一次完整排空后的状态。"""

    def __init__(self, state, wait_for_input, read_packet, clock=time.monotonic_ns,
                 wall_clock=time.time_ns):
        """初始化单读者；等待和读取函数分别须是有限轮询和非阻塞读取。"""
        self._state = state
        self._wait_for_input = wait_for_input
        self._read_packet = read_packet
        self._clock = clock
        self._wall_clock = wall_clock
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="galbot-joy-reader")
        self._last_progress_ns = None
        self._initial_deadline_ns = clock() + INITIAL_TIMEOUT_NS
        self._stamp_ns = 0
        self._published_progress_ns = None
        self._fault = None

    def start(self):
        """启动唯一的设备读者，启动本身不等待首批事件。"""
        self._thread.start()

    def close(self):
        """通知读者退出并等待完成，调用方随后才可关闭设备句柄。"""
        self._stop.set()
        if self._thread.ident is not None:
            self._thread.join()

    def _read_ready(self):
        """按原顺序读取到 EAGAIN，持续繁忙或 EOF 视为接收器故障。"""
        packets = []
        for _ in range(4):
            try:
                packet = self._read_packet()
            except BlockingIOError:
                return packets
            if not packet:
                raise RuntimeError("飞智接收器已断开")
            packets.append(packet)
        raise RuntimeError("飞智接收器事件持续积压")

    def _apply(self, packets):
        """发布一个原子状态更新，空轮询也更新健康期，任何失联都保持失效。"""
        with self._lock:
            try:
                for packet in packets:
                    self._state.ingest(packet)
                stamp_ns = self._wall_clock()
                now = self._clock()
                if self._reader_overdue(now):
                    raise RuntimeError("飞智接收器读取线程超时")
                if now >= self._initial_deadline_ns and not self._state.complete:
                    raise RuntimeError("飞智接收器初始状态接收超时")
                self._stamp_ns = stamp_ns
                self._last_progress_ns = now
            except Exception as error:
                self._fault = error
                return False
            return True

    def _run(self):
        """收到可读事件就排空，不调用 ROS；读错只留给发布侧处理。"""
        try:
            while not self._stop.is_set():
                ready = self._wait_for_input()
                if self._stop.is_set():
                    return
                packets = self._read_ready() if ready else ()
                if not self._apply(packets):
                    return
        except Exception as error:
            with self._lock:
                self._fault = error

    def _reader_overdue(self, now):
        """仅在线程建立心跳后计算停顿，首次读取得益于独立的初始化期限。"""
        return (self._last_progress_ns is not None and
                now - self._last_progress_ns >= READER_TIMEOUT_NS)

    def snapshot(self):
        """复制新鲜完整快照，同一读取心跳只发布一次。"""
        with self._lock:
            now = self._clock()
            if self._fault is not None:
                raise RuntimeError(f"飞智接收器读取失败。 {self._fault}") from self._fault
            if self._reader_overdue(now):
                raise RuntimeError("飞智接收器读取线程超时")
            if not self._state.complete:
                if now >= self._initial_deadline_ns:
                    raise RuntimeError("飞智接收器初始状态接收超时")
                return None
            if self._last_progress_ns == self._published_progress_ns:
                return None
            self._published_progress_ns = self._last_progress_ns
            return JoySnapshot(
                tuple(self._state.axes),
                tuple(self._state.buttons),
                self._state.release_generation[LB_BUTTON],
                self._state.release_generation[RB_BUTTON],
                tuple(self._state.press_generation[button] for button in FACE_BUTTONS),
                self._state.eligible_mask,
                self._stamp_ns,
                self._state.lb_pressed_with_trigger,
            )


def wait_for_input(poller, timeout_ms=POLL_TIMEOUT_MS):
    """在限定时间内等待输入，设备错误优先于同一轮已就绪的可读位。"""
    events = poller.poll(timeout_ms)
    fault = select.POLLERR | select.POLLHUP | select.POLLNVAL
    if any(flags & fault for _, flags in events):
        raise RuntimeError("飞智接收器已断开")
    return any(flags & select.POLLIN for _, flags in events)


class BoundReceiver:
    """保持唯一的设备身份和当前按键，拔出后交给 systemd 重新启动。"""

    def __init__(self, event_path, expected_name, resources, deadzone=0.12, *,
                 check_hat=False, require_hat=False, poll_timeout_ms=POLL_TIMEOUT_MS):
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
        event_fd, joystick_fd = self._fds
        if check_hat or require_hat:
            verify_hat_mapping(joystick_fd, axes, require_hat)
        poller = select.poll()
        poller.register(event_fd, 0)
        poller.register(joystick_fd, select.POLLIN)
        self._reader = JoyReader(
            JoyState(axes, buttons, deadzone, check_hat_at_press=check_hat or require_hat),
            lambda: wait_for_input(poller, poll_timeout_ms),
            lambda: os.read(joystick_fd, EVENT.size * 64),
        )
        # ExitStack 后入先出，确保读者退出后才关闭两个设备。
        resources.callback(self._reader.close)
        self._reader.start()

    @staticmethod
    def _open(path, resources):
        """非阻塞打开字符设备，创建任何异常时都能释放之前的文件。"""
        fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
        resources.callback(os.close, fd)
        return fd

    def sample(self):
        """若设备改变、掉线或积压异常，退出当前连接，禁止旧输入续用。"""
        if [device_identity(path.stat()) for path in self._paths] != self._identities:
            raise RuntimeError("飞智接收器已断开或重新枚举")
        return self._reader.snapshot()


def open_first_connection(path, name, resources, deadzone=0.12):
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
                    # 后续快照保留肩键释放、面键按下和事件当时的中立资格。
                    msg.header.frame_id = state.frame_id(receiver_id)
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
                        state.stamp_ns, 1_000_000_000
                    )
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
