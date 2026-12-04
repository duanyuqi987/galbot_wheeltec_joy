#!/usr/bin/python3
"""Route validated Galbot teleoperation commands to an independent G1 SDK worker."""

from dataclasses import replace
from importlib import import_module
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
import time

from galbot_arm_control import ArmController, ArmPlanRejected, ArmSourceExpired
from galbot_head_control import HeadController
from galbot_teleop_protocol import (
    COMMAND_TIMEOUT_NS, LEAN_LIMITS, MODE_ARM, MODE_BASE, MODE_HEAD, PACKET, SDK_READY, Command,
    CommandGate,
    PacketBatch, from_ros, pack, source_stamp_ns, unpack, validate, validate_ros_source, verify_order,
)
from galbot_torso_control import TorsoController

WATCHDOG_PERIOD = 0.02
SDK_DEFAULT_DIR = "/data/galbot/lib"
SDK_STARTUP_TIMEOUT_NS = 30_000_000_000
COMMAND_BATCH_LIMIT = 256


class SourceClock:
    """Logically separate the joystick sample time from the transport heartbeat."""

    def __init__(self):
        """Track the last sample mapping so repeat publications cannot renew permission."""
        self._stamp_ns = None
        self._sample_ns = None

    def sample(self, stamp, now_ns, wall_ns):
        """Translate original wall-clock age without extending repeated or older samples."""
        stamp_ns = source_stamp_ns(stamp)
        age_ns = wall_ns - stamp_ns
        if stamp_ns == 0 or not 0 <= age_ns < COMMAND_TIMEOUT_NS or age_ns > now_ns:
            return None
        if stamp_ns == self._stamp_ns:
            return self._sample_ns if now_ns - self._sample_ns < COMMAND_TIMEOUT_NS else None
        sample_ns = now_ns - age_ns
        if self._sample_ns is not None and sample_ns < self._sample_ns:
            return None
        self._stamp_ns = stamp_ns
        self._sample_ns = sample_ns
        return sample_ns


def deadline_exceeded(sample_ns, now_ns):
    """Treat missing evidence as idle and enforce the exact 300 ms boundary otherwise."""
    return sample_ns is not None and now_ns - sample_ns >= COMMAND_TIMEOUT_NS


class ScopedCommandInterrupted(Exception):
    """Report queued revocation while a scoped command is being prepared."""


class ScopedToolInterrupted(Exception):
    """Revoke only the moving tool while a valid discrete arm point remains authorized."""


class SdkSession:
    """在独立进程内创建 G1 SDK 实例，初始化期间只连接服务。"""

    def __init__(self, load_sdk, clock=time.monotonic_ns, connected=lambda: True,
                 log=print, wall_clock=time.time_ns, arm_factory=ArmController, *,
                 torso_factory=TorsoController, head_enabled=False):
        """保存延迟加载器、手臂配置工厂及单调时钟，不调用 SDK。"""
        self._load_sdk = load_sdk
        self._clock = clock
        self._wall_clock = wall_clock
        self._connected = connected
        self._log = log
        self._arm_factory = arm_factory
        self._torso_factory = torso_factory
        self._head_enabled = head_enabled
        self._sdk = None
        self._robot = None
        self._stop_needed = False
        self._torso = None
        self._arms = None
        self._head = None
        self.accepted_scoped = None

    def connect(self):
        """启动 SDK，初始化失败交给调用者统一清理并退出。"""
        self._sdk = self._load_sdk()
        self._robot = self._sdk.GalbotRobot.get_instance(self._sdk.MachineType.G1)
        if self._robot is None or not self._robot.init(set()) or not self._robot.is_running():
            raise RuntimeError("银河 G1 SDK 初始化失败")

        self._torso = self._torso_factory(self._robot, self._sdk, self._clock, self._wall_clock)
        self._arms = self._arm_factory(self._robot, self._sdk, self._clock, self._wall_clock)
        self._arms.prepare()
        if self._head_enabled:
            self._head = HeadController(self._robot, self._sdk, self._clock, self._wall_clock)
            self._head.prepare()
        self._log("银河 G1 SDK 已就绪。请松开 LB 和 RB 并将双摇杆归中，再使用对应肩键操作。")

    def _require_current(self, sent_ns, *, arm=False):
        """校验连接与原始时效，只有 IPC 仍在线的 ARM 单帧允许局部撤销。"""
        age = self._clock() - sent_ns
        connected = self._connected()
        if arm and connected and age >= COMMAND_TIMEOUT_NS:
            raise ArmSourceExpired("银河 SDK 发送前指令已超时。")
        if not connected or not 0 <= age < COMMAND_TIMEOUT_NS:
            raise RuntimeError("银河 SDK 发送前指令已超时或连接断开。请重启遥控入口。")
        return (COMMAND_TIMEOUT_NS - age) / 1_000_000_000

    def validate_command(self, command):
        """Reject routes that require a different, explicitly enabled SDK entry point."""
        if command.mode in LEAN_LIMITS:
            raise ValueError("当前 SDK 会话未启用躯干俯仰遥控")
        if command.mode == MODE_HEAD and not self._head_enabled:
            raise ValueError("当前 SDK 会话未启用头部遥控")

    def apply(self, command, sent_ns, check_pending=lambda: None):
        """Stop other scopes before routing one validated body, arm, or head command."""
        command = validate(command)
        self.validate_command(command)
        if command.mode == MODE_BASE:
            self.accepted_scoped = None
            self._arms.stop()
            if self._head is not None:
                self._head.stop()
            return self.drive(command.body, sent_ns)

        self._stop_base()
        self._torso.stop()
        if not self._connected():
            return False

        arm = command.mode == MODE_ARM

        def verify_current(*, tool=False):
            """Check source freshness and apply queued tool cancellation only to tool writes."""
            if arm and deadline_exceeded(sent_ns, self._clock()):
                self._require_current(sent_ns, arm=True)
            tool_revoked = check_pending()
            remaining = self._require_current(sent_ns, arm=arm)
            if tool and tool_revoked:
                raise ScopedToolInterrupted()
            return remaining

        if command.mode == MODE_HEAD:
            self._arms.stop()
            self._head.drive(command, verify_current)
        else:
            if self._head is not None:
                self._head.stop()
            if command.point_id and command.gripper:
                try:
                    self._arms.drive(command, verify_current,
                                     verify_tool=lambda: verify_current(tool=True))
                except ScopedToolInterrupted:
                    self._arms.stop_tool()
                    command = replace(command, gripper=0.0)
            else:
                self._arms.drive(command, verify_current)
        # Later accepted commands can retain or add active components. Any release or
        # reversal of a previous component must pass through scoped stop first.
        self.accepted_scoped = command if command.moving else None
        return True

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

    def stop_arm(self):
        """Hold the owned arm and its grasp while leaving the active SDK connection open."""
        if self.accepted_scoped is not None and self.accepted_scoped.mode == MODE_ARM:
            self.accepted_scoped = None
        if self._arms is not None:
            self._arms.stop()

    def stop(self):
        """Always attempt base, leg, and owned arm and head cleanup independently."""
        self.accepted_scoped = None
        if self._torso is None:
            return
        errors = []
        operations = [self._stop_base, self._torso.stop]
        if self._arms is not None:
            operations.append(self._arms.stop)
        if self._head is not None:
            operations.append(self._head.stop)
        for operation in operations:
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


def check_sdk_watchdog(session, last_received_ns, last_motion_ns, now_ns):
    """Stop on loss of the IPC transport or the currently active source authorization."""
    if (deadline_exceeded(last_received_ns, now_ns) or
            deadline_exceeded(last_motion_ns, now_ns)):
        session.stop()
        raise RuntimeError("银河 SDK 指令输入超时。请重启遥控入口。")


def queued_packets(connection, capacity):
    """Read complete ready packets, failing closed when the pending queue exceeds its bound."""
    packets = []
    connection.setblocking(False)
    try:
        while True:
            try:
                packet = connection.recv(PACKET.size + 1)
            except BlockingIOError:
                return packets
            if len(packets) >= capacity:
                raise RuntimeError("银河 SDK 指令队列积压过多")
            packets.append(packet)
            if not packet:
                return packets
    finally:
        connection.settimeout(WATCHDOG_PERIOD)


def _scoped_sample_order(command, sample_ns, live, dispatched):
    """Ignore an identical retransmission and distinguish older or conflicting motion."""
    if not live or command.mode == MODE_BASE or not command.moving or dispatched is None:
        return None
    previous_ns, previous = dispatched
    if sample_ns == previous_ns and command == previous:
        return "repeat"
    if sample_ns <= previous_ns:
        return "revoke"
    return None


def newest_command(connection, first_packet, ready_ns, previous=None, buffered=(), active=None,
                   *, validate_command=None, dispatched=None, height_recovery_rate=0.0):
    """Coalesce packets while preserving scoped and active height recovery revocation."""
    batch = PacketBatch(previous, active)
    height_revoked = False
    packets = [first_packet, *buffered]
    if packets[-1]:
        packets.extend(queued_packets(connection, COMMAND_BATCH_LIMIT - len(packets)))
    for packet in packets:
        if not packet:
            return None
        sample_ns, command, live = unpack(packet)
        if validate_command is not None:
            validate_command(command)
        if not live or sample_ns >= ready_ns:
            order = _scoped_sample_order(command, sample_ns, live, dispatched)
            if order == "repeat":
                continue
            batch.add(sample_ns, command, live)
            if height_recovery_rate and live and command.mode == MODE_BASE:
                height = command.body[2]
                if not height or (height < 0) != (height_recovery_rate < 0):
                    height_revoked = True
            if order == "revoke":
                batch.cancel = True
    latest = batch.result()
    if latest is None:
        return None
    sample_ns, command, zero_ns, live, crossed = latest
    if height_revoked and command.mode == MODE_BASE:
        x, waist, _, yaw = command.body
        command = replace(command, body=(x, waist, 0.0, yaw))
    physical_ns = batch.physical_neutral_ns if not batch.cancel else None
    return (sample_ns, command, zero_ns, live, crossed, batch.scope_revoked, physical_ns,
            batch.oldest_arm_motion_ns)


def check_scoped_queue(connection, buffered, scan, ready_ns, validate_command, dispatched):
    """Preserve pending packet order and refuse to finish work revoked by any later packet."""
    packets = queued_packets(connection, COMMAND_BATCH_LIMIT - len(buffered))
    buffered.extend(packets)
    for packet in packets:
        if not packet:
            raise ScopedCommandInterrupted()
        sample_ns, command, live = unpack(packet)
        validate_command(command)
        if live and sample_ns < ready_ns:
            continue
        order = _scoped_sample_order(command, sample_ns, live, dispatched)
        if order == "repeat":
            continue
        if order == "revoke":
            raise ScopedCommandInterrupted()
        scan.add(sample_ns, command, live)
    if scan.scope_revoked:
        raise ScopedCommandInterrupted()
    return scan.tool_revoked


def apply_current_motion(session, connection, command, sample_ns, ready_ns, buffered,
                         validate_command):
    """Share pending-packet checks across the independent scoped operations."""
    if command.mode == MODE_BASE:
        return session.apply(command, sample_ns)
    scan = PacketBatch(command, active_command=command)
    scan.add(sample_ns, command, True)
    return session.apply(
        command, sample_ns, lambda: check_scoped_queue(
            connection, buffered, scan, ready_ns, validate_command, (sample_ns, command),
        ),
    )


def serve_sdk(connection, session, clock=time.monotonic_ns, *, validate_command=None,
              apply_body=None, arm_expiry_local=False):
    """Warm up read-only, then enforce source deadlines and new-epoch zero barriers."""
    gate = CommandGate()
    last_received_ns = None
    last_motion_ns = None
    last_scoped_sample = None
    rejected_arm_epoch = None
    arm_release_required = False
    arm_resume_after_ns = None
    buffered = []
    blocked_body = ()
    skip_buffered_motion = False

    def reject_arm(epoch, error, *, physical_release=False):
        """Latch arm revocation until a later real, fresh zero restores authority."""
        nonlocal last_motion_ns, rejected_arm_epoch, arm_release_required
        session.stop_arm()
        last_motion_ns = None
        gate.armed = False
        if rejected_arm_epoch != epoch:
            print(f"机械臂目标已停止：{error}。请松开 LB 并将摇杆归中。", flush=True)
        rejected_arm_epoch = epoch
        arm_release_required = arm_release_required or physical_release

    def watchdog(now_ns, *, received=False):
        """An open ARM transport can outlive an expired source, but cannot renew its motion."""
        nonlocal last_received_ns
        if arm_expiry_local and gate.last is not None and gate.last.mode == MODE_ARM:
            if received:
                # Receiving a valid IPC packet proves connectivity, even for replayed source data.
                last_received_ns = now_ns
            check_sdk_watchdog(session, last_received_ns, None, now_ns)
            if deadline_exceeded(last_motion_ns, now_ns):
                reject_arm(gate.last.epoch, "手臂原始输入已过期", physical_release=True)
                return True
            return False
        check_sdk_watchdog(session, last_received_ns, last_motion_ns, now_ns)
        return False

    if validate_command is None:
        validate_command = session.validate_command
    connection.settimeout(WATCHDOG_PERIOD)
    try:
        session.connect()
        ready_ns = clock()
        if connection.send(SDK_READY) != len(SDK_READY):
            raise RuntimeError("银河 SDK 就绪通知未完整发送")
        while True:
            if buffered:
                packet, *remaining = buffered
                buffered.clear()
            else:
                try:
                    packet = connection.recv(PACKET.size + 1)
                except socket.timeout:
                    watchdog(clock())
                    continue
                remaining = ()
            if not packet:
                return
            latest = newest_command(connection, packet, ready_ns, gate.last, remaining,
                                    session.accepted_scoped, validate_command=validate_command,
                                    dispatched=last_scoped_sample,
                                    height_recovery_rate=getattr(session, "height_recovery_rate", 0.0))
            suppress_motion, skip_buffered_motion = skip_buffered_motion, False
            now_ns = clock()
            if watchdog(now_ns, received=True):
                now_ns = clock()
            if latest is None:
                continue
            last_received_ns = now_ns
            (sample_ns, command, zero_ns, live, crossed_scope_boundary, scope_revoked,
             physical_ns, oldest_arm_ns) = latest
            if blocked_body:
                command = command.with_speeds(tuple(
                    0.0 if index in blocked_body else speed
                    for index, speed in enumerate(command.speeds)
                ))
                blocked_body = ()
            boundary = gate.observe(command) or crossed_scope_boundary
            if boundary:
                gate.armed = False
            if boundary or scope_revoked:
                session.stop()
                last_motion_ns = None
                now_ns = clock()
            if arm_expiry_local and (deadline_exceeded(oldest_arm_ns, now_ns) or
                                     (command.mode == MODE_ARM and live and
                                      deadline_exceeded(sample_ns, now_ns))):
                reject_arm(command.epoch, "手臂原始输入已过期", physical_release=True)
                now_ns = clock()
                if command.mode == MODE_ARM and live and deadline_exceeded(sample_ns, now_ns):
                    continue
            fresh = live and 0 <= now_ns - sample_ns < COMMAND_TIMEOUT_NS
            if not fresh:
                session.stop()
                last_motion_ns = None
                gate.armed = False
                if command.moving:
                    raise RuntimeError("银河 SDK 收到过期速度。请重启遥控入口。")
                continue
            if arm_release_required and command.mode == MODE_ARM:
                if physical_ns is None or not 0 <= now_ns - physical_ns < COMMAND_TIMEOUT_NS:
                    continue
                arm_release_required = False
                rejected_arm_epoch = None
                arm_resume_after_ns = sample_ns
                suppress_motion = True
            if (command.mode == MODE_ARM and command.moving and arm_resume_after_ns is not None and
                    (sample_ns <= arm_resume_after_ns or
                     (command.point_id and command.point_id <= arm_resume_after_ns))):
                continue
            if command.mode == MODE_ARM and command.epoch == rejected_arm_epoch:
                if command.enabled or command.moving:
                    continue
                rejected_arm_epoch = None
            if not gate.allow(zero_ns is not None and 0 <= now_ns - zero_ns < COMMAND_TIMEOUT_NS):
                continue
            # A genuine zero may authorize a later batch, after this batch has stopped.
            if suppress_motion or boundary or scope_revoked:
                continue
            last_motion_ns = sample_ns if command.moving else None
            if command.moving:
                if command.mode != MODE_BASE:
                    last_scoped_sample = (sample_ns, command)
                try:
                    if apply_body is not None and command.mode == MODE_BASE:
                        blocked_body = apply_body(connection, command, sample_ns, ready_ns, buffered)
                        if blocked_body is None:
                            return
                    elif not apply_current_motion(session, connection, command, sample_ns,
                                                  ready_ns, buffered, validate_command):
                        return
                except ArmSourceExpired:
                    if not arm_expiry_local:
                        raise
                    reject_arm(command.epoch, "手臂原始输入已过期", physical_release=True)
                except ScopedCommandInterrupted:
                    session.stop()
                    last_motion_ns = None
                    skip_buffered_motion = True
                except ArmPlanRejected as error:
                    reject_arm(command.epoch, error)
            else:
                session.stop()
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

    def __init__(self, clock=time.monotonic_ns, *, worker_path=None, close_timeout=3.0):
        """非阻塞启动 SDK 子进程，保存正常停车和释放的最长等待秒数。"""
        self._env = sdk_environment(os.environ.get("GALBOT_SDK_DIR", SDK_DEFAULT_DIR))
        self._worker_path = Path(worker_path or __file__).resolve()
        self._process = None
        self._connection = None
        self._clock = clock
        self._close_timeout = close_timeout
        self._startup_deadline_ns = clock() + SDK_STARTUP_TIMEOUT_NS
        self._ready = False
        self._start()

    def _start(self):
        """在隔离解释器中通行同一份源码的 SDK 模式，避免导入 rclpy。"""
        parent, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
        try:
            with child:
                self._process = subprocess.Popen(
                    ["/usr/bin/python3", str(self._worker_path), "--sdk-worker",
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

    def send(self, command, sample_ns, live):
        """Send the original validated source time or cancel-only heartbeat without blocking."""
        if not self.check():
            raise RuntimeError("银河 SDK 尚未就绪")
        packet = pack(sample_ns, command, live)
        if self._connection.send(packet) != len(packet):
            raise RuntimeError("银河 SDK 指令未完整发送")

    def close(self):
        """关闭套接字通知子进程停车，等待 SDK 完成清理并报告异常退出。"""
        if self._connection is not None:
            self._connection.close()
        if self._process is None:
            return
        try:
            status = self._process.wait(timeout=self._close_timeout)
        except subprocess.TimeoutExpired as error:
            self._process.kill()
            self._process.wait()
            raise RuntimeError("银河 SDK 停车和释放超时，需确认实际底盘状态") from error
        if status != 0:
            raise RuntimeError(f"银河 SDK 停车或释放失败，状态码 {status}")


class BaseBridge:
    """在 ROS 侧验证速度、管理超时，并允许完全无 SDK 的干运行。"""

    def __init__(self, dry_run, worker_factory=SdkWorker, clock=time.monotonic_ns,
                 log=print, on_ready=lambda: None, wall_clock=time.time_ns):
        """干运行时不创建 SDK 子进程，不加载 SDK 或检查 SDK 路径。"""
        self._worker = None if dry_run else worker_factory()
        self._source = SourceClock()
        self._clock = clock
        self._wall_clock = wall_clock
        self._log = log
        self._last_command = Command()
        self._last_received_ns = None
        self._dry_gate = CommandGate()
        self._dry_last_result = None
        self._ready = dry_run
        self._on_ready = on_ready

    def receive(self, message):
        """只将收到的合法新指令传给 SDK，报告异常给 ROS 退出流程。"""
        if not self._ready:
            return
        command = from_ros(message)
        verify_order(self._last_command, command)
        now = self._clock()
        self._check_timeout(now)
        sample_ns = self._source.sample(message.header.stamp, now, self._wall_clock())
        if sample_ns is None and command.moving:
            self._send(command.stopped(), None)
            raise RuntimeError("收到来源无效或过期的遥控运动指令")
        self._last_received_ns = now
        self._last_command = command
        self._send(command, sample_ns)

    def tick(self):
        """由 ROS wall timer 调用，即使没有速度回调也检查超时及子进程。"""
        if self._worker is not None and self._worker.check() and not self._ready:
            self._ready = True
            self._on_ready()
        self._check_timeout(self._clock())

    def close(self):
        """停机时让 SDK 子进程停车并释放，干运行只记录状态变化。"""
        if self._worker is not None:
            self._worker.close()
        else:
            self._send(self._last_command.stopped(), None)

    def _check_timeout(self, now):
        """速度链路超时后停车并退出，重启后由手柄状态机要求重新使能。"""
        if deadline_exceeded(self._last_received_ns, now):
            self._send(self._last_command.stopped(), None)
            raise RuntimeError("银河遥控输入超时。请重启遥控入口。")

    def _send(self, command, sample_ns):
        """Route to the SDK process or log the dry-run result behind the same epoch barrier."""
        if self._worker is not None:
            if sample_ns is None:
                self._worker.send(command.stopped(), 0, False)
            else:
                self._worker.send(command, sample_ns, True)
            return
        self._dry_gate.observe(command)
        if sample_ns is None:
            self._dry_gate.armed = False
        allowed = sample_ns is not None and self._dry_gate.allow(not command.moving)
        result = command if allowed else command.stopped()
        if result != self._dry_last_result:
            self._dry_last_result = result
            x, waist, torso, yaw = result.body
            self._log(
                f"干运行 mode={result.mode} arm={result.arm} linear.x={x:.3f} "
                f"waist={waist:.3f} torso={torso:.3f} angular.z={yaw:.3f} "
                f"arm_xyz={result.linear} arm_rpy={result.angular} grip={result.gripper:.3f}"
            )


def make_ros_node(Node, ParameterDescriptor, Teleop, Bool, qos, ready_qos, Clock, ClockType):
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
        node.create_subscription(Teleop, "/galbot_joy/control", bridge.receive, qos)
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
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
    from std_msgs.msg import Bool
    from wheeltec_joy.msg import GalbotTeleopCommand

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
            Node, ParameterDescriptor, GalbotTeleopCommand, Bool, qos, ready_qos, Clock, ClockType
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
                serve_sdk(connection, session, validate_command=validate_ros_source)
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
