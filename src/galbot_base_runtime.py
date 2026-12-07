#!/usr/bin/python3
"""无 ROS 的银河 G1 飞智手柄入口。"""

import argparse
from contextlib import ExitStack
from dataclasses import replace
from functools import partial
import math
import os
from pathlib import Path
import select
import signal
import socket
import stat
import sys
import time
from types import SimpleNamespace
from typing import NamedTuple

from galbot_arm_control import ArmController
from galbot_base_bridge import (
    COMMAND_BATCH_LIMIT, SdkSession, SdkWorker, SourceClock, load_galbot_sdk, queued_packets,
    serve_sdk, stop_on_signal,
)
from galbot_joy_device_guard import (
    BoundReceiver, LB_BUTTON, POLL_TIMEOUT_MS, RB_BUTTON, STICK_AXES, joystick_path,
)
from galbot_standalone_input import DEADZONE, LeanInput, ManipulatorInput, scale
from galbot_teleop_protocol import (
    ARM_LEFT, ARM_NONE, ARM_RIGHT, BODY_LIMITS, COMMAND_TIMEOUT_NS, LEAN_LIMITS, MODE_ARM,
    MODE_BASE, MODE_HEAD, MODE_LEAN, MODE_LEAN_LOWER, Command, PacketBatch, unpack, validate,
)
from galbot_torso_control import TorsoController

LOCK_PATH = "/run/galbot-joy/control.lock"
RETRY_NS = 250_000_000
TICK_SECONDS = 0.05
SCOPED_CLOSE_TIMEOUT_SECONDS = 15.0
INPUT_ERRORS = (OSError, RuntimeError, ValueError, IndexError)


class RuntimeConfig(NamedTuple):
    """经过校验的接收器、速度与可选执行器配置。"""

    device_path: Path
    device_name: str
    linear_limit: float
    angular_limit: float
    torso_enabled: bool
    waist_limit: float
    height_limit: float
    arm_backend: str = "disabled"
    head_enabled: bool = False
    lean_enabled: bool = False

    @classmethod
    def from_env(cls, env):
        """只接受固定 by-id 和有限的正速度上限。"""
        path = Path(env.get("GALBOT_JOY_DEVICE_PATH", ""))
        joystick_path(path)
        name = env.get("GALBOT_JOY_DEVICE_NAME", "Microsoft X-Box360 pad").strip()
        if not name:
            raise ValueError("GALBOT_JOY_DEVICE_NAME 不能为空")
        linear = positive_limit(env, "GALBOT_JOY_V_LINEAR", "0.35", BODY_LIMITS[0])
        angular = positive_limit(env, "GALBOT_JOY_V_ANGULAR", "0.20", BODY_LIMITS[3])
        enabled = torso_enabled(env)
        waist, height = 0.10, 0.01
        if enabled:
            waist = positive_limit(env, "GALBOT_JOY_V_WAIST", waist, BODY_LIMITS[1])
            height = positive_limit(env, "GALBOT_JOY_V_TORSO", height, BODY_LIMITS[2])
        return cls(path, name, linear, angular, enabled, waist, height,
                   arm_backend(env), head_enabled(env), lean_enabled(env))


def torso_enabled(env):
    """只有显式的数值 1 开启躯干，父入口和 SDK 子进程共同使用此校验。"""
    value = env.get("GALBOT_JOY_TORSO_ENABLED", "0")
    if value not in ("0", "1"):
        raise ValueError("GALBOT_JOY_TORSO_ENABLED 只允许 0 或 1")
    return value == "1"


def head_enabled(env):
    """父入口和 SDK 子进程只接受显式的头部启用标志。"""
    value = env.get("GALBOT_JOY_HEAD_ENABLED", "0")
    if value not in ("0", "1"):
        raise ValueError("GALBOT_JOY_HEAD_ENABLED 只允许 0 或 1")
    return value == "1"


def lean_enabled(env):
    """父入口和 SDK 子进程仅在明确配置时启用躯干俯仰。"""
    value = env.get("GALBOT_JOY_LEAN_ENABLED", "0")
    if value not in ("0", "1"):
        raise ValueError("GALBOT_JOY_LEAN_ENABLED 只允许 0 或 1")
    return value == "1"


def arm_backend(env):
    """未经配置不加载手臂后端，拒绝无法识别的配置值。"""
    value = env.get("GALBOT_JOY_ARM_BACKEND", "disabled")
    if value not in ("disabled", "ik_pvt"):
        raise ValueError("GALBOT_JOY_ARM_BACKEND 只允许 disabled 或 ik_pvt")
    return value


def positive_limit(env, key, default, upper):
    """读取单个上限，拒绝超范围或无法表示成实数的值。"""
    try:
        value = float(env.get(key, default))
    except ValueError as error:
        raise ValueError(f"{key} 必须为正数且不超过 {upper}") from error
    if not 0.0 < value <= upper:
        raise ValueError(f"{key} 必须为正数且不超过 {upper}")
    return value


class ShoulderInput:
    """一组肩键和摇杆独立获取中立资格，释放代次变化后撤销。"""

    def __init__(self):
        """新的物理接收器连接从未获得输入资格开始。"""
        self.ready = False
        self._generation = None

    def consume(self, axes, pressed, generation, limits):
        """校验一组输入并返回相应的速度以及是否观察到新的松肩代次。"""
        if (not all(math.isfinite(value) and -1.0 <= value <= 1.0 for value in axes) or
                pressed not in (0, 1) or type(generation) is not int or generation < 0):
            raise ValueError("手柄肩键、摇杆或释放代次异常")
        released = self._generation is not None and generation != self._generation
        if released:
            if generation < self._generation:
                raise RuntimeError("接收器释放代次倒退")
            self.ready = False
        self._generation = generation
        if not pressed:
            self.ready = all(abs(value) <= DEADZONE for value in axes)
        rates = tuple(scale(axis, limit) for axis, limit in zip(axes, limits))
        return (rates if pressed and self.ready else (0.0, 0.0)), released


class StandaloneInput:
    """为底盘、躯干、手臂和头部共享原始采样时效与控制代次。"""

    def __init__(self, config, *, arm_points=True):
        """新进程从未获使能的代次开始。"""
        self._config = config
        self._arm_points = arm_points
        self.epoch = 0
        self.reset()

    def reset(self):
        """断线或坏帧后建立新代次并丢弃旧的采样与按键资格。"""
        self.epoch += 1
        self.sample_ns = None
        self._source = SourceClock()
        self._reset_shoulders()
        self.command = Command(self.epoch)
        config = self._config
        allow_arm = config.arm_backend == "ik_pvt"
        self._manipulator = (ManipulatorInput(arm_enabled=allow_arm,
                                              head_enabled=config.head_enabled,
                                              arm_points=self._arm_points)
                             if allow_arm or config.head_enabled else None)

    def _reset_shoulders(self):
        """重新建立 BASE 的左右肩独立使能。"""
        self.left = ShoulderInput()
        self.right = ShoulderInput()
        self._lean = LeanInput() if self._config.lean_enabled else None

    def _fresh_sample(self, joy, now_ns, wall_ns):
        """换算未过期且未用过的原始时间，拒绝在接收时续期。"""
        if type(joy.stamp_ns) is not int:
            raise ValueError("手柄快照时间戳格式异常")
        ns_per_second = 1_000_000_000
        sec, nanosec = divmod(joy.stamp_ns, ns_per_second)
        stamp = SimpleNamespace(sec=sec, nanosec=nanosec)
        sample_ns = self._source.sample(stamp, now_ns, wall_ns)
        if sample_ns is None or sample_ns == self.sample_ns:
            raise RuntimeError("接收器采样超时或时间异常")
        self.sample_ns = sample_ns
        return sample_ns

    @property
    def route(self):
        """报告用户选择的操作模式及当前实际使用的控制层。"""
        if self.command.mode == MODE_HEAD or self.command.mode in LEAN_LIMITS:
            return self.command.mode, ARM_NONE, False, False
        if self._manipulator is None:
            return MODE_BASE, ARM_NONE, False, False
        state = self._manipulator
        return state.mode, state.arm, self.command.rotation_mode, state.precision

    def consume(self, joy, now_ns, wall_ns):
        """任何重新选路先发新代次的零帧，只有 BASE 才读取底盘肩键。"""
        sample_ns = self._fresh_sample(joy, now_ns, wall_ns)
        if self._manipulator is not None:
            previous_mode = self._manipulator.mode
            command, boundary = self._manipulator.consume(joy, sample_ns)
            if boundary:
                self.epoch += 1
            if self._manipulator.mode != previous_mode:
                self._reset_shoulders()
            if self._manipulator.mode != MODE_BASE:
                physical_neutral = command.mode == MODE_ARM and self._manipulator.physical_neutral
                self.command = replace(command, epoch=self.epoch, physical_neutral=physical_neutral)
                return self.command, sample_ns
        if self._lean is not None:
            command, boundary = self._lean.consume(joy)
            if boundary:
                self.epoch += 1
                self.left, self.right = ShoulderInput(), ShoulderInput()
            if command is not None:
                self.command = replace(command, epoch=self.epoch)
                return self.command, sample_ns
        return self._consume_base(joy, sample_ns)

    def _consume_base(self, joy, sample_ns):
        """分别更新底盘和躯干，松开一侧不撤销另一侧的合法速度。"""
        left_x, left_y, right_x, right_y = STICK_AXES
        config = self._config
        (yaw, x), left_released = self.left.consume(
            (joy.axes[left_x], joy.axes[left_y]), joy.buttons[LB_BUTTON], joy.lb_generation,
            (config.angular_limit, config.linear_limit),
        )
        if config.torso_enabled:
            (waist, height), right_released = self.right.consume(
                (joy.axes[right_x], joy.axes[right_y]), joy.buttons[RB_BUTTON], joy.rb_generation,
                (config.waist_limit, config.height_limit),
            )
        else:
            waist, height, right_released = 0.0, 0.0, False
        if left_released or right_released:
            self.epoch += 1
        if not (self.left.ready or self.right.ready):
            self.command = Command(self.epoch)
            return self.command, None
        body = (x, waist, height, yaw)
        self.command = Command(self.epoch, enabled=any(body), body=body)
        return self.command, sample_ns


class BodyCommandInterrupted(Exception):
    """待收指令撤销了正在准备的目标，参数为应停止的通道索引。"""


class BaseOnlySession(SdkSession):
    """在独立 SDK 进程拒绝此入口未授权的任何执行器。"""

    def __init__(self, *args, torso_enabled=False, arm_backend="disabled", head_enabled=False,
                 lean_enabled=False, **kwargs):
        """按执行器分别授权，仅启用躯干时采用原生升降目标。"""
        self._torso_enabled = torso_enabled
        self._arm_enabled = arm_backend == "ik_pvt"
        self._lean_enabled = lean_enabled
        self._height_recovery_rate = 0.0
        torso_factory = partial(TorsoController, native_height=torso_enabled,
                                lean_enabled=lean_enabled,
                                auto_height_recovery=torso_enabled and lean_enabled)
        super().__init__(*args, torso_factory=torso_factory, head_enabled=head_enabled, **kwargs)

    @property
    def height_recovery_rate(self):
        """返回当前独占回正的已授权高度方向，供外层队列保留撤销证据。"""
        return self._height_recovery_rate

    def stop(self):
        """清除回正方向，按原有会话流程撤销所有已持有的作用域。"""
        self._height_recovery_rate = 0.0
        super().stop()

    def validate_command(self, command):
        """拒绝本子进程未授权的手臂、夹爪、头部或躯干指令。"""
        if command.mode in LEAN_LIMITS and self._lean_enabled:
            return
        super().validate_command(command)
        if ((command.mode == MODE_ARM and not self._arm_enabled) or
                (not self._torso_enabled and any(command.body[1:3]))):
            raise ValueError("独立遥控入口拒绝未授权的执行器指令")

    def apply(self, command, sent_ns, check_pending=lambda: None):
        """保留旧底盘入口，躯干启用时把可能阻塞的准备移到新运动之前。"""
        self.validate_command(command)
        if command.mode != MODE_BASE:
            self._height_recovery_rate = 0.0
        if command.mode in LEAN_LIMITS:
            return self._apply_lean(validate(command), sent_ns, check_pending)
        if command.mode != MODE_BASE or not self._torso_enabled:
            return super().apply(command, sent_ns, check_pending)
        command = validate(command)
        if not self._connected():
            return False
        if self.accepted_scoped is not None:
            self.stop()

        def verify_current():
            """先读取待收撤销，随后检查当前指令的原始时效及连接。"""
            check_pending()
            return self._require_current(sent_ns)

        linear_x, waist_rate, height_rate, angular_z = command.body
        base_requested = linear_x or angular_z
        if not base_requested:
            self._stop_base()
        self._torso.stop(height=not height_rate, waist=not waist_rate)
        recovering = self._torso.move(height_rate, waist_rate, verify_current,
                                      before_switch=self._stop_base)
        self._height_recovery_rate = height_rate if recovering else 0.0
        if recovering:
            self._stop_base()
        elif base_requested:
            verify_current()
            self._drive_base(linear_x, angular_z, sent_ns)
        return True

    def _apply_lean(self, command, sent_ns, check_pending):
        """先撤销其他执行器，再允许本地 SDK 仅操作腿关节组。"""
        self._stop_base()
        self._arms.stop()
        if self._head is not None:
            self._head.stop()
        self._torso.stop(lean=False)
        if not self._connected():
            return False

        def verify_current():
            """每次 SDK 读写前后保留原输入时限并接收已排队的撤销。"""
            check_pending()
            return self._require_current(sent_ns)

        if command.mode == MODE_LEAN_LOWER:
            self._torso.lean(command.lean, verify_current, lower=True)
        else:
            self._torso.lean(command.lean, verify_current)
        self.accepted_scoped = command if command.moving else None
        return True

    def _check_body_queue(self, connection, buffered, scan, command, ready_ns):
        """逐条保留待收包并识别各通道归零或反向，断开时撤销全部通道。"""
        packets = queued_packets(connection, COMMAND_BATCH_LIMIT - len(buffered))
        buffered.extend(packets)
        blocked = set()
        for packet in packets:
            if not packet:
                raise BodyCommandInterrupted(set(range(len(command.body))))
            sample_ns, pending, live = unpack(packet)
            self.validate_command(pending)
            if live and sample_ns < ready_ns:
                continue
            scan.add(sample_ns, pending, live)
            if not live:
                blocked.update(range(len(command.body)))
            else:
                for index, (before, after) in enumerate(zip(command.body, pending.body)):
                    if before and (not after or (before < 0.0) != (after < 0.0)):
                        blocked.add(index)
        if blocked:
            raise BodyCommandInterrupted(blocked)

    def apply_buffered_body(self, connection, command, sent_ns, ready_ns, buffered):
        """停止被撤销通道，并禁止同批缓冲帧重新发出这些通道的运动。"""
        scan = PacketBatch(command)
        scan.add(sent_ns, command, True)
        try:
            applied = self.apply(command, sent_ns, lambda: self._check_body_queue(
                connection, buffered, scan, command, ready_ns,
            ))
        except BodyCommandInterrupted as error:
            blocked = error.args[0]
            if 0 in blocked or 3 in blocked:
                self._stop_base()
            height_blocked = 2 in blocked
            self._torso.stop(height=height_blocked, waist=1 in blocked)
            # A first recovery write can succeed before a later check sees unrelated release.
            self._height_recovery_rate = (
                command.body[2] if not height_blocked and self._torso.height_recovery_active else 0.0
            )
            return blocked
        return () if applied else None


class BaseOnlyWorker(SdkWorker):
    """保留共用 IPC 生命周期，用本文件作为受限 SDK 进程入口。"""

    def __init__(self, *args, arm_backend="disabled", head_enabled=False, torso_enabled=False,
                 lean_enabled=False, **kwargs):
        """从父入口同步已校验的配置，默认不启动可选执行器。"""
        self._feature_env = {
            "GALBOT_JOY_ARM_BACKEND": arm_backend,
            "GALBOT_JOY_HEAD_ENABLED": str(int(head_enabled)),
            "GALBOT_JOY_TORSO_ENABLED": str(int(torso_enabled)),
            "GALBOT_JOY_LEAN_ENABLED": str(int(lean_enabled)),
        }
        if arm_backend == "ik_pvt" or head_enabled or lean_enabled:
            kwargs["close_timeout"] = SCOPED_CLOSE_TIMEOUT_SECONDS
        super().__init__(*args, **kwargs)

    def _start(self):
        """在 SDK 子进程启动前应用父入口确认的执行器开关。"""
        self._env.update(self._feature_env)
        super()._start()


class Runtime:
    """以固定周期协调异步 SDK 握手、设备连接和各组指令。"""

    def __init__(self, config, worker, receiver_factory=None, *,
                 clock=time.monotonic_ns, wall_clock=time.time_ns, log=print,
                 shutdown_requested=lambda: False, input_factory=StandaloneInput,
                 poll_timeout_ms=POLL_TIMEOUT_MS, arm_tick_seconds=TICK_SECONDS):
        """注入设备和工厂以便干运行和自动回归不需要 ROS 或 SDK。"""
        self._config = config
        self._worker = worker
        self._receiver_factory = receiver_factory or partial(
            BoundReceiver, check_hat=config.arm_backend == "ik_pvt",
            require_hat=config.head_enabled or config.lean_enabled, poll_timeout_ms=poll_timeout_ms,
        )
        self._arm_tick_seconds = arm_tick_seconds
        self._clock = clock
        self._wall_clock = wall_clock
        self._log = log
        self._shutdown_requested = shutdown_requested
        self._resources = ExitStack()
        self._receiver = None
        self._next_attempt_ns = 0
        self._input = input_factory(config)
        self._worker_ready = False
        self._wait_status = None
        self._last_dry = None
        self._last_route = None

    @property
    def tick_interval(self):
        """只在机械臂作用域使用所选的采样周期，其余仍保持原定频率。"""
        return self._arm_tick_seconds if self._input.route[0] == MODE_ARM else TICK_SECONDS

    def _report_route(self):
        """报告实际模式、选臂与档位。仅启用头部时用头部待命标识。"""
        route = self._input.route
        if route == self._last_route:
            return
        self._last_route = route
        mode, arm, rotation, precision = route
        if mode == MODE_BASE:
            self._log("模式为底盘和躯干" if self._config.torso_enabled else "模式为底盘")
        elif mode == MODE_HEAD:
            self._log("模式为头部，按住 RB 并用十字键偏航或俯仰")
        elif mode == MODE_LEAN:
            self._log("模式为躯干俯仰，十字上前倾、下后仰，松键保持")
        elif mode == MODE_LEAN_LOWER:
            self._log("模式为腿部第二关节俯仰，十字左前倾、右后仰，松键保持")
        elif self._config.arm_backend == "disabled":
            self._log("模式为头部待命，双杆、扳机和十字键回中后单独按 RB")
        else:
            side = {ARM_NONE: "未选臂", ARM_LEFT: "左臂", ARM_RIGHT: "右臂"}[arm]
            speed = "精细" if precision else "普通"
            layer = "姿态" if rotation else "平移"
            self._log(f"模式为机械臂，{side}，{speed}档，{layer}")

    def _send(self, command, sample_ns):
        """保留真实源时间，干运行只记录选路及速度变化。"""
        self._report_route()
        if self._worker is not None:
            self._worker.send(command, sample_ns or 0, sample_ns is not None)
            return
        result = (command.mode, command.point_id, command.speeds)
        if result != self._last_dry:
            self._last_dry = result
            self._log(dry_motion(command))

    def _cancel(self):
        """取消移动并维持 SDK IPC 心跳，绝不提供新的授权。"""
        self._send(self._input.command.stopped(), None)

    def _connect(self):
        """定期只打开指定接收器，失败时关闭本次所有句柄并保持待命。"""
        now_ns = self._clock()
        if now_ns < self._next_attempt_ns:
            return
        self._next_attempt_ns = now_ns + RETRY_NS
        try:
            with ExitStack() as attempt:
                receiver = self._receiver_factory(
                    self._config.device_path, self._config.device_name, attempt,
                )
                self._resources.enter_context(attempt.pop_all())
                self._receiver = receiver
        except INPUT_ERRORS as error:
            status = (type(error), error.errno if isinstance(error, OSError) else str(error))
            if status != self._wait_status:
                self._wait_status = status
                self._log(f"安全待命，等待指定飞智接收器 {self._config.device_path}。 {error}")
        else:
            self._wait_status = None
            self._log("已连接指定飞智接收器，等待完整初始状态及对应肩键释放、摇杆回中")

    def _disconnect(self, reason):
        """先发送取消，再释放设备资源并等待同一 by-id 重连。"""
        self._input.reset()
        self._receiver = None
        self._next_attempt_ns = self._clock() + RETRY_NS
        try:
            self._cancel()
            self._log(f"接收器断开或输入失效。已撤销使能，安全待命。 {reason}")
        finally:
            self._resources.close()

    def tick(self):
        """只有 SDK 就绪后采集真实中立资格，每一帧保留原时效。"""
        if not self._worker_ready:
            if self._worker is not None and not self._worker.check():
                return
            self._worker_ready = True
            arm = self._config.arm_backend
            head = "开启" if self._config.head_enabled else "关闭"
            torso = "开启" if self._config.torso_enabled else "关闭"
            lean = "开启" if self._config.lean_enabled else "关闭"
            self._log(f"遥控入口已就绪，手臂后端 {arm}，头部{head}，躯干{torso}，俯仰{lean}，等待指定飞智接收器")
        if self._receiver is None:
            self._connect()
            if self._receiver is None:
                self._cancel()
                return
        try:
            snapshot = self._receiver.sample()
            now_ns = self._clock()
            if snapshot is None:
                prior_ns = self._input.sample_ns
                if prior_ns is None:
                    command, sample_ns = self._input.command.stopped(), None
                elif now_ns - prior_ns >= COMMAND_TIMEOUT_NS:
                    raise RuntimeError("未收到新鲜的接收器快照")
                else:
                    return
            else:
                left_ready, right_ready = self._input.left.ready, self._input.right.ready
                command, sample_ns = self._input.consume(snapshot, now_ns, self._wall_clock())
                if sample_ns is not None and self._clock() - sample_ns >= COMMAND_TIMEOUT_NS:
                    raise RuntimeError("遥控指令发送前已超时")
                if self._input.route[0] == MODE_BASE and self._input.left.ready != left_ready:
                    self._log(
                        "输入就绪。按住 LB 左肩键并操作左摇杆" if self._input.left.ready
                        else "安全待命。请松开 LB 并将左摇杆回中"
                    )
                if self._input.route[0] == MODE_BASE and self._input.right.ready != right_ready:
                    self._log(
                        "躯干输入就绪。按住 RB 右肩键并操作右摇杆" if self._input.right.ready
                        else "躯干待命。请松开 RB 并将右摇杆回中"
                    )
        except INPUT_ERRORS as error:
            self._disconnect(error)
            return
        if self._shutdown_requested():
            self._cancel()
        else:
            self._send(command, sample_ns)

    def close(self):
        """让会话先撤销运动，再依序回收接收器读者和文件描述符。"""
        try:
            if self._worker_ready:
                self._cancel()
        finally:
            self._resources.close()


def lock_control(resources):
    """尽早锁住 systemd 运行目录下的唯一底盘控制入口。"""
    import fcntl

    fd = os.open(LOCK_PATH, os.O_CREAT | os.O_RDWR | os.O_CLOEXEC | os.O_NOFOLLOW, 0o600)
    resources.callback(os.close, fd)
    if not stat.S_ISREG(os.fstat(fd).st_mode):
        raise ValueError("底盘控制锁不是普通文件")
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as error:
        raise RuntimeError("已有银河遥控服务持有底盘控制锁") from error


def dry_motion(command):
    """格式化当前执行组速度，干运行与实际指令使用相同选路。"""
    if command.mode == MODE_LEAN:
        return f"干运行 躯干俯仰 {command.lean:.3f} rad/s"
    if command.mode == MODE_LEAN_LOWER:
        return f"干运行 腿部第二关节俯仰 {command.lean:.3f} rad/s"
    if command.mode == MODE_HEAD:
        yaw, pitch = command.head
        return f"干运行 头部偏航 {yaw:.3f} rad/s，俯仰 {pitch:.3f} rad/s"
    if command.mode == MODE_ARM:
        vector = command.angular if command.rotation_mode else command.linear
        units = "rad/s" if command.rotation_mode else "m/s"
        x, y, z = vector
        prefix = f"干运行 点按 {command.point_id} 方向" if command.point_id else "干运行 末端三轴"
        return (f"{prefix} {x:.4f}，{y:.4f}，{z:.4f} {units}，"
                f"夹爪 {command.gripper:.4f} m/s")
    x, waist, height, yaw = command.body
    return (f"干运行 底盘前后 {x:.3f} m/s，转向 {yaw:.3f} rad/s，"
            f"升降 {height:.3f} m/s，腰部 {waist:.3f} rad/s")


def journal(message):
    """立即输出一次状态变化，便于 systemd 日志观察。"""
    print(message, flush=True)


def run_sdk_worker(fd, *, arm_factory=ArmController):
    """接管继承的套接字，关闭父通道时由 SDK 明确停车。"""
    enabled = torso_enabled(os.environ)
    arm = arm_backend(os.environ)
    head = head_enabled(os.environ)
    lean = lean_enabled(os.environ)
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, stop_on_signal)
    with socket.socket(fileno=fd) as connection:
        monitor = select.poll()
        monitor.register(connection, select.POLLHUP | select.POLLERR)
        session = BaseOnlySession(
            load_galbot_sdk, connected=lambda: not monitor.poll(0),
            log=lambda _: journal("银河 G1 SDK 已就绪"),
            torso_enabled=enabled, arm_backend=arm, head_enabled=head, lean_enabled=lean,
            arm_factory=arm_factory,
        )
        serve_sdk(connection, session, validate_command=session.validate_command,
                  apply_body=session.apply_buffered_body if enabled else None, arm_expiry_local=True)


def main(argv=None, *, worker_path=None, input_factory=StandaloneInput,
         arm_factory=ArmController, poll_timeout_ms=POLL_TIMEOUT_MS,
         arm_tick_seconds=TICK_SECONDS, startup_message=None):
    """让公开入口和继承套接字的子进程使用同一显式控制配置。"""
    parser = argparse.ArgumentParser(description="银河 G1 飞智手柄无 ROS 遥控")
    parser.add_argument("--dry-run", action="store_true", help="只显示速度，不连接 SDK")
    parser.add_argument("--sdk-worker", type=int, help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    try:
        if args.sdk_worker is not None:
            if args.dry_run:
                parser.error("--dry-run 不能启动 SDK 子进程")
            run_sdk_worker(args.sdk_worker, arm_factory=arm_factory)
            return 0
        config = RuntimeConfig.from_env(os.environ)
        if startup_message:
            journal(startup_message)
        stopping = False

        def request_stop(_signum, _frame):
            """标记退出，由主循环统一释放资源。"""
            nonlocal stopping
            stopping = True

        signal.signal(signal.SIGINT, request_stop)
        signal.signal(signal.SIGTERM, request_stop)
        with ExitStack() as resources:
            worker = None
            if not args.dry_run:
                lock_control(resources)
                worker = BaseOnlyWorker(
                    worker_path=__file__ if worker_path is None else worker_path,
                    arm_backend=config.arm_backend,
                    head_enabled=config.head_enabled, torso_enabled=config.torso_enabled,
                    lean_enabled=config.lean_enabled,
                )
                resources.callback(worker.close)
            runtime = Runtime(config, worker, log=journal, shutdown_requested=lambda: stopping,
                              input_factory=input_factory, poll_timeout_ms=poll_timeout_ms,
                              arm_tick_seconds=arm_tick_seconds)
            resources.callback(runtime.close)
            while not stopping:
                runtime.tick()
                time.sleep(runtime.tick_interval)
    except KeyboardInterrupt:
        return 0
    except Exception as error:
        print(f"银河遥控入口失败。 {error}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
