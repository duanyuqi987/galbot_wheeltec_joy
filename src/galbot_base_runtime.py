#!/usr/bin/python3
"""无 ROS 的飞智手柄底盘入口，仅接受前后和转向。"""

import argparse
from contextlib import ExitStack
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

from galbot_base_bridge import (
    SdkSession, SdkWorker, SourceClock, load_galbot_sdk, serve_sdk, stop_on_signal,
)
from galbot_joy_device_guard import BoundReceiver, LB_BUTTON, joystick_path
from galbot_teleop_protocol import BODY_LIMITS, COMMAND_TIMEOUT_NS, MODE_BASE, Command

LOCK_PATH = "/run/galbot-joy/control.lock"
DEADZONE = 0.12
RETRY_NS = 250_000_000
TICK_SECONDS = 0.05
INPUT_ERRORS = (OSError, RuntimeError, ValueError, IndexError)


class RuntimeConfig(NamedTuple):
    """经过校验的接收器和底盘上限。"""

    device_path: Path
    device_name: str
    linear_limit: float
    angular_limit: float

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
        return cls(path, name, linear, angular)


def positive_limit(env, key, default, upper):
    """读取单个上限，拒绝超范围或无法表示成实数的值。"""
    try:
        value = float(env.get(key, default))
    except ValueError as error:
        raise ValueError(f"{key} 必须为正数且不超过 {upper}") from error
    if not 0.0 < value <= upper:
        raise ValueError(f"{key} 必须为正数且不超过 {upper}")
    return value


def scale(axis, limit):
    """把死区外的左杆轴等比例映射到带符号的底盘速度。"""
    magnitude = max(0.0, abs(axis) - DEADZONE)
    return math.copysign(limit * (magnitude / (1.0 - DEADZONE)), axis)


class BaseInput:
    """一份接收器连接的左肩键门禁和原始采样时效。"""

    def __init__(self, config):
        """新进程从未获使能的代次开始。"""
        self._config = config
        self.epoch = 0
        self.reset()

    def reset(self):
        """断线或坏帧后建立新代次并丢弃旧的采样与按键资格。"""
        self.epoch += 1
        self.ready = False
        self.sample_ns = None
        self._generation = None
        self._source = SourceClock()

    def consume(self, joy, now_ns, wall_ns):
        """仅用新鲜快照更新授权，同批松开再按也必须重新归中。"""
        yaw_axis, linear_axis = joy.axes[:2]
        lb = joy.buttons[LB_BUTTON]
        generation = joy.lb_generation
        if (not all(math.isfinite(value) and -1.0 <= value <= 1.0
                    for value in (yaw_axis, linear_axis)) or lb not in (0, 1) or
                type(generation) is not int or generation < 0 or
                type(joy.stamp_ns) is not int):
            raise ValueError("底盘手柄快照格式异常")
        ns_per_second = 1_000_000_000
        sec, nanosec = divmod(joy.stamp_ns, ns_per_second)
        stamp = SimpleNamespace(sec=sec, nanosec=nanosec)
        sample_ns = self._source.sample(stamp, now_ns, wall_ns)
        if sample_ns is None or sample_ns == self.sample_ns:
            raise RuntimeError("接收器采样超时或时间异常")
        if self._generation is not None and generation != self._generation:
            if generation < self._generation:
                raise RuntimeError("接收器释放代次倒退")
            self.epoch += 1
            self.ready = False
        self._generation = generation
        self.sample_ns = sample_ns
        centered = abs(yaw_axis) <= DEADZONE and abs(linear_axis) <= DEADZONE
        if not lb:
            self.ready = centered
        if not self.ready:
            return Command(self.epoch), None
        x = scale(linear_axis, self._config.linear_limit) if lb else 0.0
        yaw = scale(yaw_axis, self._config.angular_limit) if lb else 0.0
        return Command(self.epoch, enabled=bool(x or yaw), body=(x, 0.0, 0.0, yaw)), sample_ns


class BaseOnlySession(SdkSession):
    """在独立 SDK 进程拒绝此入口未授权的任何执行器。"""

    def apply(self, command, sent_ns, check_pending=lambda: None):
        """只允许 BASE X/Yaw，不把通用遥控协议的其余动作交给 SDK。"""
        if command.mode != MODE_BASE or any(command.speeds[1:3] + command.speeds[4:]):
            raise ValueError("仅底盘入口拒绝非前后或转向的指令")
        return super().apply(command, sent_ns, check_pending)


class BaseOnlyWorker(SdkWorker):
    """保留共用 IPC 生命周期，用本文件作为受限 SDK 进程入口。"""

    def _start(self):
        """覆盖外部配置，禁止初始化或操作机械臂后端。"""
        self._env["GALBOT_JOY_ARM_BACKEND"] = "disabled"
        super()._start()


class Runtime:
    """以固定周期协调异步 SDK 握手、设备连接与两轴指令。"""

    def __init__(self, config, worker, receiver_factory=BoundReceiver, *,
                 clock=time.monotonic_ns, wall_clock=time.time_ns, log=print,
                 shutdown_requested=lambda: False):
        """注入设备和工厂以便干运行和自动回归不需要 ROS 或 SDK。"""
        self._config = config
        self._worker = worker
        self._receiver_factory = receiver_factory
        self._clock = clock
        self._wall_clock = wall_clock
        self._log = log
        self._shutdown_requested = shutdown_requested
        self._resources = ExitStack()
        self._receiver = None
        self._next_attempt_ns = 0
        self._input = BaseInput(config)
        self._worker_ready = False
        self._wait_status = None
        self._last_dry = None

    def _send(self, command, sample_ns):
        """用无时间的取消心跳停车，干运行只输出速度变化。"""
        if self._worker is not None:
            self._worker.send(command, sample_ns or 0, sample_ns is not None)
            return
        result = command.body
        if result != self._last_dry:
            self._last_dry = result
            x, _, _, yaw = result
            self._log(f"干运行 底盘前后 {x:.3f} m/s，转向 {yaw:.3f} rad/s")

    def _cancel(self):
        """取消移动并维持 SDK IPC 心跳，绝不提供新的授权。"""
        self._send(Command(self._input.epoch), None)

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
            self._log("已连接指定飞智接收器，等待完整初始状态及左肩键释放、左杆回中")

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
            self._log("底盘控制入口已就绪，等待指定飞智接收器")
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
                    command, sample_ns = Command(self._input.epoch), None
                elif now_ns - prior_ns >= COMMAND_TIMEOUT_NS:
                    raise RuntimeError("未收到新鲜的接收器快照")
                else:
                    return
            else:
                was_ready = self._input.ready
                command, sample_ns = self._input.consume(snapshot, now_ns, self._wall_clock())
                if sample_ns is not None and self._clock() - sample_ns >= COMMAND_TIMEOUT_NS:
                    raise RuntimeError("底盘指令发送前已超时")
                if self._input.ready != was_ready:
                    self._log(
                        "输入就绪。按住 LB 左肩键并操作左摇杆" if self._input.ready
                        else "安全待命。请松开 LB 并将左摇杆回中"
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


def journal(message):
    """立即输出一次状态变化，便于 systemd 日志观察。"""
    print(message, flush=True)


def run_sdk_worker(fd):
    """接管继承的套接字，关闭父通道时由 SDK 明确停车。"""
    os.environ["GALBOT_JOY_ARM_BACKEND"] = "disabled"
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, stop_on_signal)
    with socket.socket(fileno=fd) as connection:
        monitor = select.poll()
        monitor.register(connection, select.POLLHUP | select.POLLERR)
        session = BaseOnlySession(
            load_galbot_sdk, connected=lambda: not monitor.poll(0),
            log=lambda _: journal("银河 G1 SDK 已就绪"),
        )
        serve_sdk(connection, session)


def main(argv=None):
    """区分公开底盘入口与内部工作进程，终止信号统一关闭控制。"""
    parser = argparse.ArgumentParser(description="银河 G1 飞智手柄底盘遥控")
    parser.add_argument("--dry-run", action="store_true", help="只显示速度，不连接 SDK")
    parser.add_argument("--sdk-worker", type=int, help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    try:
        if args.sdk_worker is not None:
            if args.dry_run:
                parser.error("--dry-run 不能启动 SDK 子进程")
            run_sdk_worker(args.sdk_worker)
            return 0
        config = RuntimeConfig.from_env(os.environ)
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
                worker = BaseOnlyWorker(worker_path=__file__)
                resources.callback(worker.close)
            runtime = Runtime(config, worker, log=journal, shutdown_requested=lambda: stopping)
            resources.callback(runtime.close)
            while not stopping:
                runtime.tick()
                time.sleep(TICK_SECONDS)
    except KeyboardInterrupt:
        return 0
    except Exception as error:
        print(f"银河底盘入口失败。 {error}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
