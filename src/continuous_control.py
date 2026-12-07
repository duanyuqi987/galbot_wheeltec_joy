"""连续摇杆输入、监测和无 ROS 运行配置。"""

from collections import deque
from dataclasses import replace
from functools import partial
import math
from pathlib import Path
import time

import galbot_arm_control as arm
import galbot_base_runtime as runtime
from galbot_joy_device_guard import LB_BUTTON
from galbot_teleop_protocol import ARM_NONE, COMMAND_TIMEOUT_NS, MODE_ARM, validate


VERSION = "continue-lh-v4-speed1-35mmps"
INPUT_PERIOD = 0.02
POSE_UPDATE_NS = 20_000_000
POLL_PERIOD_MS = 10
MAX_FILTER_GAP_NS = 80_000_000
LOG_INTERVAL_SECONDS = 5.0
STARTUP_MESSAGE = (
    VERSION + " 连续速度模式：按住 LB 拨杆持续移动；回中渐停，松肩立即撤销；原厂碰撞检查保留"
)


class VelocityFilter:
    """三段三点有限冲激响应滤波器，50 Hz 时在 120 ms 内完成速度变化。"""

    def __init__(self):
        """从六轴零速度开始，无待执行目标。"""
        self.reset()

    def reset(self):
        """立即丢弃平移和旋转的速度历史。"""
        zero = (0.0,) * 6
        self._stages = [deque([zero] * 3, maxlen=3) for _ in range(3)]

    def update(self, values):
        """只滤波有限的六轴速度；非法数据也会清掉已有历史。"""
        values = tuple(values)
        if len(values) != 6 or not all(math.isfinite(value) for value in values):
            self.reset()
            raise ValueError("连续摇杆速度必须包含六个有限数值")
        for stage in self._stages:
            stage.append(values)
            values = tuple(sum(axis) / len(stage) for axis in zip(*stage))
        return tuple(0.0 if abs(value) < 1e-12 else value for value in values)


class ContinuousInput(runtime.StandaloneInput):
    """在底层物理授权之后仅平滑选中手臂的末端速度。"""

    def __init__(self, config):
        """使用连续摇杆手势和原有模式、选臂及失联门禁。"""
        self._velocity_filter = VelocityFilter()
        super().__init__(config, arm_points=False)

    def _clear_history(self):
        """清除与旧作用域或采样间断相关的速度历史。"""
        self._velocity_filter.reset()
        self._filter_scope = None
        self._filter_sample_ns = None

    def reset(self):
        """每次设备会话从没有缓存、速度或输入资格开始。"""
        self._clear_history()
        self._last_snapshot = None
        self._last_source_ns = None
        super().reset()

    def consume(self, joy, now_ns, wall_ns):
        """用原始采样时间发送平滑速度，松肩和源异常立即清除滤波。"""
        try:
            if self._last_snapshot is not None and joy.stamp_ns == self._last_snapshot.stamp_ns:
                if (joy != self._last_snapshot or
                        not 0 <= now_ns - self.sample_ns < COMMAND_TIMEOUT_NS or
                        not 0 <= wall_ns - joy.stamp_ns < COMMAND_TIMEOUT_NS):
                    raise RuntimeError("连续手柄同戳输入发生变化或采样已过期")
                return self.command, self._last_source_ns
            command, sample_ns = super().consume(joy, now_ns, wall_ns)
            command = self._filter_arm(command, joy, now_ns, sample_ns)
        except (ValueError, RuntimeError, IndexError):
            self._clear_history()
            self._last_snapshot = None
            self._last_source_ns = None
            raise
        self.command = command
        self._last_snapshot, self._last_source_ns = joy, sample_ns
        return command, sample_ns

    def _filter_arm(self, command, joy, now_ns, sample_ns):
        """回中允许滤波器的有限尾部，撤销授权则直接输出原停止帧。"""
        authorized = (command.mode == MODE_ARM and command.enabled and command.arm != ARM_NONE
                      and joy.buttons[LB_BUTTON] and sample_ns is not None
                      and 0 <= now_ns - sample_ns < COMMAND_TIMEOUT_NS)
        if not authorized:
            self._clear_history()
            return command
        scope = command.epoch, command.scope, command.precision
        if (scope != self._filter_scope or
                sample_ns - self._filter_sample_ns > MAX_FILTER_GAP_NS):
            self._clear_history()
        self._filter_scope = scope
        self._filter_sample_ns = sample_ns
        velocity = self._velocity_filter.update(command.linear + command.angular)
        return validate(replace(command, linear=velocity[:3], angular=velocity[3:]))


class Telemetry:
    """按选臂记录滚动轨迹的提交、跟随和限速情况，每五秒汇总。"""

    def __init__(self, clock=time.monotonic, log=runtime.journal):
        """每个 SDK 工作进程使用独立的监测对象。"""
        self._clock = clock
        self._log = log
        self._at = clock()
        self.side = None
        self._reset()

    def _reset(self):
        """清除上一汇总区间的计数和峰值。"""
        self.plans = self.submitted = self.seams = self.deferred = 0
        self.elapsed_ms = []
        self.reasons = {}
        self.raw_max = self.residual_max = self.lag_max = 0.0
        self.limit_count = 0
        self.limit_min = 1.0

    def select(self, side):
        """换臂之前结束上一侧的统计。"""
        if side != self.side:
            self.emit(force=True)
            self.side = side

    def track(self, raw, residual, lag):
        """保留本区间反馈误差和滞后峰值。"""
        self.raw_max = max(self.raw_max, raw)
        self.residual_max = max(self.residual_max, residual)
        self.lag_max = max(self.lag_max, lag)

    def limit(self, scale):
        """记录自适应缩步的次数和最小比例。"""
        self.limit_count += 1
        self.limit_min = min(self.limit_min, scale)

    def failure(self, error):
        """按故障类型和原因聚合拒绝事件。"""
        key = type(error).__name__ + ":" + str(error).split("：", 1)[0]
        self.reasons[key] = self.reasons.get(key, 0) + 1

    def emit(self, force=False):
        """沿用线上汇总标签和字段，不逐点输出原始轨迹。"""
        now = self._clock()
        if not force and now - self._at < LOG_INTERVAL_SECONDS:
            return
        if self.plans:
            times = sorted(self.elapsed_ms)
            p95 = times[min(len(times) - 1, int(len(times) * 0.95))] if times else 0.0
            side = arm.SIDE_NAMES.get(self.side, str(self.side))
            self._log(
                f"continue-lh metrics side={side} plans={self.plans} submitted={self.submitted} "
                f"seams={self.seams} deferred={self.deferred} plan_p95_ms={p95:.1f} "
                f"track_raw_max={self.raw_max:.5f} track_residual_max={self.residual_max:.5f} "
                f"lag_max_ms={self.lag_max * 1000:.0f} limit_count={self.limit_count} "
                f"limit_min={self.limit_min:.3f} reasons={self.reasons}"
            )
        self._at = now
        self._reset()


def _arm_controller(robot, sdk, clock, wall_clock):
    """以显式工厂选择滚动后端，按原环境配置和标定模型加载。"""
    from rolling_control import RollingBackend

    backend_type = partial(RollingBackend, telemetry=Telemetry())
    backend = partial(arm._configured_backend, backend_type=backend_type)
    return arm.ArmController(robot, sdk, clock, wall_clock, backend_factory=backend,
                             pose_update_ns=POSE_UPDATE_NS)


def main(argv=None, *, worker_path=None):
    """通过同一 run 入口启动父进程和继承套接字的 SDK 子进程。"""
    if worker_path is None:
        current = Path(__file__)
        worker_path = current.with_name("run" + current.suffix)
    return runtime.main(argv, worker_path=worker_path, input_factory=ContinuousInput,
                        arm_factory=_arm_controller, poll_timeout_ms=POLL_PERIOD_MS,
                        arm_tick_seconds=INPUT_PERIOD, startup_message=STARTUP_MESSAGE)
