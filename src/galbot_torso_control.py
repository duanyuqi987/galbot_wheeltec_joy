"""把已限速的升降意图交给银河厂家三关节联动控制。"""

import math
import time

SDK_MIN_HEIGHT = 0.96
SDK_MAX_HEIGHT = 1.54
MIN_HEIGHT = 0.98
MAX_HEIGHT = 1.52
MAX_STEP = 0.005
DURATION = 0.50
UPDATE_NS = 250_000_000
TF_MAX_AGE_NS = 300_000_000
TF_FUTURE_TOLERANCE_NS = 50_000_000
TF_TIMEOUT_MS = 50
MIN_UP_COMPONENT = math.cos(math.radians(3.0))


def target_height(height, rate):
    """生成不超过 5 mm 的局部高度目标，超出软区时仅允许向内回退。"""
    if (rate > 0.0 and height >= MAX_HEIGHT) or (rate < 0.0 and height <= MIN_HEIGHT):
        return None
    step = min(MAX_STEP, abs(rate) * DURATION)
    return min(height + step, MAX_HEIGHT) if rate > 0.0 else max(height - step, MIN_HEIGHT)


def measured_height(transform, wall_ns):
    """校验最新的七维 TF 和直立姿态，返回实测高度。"""
    pose, stamp_ns = transform
    if len(pose) != 7 or not all(math.isfinite(value) for value in pose):
        raise RuntimeError("躯干 TF 必须包含七个有限位姿数")
    if (type(stamp_ns) is not int or stamp_ns <= 0 or
            not -TF_FUTURE_TOLERANCE_NS <= wall_ns - stamp_ns < TF_MAX_AGE_NS):
        raise RuntimeError("躯干 TF 时间戳异常或已过期")
    _, _, height, qx, qy, qz, qw = pose
    if not SDK_MIN_HEIGHT <= height <= SDK_MAX_HEIGHT:
        raise RuntimeError("躯干实测高度超出厂家允许范围")
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not 0.99 <= norm <= 1.01:
        raise RuntimeError("躯干 TF 四元数未归一化")
    # 躯干 z 轴与底盘 z 轴的夹角，能覆盖同时发生的俯仰和横滚。
    up_component = 1.0 - 2.0 * (qx * qx + qy * qy) / (norm * norm)
    if up_component < MIN_UP_COMPONENT:
        raise RuntimeError("躯干明显倾斜，停止遥控升降")
    return height


class TorsoController:
    """按实测高度执行有限前瞻，结束后只清理本模块使用的轨迹。"""

    def __init__(self, robot, sdk, clock=time.monotonic_ns, wall_clock=time.time_ns):
        """保存厂家对象及双时钟，本身不读写任何躯干状态。"""
        self._robot = robot
        self._sdk = sdk
        self._clock = clock
        self._wall_clock = wall_clock
        self._next_update_ns = 0
        self._active = False

    def move(self, rate, verify_current):
        """最多每 250 ms 读取一次位姿；通过指令时效检查后才发新目标。"""
        now = self._clock()
        if now < self._next_update_ns:
            return
        transform = self._robot.get_transform("base_link", "head_base_link", 0, TF_TIMEOUT_MS)
        height = measured_height(transform, self._wall_clock())
        target = target_height(height, rate)
        self._next_update_ns = self._clock() + UPDATE_NS
        if target is None:
            self.stop()
            return
        verify_current()
        self._active = True
        status = self._robot.set_leg_height(target, duration=DURATION, is_blocking=False)
        if status != self._sdk.ControlStatus.SUCCESS:
            raise RuntimeError(f"银河 SDK 躯干高度发送失败 {status!r}")

    def _clear_target(self):
        """构造仅针对 leg_height 任务及 leg 控制组的厂家 CLEAR 指令。"""
        sdk = self._sdk
        task = sdk.TargetTaskTrajectory()
        task_config = sdk.TargetConfig()
        task_config.target_type = sdk.TARGET_TYPE_CLEAR
        task.target_config = task_config
        group = sdk.TargetGroupTrajectory()
        group_config = sdk.TargetConfig()
        group_config.target_type = sdk.TARGET_TYPE_CLEAR
        group.target_config = group_config
        target = sdk.SingoriXTarget()
        target.target_task_trajectory_map = {"leg_height": task}
        target.target_group_trajectory_map = {"leg": group}
        status = self._robot.publish_target(target)
        if status != sdk.ControlStatus.SUCCESS:
            raise RuntimeError(f"银河 SDK 躯干目标清除失败 {status!r}")

    def stop(self):
        """清理发过的目标，清除异常时仅对 leg 控制器尝试兜底停止并报错。"""
        if not self._active:
            return
        try:
            self._clear_target()
        except Exception as error:
            try:
                status = self._robot.stop_controller("leg")
                if status != self._sdk.ControlStatus.SUCCESS:
                    raise RuntimeError(f"leg 控制器停车失败 {status!r}")
            except Exception as fallback_error:
                raise RuntimeError(f"{error}。{fallback_error}") from fallback_error
            self._active = False
            raise RuntimeError(f"{error}。已执行 leg 控制器兜底停车") from error
        self._active = False
