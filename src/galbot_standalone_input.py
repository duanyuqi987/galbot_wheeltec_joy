"""无 ROS 入口的模式、躯干俯仰、双臂与头部输入门禁。"""

import math
from typing import NamedTuple

from galbot_joy_device_guard import (
    A_BUTTON, B_BUTTON, FACE_BUTTONS, HAT_AXES, LB_BUTTON, RB_BUTTON, STICK_AXES,
    TRIGGER_AXES, TRIGGER_DEADZONE, X_BUTTON, Y_BUTTON,
)
from galbot_teleop_protocol import (
    ARM_FINE_LIMITS, ARM_LEFT, ARM_NONE, ARM_NORMAL_LIMITS, ARM_RIGHT,
    GRIPPER_FINE_MPS, GRIPPER_NORMAL_MPS, HEAD_LIMITS, LEAN_LIMITS, MODE_ARM, MODE_BASE,
    MODE_HEAD, MODE_LEAN, MODE_LEAN_LOWER, Command,
)

DEADZONE = 0.12
POINT_TRIGGER = (0.40 - DEADZONE) / (1.0 - DEADZONE)
FACE_MASK = sum(1 << button for button in FACE_BUTTONS)


def scale(axis, limit):
    """将死区外的输入映射到对应速度上限，保留轴的符号。"""
    magnitude = max(0.0, abs(axis) - DEADZONE)
    return math.copysign(limit * (magnitude / (1.0 - DEADZONE)), axis)


def trigger(axis):
    """飞智扳机释放为 +1，转换为去除死区后的 0 至 1 压力。"""
    return max(0.0, (1.0 - axis) / 2.0 - TRIGGER_DEADZONE) / (1.0 - TRIGGER_DEADZONE)


def bounded(vector, limit):
    """限制三轴合成速率，保留推杆的方向和比例。"""
    factor = limit / max(1.0, math.hypot(*vector))
    return tuple(value * factor for value in vector)


class Controls(NamedTuple):
    """光标轴和肩键已经过校验、归一化并消除死区。"""

    sticks: tuple
    triggers: tuple
    hat: tuple
    lb: bool
    rb: bool

    @classmethod
    def from_snapshot(cls, joy, require_hat):
        """按飞智固定映射解析快照，拒绝缺轴、非法键和非离散十字键。"""
        if (len(joy.axes) <= TRIGGER_AXES[-1] or len(joy.buttons) <= RB_BUTTON or
                not all(math.isfinite(axis) and -1.0 <= axis <= 1.0 for axis in joy.axes) or
                not all(type(button) is int and button in (0, 1) for button in joy.buttons)):
            raise ValueError("飞智接收器的轴或按钮值无效")
        hat = tuple(joy.axes[index] for index in HAT_AXES if index < len(joy.axes))
        if (len(hat) == 1 or (require_hat and not hat) or
                any(value not in (-1.0, 0.0, 1.0) for value in hat)):
            raise ValueError("飞智接收器的十字键状态无效")
        return cls(
            tuple(scale(joy.axes[index], 1.0) for index in STICK_AXES),
            tuple(trigger(joy.axes[index]) for index in TRIGGER_AXES), hat,
            bool(joy.buttons[LB_BUTTON]), bool(joy.buttons[RB_BUTTON]),
        )

    @property
    def sticks_triggers_centered(self):
        """摇杆与扳机均处于各自死区时允许保留头部作用域。"""
        return not (any(self.sticks) or any(self.triggers))

    @property
    def centered(self):
        """进入新操作层之前需要摇杆、扳机和可用十字键均回中。"""
        return self.sticks_triggers_centered and not any(self.hat)

    @property
    def neutral(self):
        """面键和释放后的重新使能都要求双肩松开与回中。"""
        return self.centered and not (self.lb or self.rb)


class LeanInput:
    """BASE 的 LB 加单根十字轴用于独占俯仰，换轴或换向须物理回中。"""

    def __init__(self):
        """新的接收器会话或模式切换需要重新观察真实中立。"""
        self._ready = False
        self._locked = False
        self._active = None
        self._generations = None

    def consume(self, joy):
        """返回接管的指令与代次边界，普通 BASE 输入交给原肩键处理。"""
        inputs = Controls.from_snapshot(joy, require_hat=True)
        generations = joy.lb_generation, joy.rb_generation
        previous, self._generations = self._generations, generations
        if any(type(value) is not int or value < 0 for value in generations):
            raise ValueError("躯干俯仰的肩键释放代次异常")
        if previous is not None and any(new < old for new, old in zip(generations, previous)):
            raise RuntimeError("躯干俯仰的肩键释放代次倒退")
        released = previous is not None and generations != previous
        horizontal, vertical = inputs.hat
        chord = inputs.lb and (horizontal or vertical)
        valid = (chord and not (released or inputs.rb or (horizontal and vertical)) and
                 inputs.sticks_triggers_centered)
        request = (MODE_LEAN_LOWER, horizontal) if horizontal else (MODE_LEAN, vertical)

        if self._active is not None:
            if valid and request == self._active:
                mode, sign = request
                return Command(mode=mode, enabled=True, lean=sign * LEAN_LIMITS[mode]), False
            self._active = None
            self._ready = inputs.neutral
            self._locked = not inputs.neutral
            return (None if inputs.neutral else Command()), True
        if inputs.neutral:
            self._ready = True
            self._locked = False
            return None, False
        if self._locked:
            return Command(), False
        if chord:
            if valid and self._ready:
                self._active = request
                return Command(mode=request[0]), True
            self._locked = True
            self._ready = False
            return Command(), False
        return None, False


class ManipulatorInput:
    """解读已验证硬件的边沿与摇杆，生成互斥的 ARM、HEAD 指令。"""

    def __init__(self, *, arm_enabled, head_enabled, arm_points):
        """每次物理连接从 BASE、未选臂、普通档和无授权开始。"""
        self._arm_enabled = arm_enabled
        self._head_enabled = head_enabled
        self._arm_points = arm_points
        self.mode = MODE_BASE
        self.arm = ARM_NONE
        self.precision = False
        self._generations = None
        self._seen_neutral = False
        self._was_neutral = False
        self._arm_ready = False
        self._grip_ready = False
        self._rotation = False
        self._layer_pending = False
        self._head_active = False
        self._head_locked = False
        self.physical_neutral = False
        self._clear_point()

    def _clear_point(self, rearm=False):
        """撤销锁存方向，只有已合格的回中事件可以预备下一次触发。"""
        self._point_id = 0
        self._point_motion = (0.0, 0.0, 0.0)
        self._point_ready = rearm

    def consume(self, joy, sample_ns):
        """返回当前组选路和速度，以及是否必须在新 epoch 先发送零帧。"""
        inputs = Controls.from_snapshot(joy, self._head_enabled)
        self.physical_neutral = inputs.neutral
        lb_released, rb_released, presses = self._edges(joy)
        was_neutral, seen_neutral = self._was_neutral, self._seen_neutral
        self._was_neutral = inputs.neutral
        self._seen_neutral = seen_neutral or inputs.neutral
        if (seen_neutral and inputs.neutral and not (self._head_active or self._head_locked)
                and self._face_press(presses)):
            self._arm_ready = self._grip_ready = self.arm != ARM_NONE
            self._rotation = self._layer_pending = False
            self._clear_point(rearm=self._arm_ready)
            return self._idle(), True
        if self.mode == MODE_BASE:
            return Command(), False
        if self._head_active:
            return self._head(inputs, lb_released or rb_released)
        if self._head_locked:
            if inputs.neutral:
                self._head_locked = False
                self._arm_ready = self._grip_ready = self.arm != ARM_NONE
            return self._idle(), lb_released or rb_released
        if self._head_enabled and inputs.rb and not inputs.lb:
            return self._enter_head(was_neutral and inputs.centered and
                                    not (lb_released or rb_released))
        return self._arm(inputs, lb_released, rb_released, joy.lb_pressed_with_trigger, sample_ns)

    def _edges(self, joy):
        """消耗原始代次，每个快照只认一个有资格的单次面键按下沿。"""
        generations = (joy.lb_generation, joy.rb_generation, *joy.press_generations)
        mask = joy.eligible_mask
        if (len(generations) != 2 + len(FACE_BUTTONS) or
                any(type(value) is not int or value < 0 for value in generations) or
                type(mask) is not int or not 0 <= mask <= FACE_MASK):
            raise ValueError("飞智接收器的按钮代次或按下资格异常")
        previous, self._generations = self._generations, generations
        if previous is None:
            return False, False, 0
        lb, rb, *face = (new - old for new, old in zip(generations, previous))
        if min(lb, rb, *face) < 0:
            raise RuntimeError("接收器按钮代次倒退")
        presses = sum(1 << button for button, count in zip(FACE_BUTTONS, face) if count)
        if sum(face) != 1 or presses & mask != presses:
            presses = 0
        return bool(lb), bool(rb), presses

    def _face_press(self, presses):
        """切换模式或更新选臂与档位，只有发生实际变更才返回边界。"""
        if presses == 1 << Y_BUTTON:
            self.mode = MODE_ARM if self.mode == MODE_BASE else MODE_BASE
            self.arm = ARM_NONE
            self.precision = False
            return True
        if self.mode != MODE_ARM or not self._arm_enabled:
            return False
        if presses == 1 << A_BUTTON:
            self.precision = not self.precision
            return True
        if presses in (1 << X_BUTTON, 1 << B_BUTTON):
            requested = ARM_LEFT if presses == 1 << X_BUTTON else ARM_RIGHT
            self.arm = ARM_NONE if self.arm == requested else requested
            return True
        return False

    def _idle(self):
        """保持 ARM 选路，但仅启用 HEAD 时待命使用无授权执行器的 BASE 零帧。"""
        if self.mode == MODE_ARM and self._arm_enabled:
            return Command(mode=MODE_ARM, arm=self.arm, precision=self.precision,
                           rotation_mode=self._rotation)
        return Command()

    def _enter_head(self, qualified):
        """RB 从完全中立单独按下才进入 HEAD。其他 RB 持按需重新松开回中。"""
        self._arm_ready = self._grip_ready = self._rotation = self._layer_pending = False
        self._clear_point()
        self._head_active = qualified
        self._head_locked = not qualified
        return (Command(mode=MODE_HEAD) if qualified else self._idle()), True

    def _head(self, inputs, shoulder_released):
        """头部只输出十字键偏航/俯仰，冲突或松肩立刻退出作用域。"""
        if shoulder_released or inputs.lb or not inputs.rb or not inputs.sticks_triggers_centered:
            self._head_active = False
            self._head_locked = not inputs.neutral
            self._arm_ready = self._grip_ready = inputs.neutral and self.arm != ARM_NONE
            return self._idle(), True
        rates = tuple(axis * limit for axis, limit in zip(inputs.hat, HEAD_LIMITS))
        return Command(mode=MODE_HEAD, enabled=any(rates), head=rates), False

    def _arm(self, inputs, lb_released, rb_released, lb_pressed_with_trigger, sample_ns):
        """普通 LB 周期保留末端控制，扳机先按的周期单独处理夹爪。"""
        if self.arm == ARM_NONE:
            return self._idle(), lb_released or rb_released
        grip_centered = not (inputs.rb or any(inputs.sticks) or any(inputs.hat))
        self._update_grip_ready(inputs, grip_centered, lb_released or rb_released)
        if inputs.lb and lb_pressed_with_trigger:
            self._arm_ready = False
        rotation = inputs.lb and inputs.rb
        visible_layer_change = rotation != self._rotation
        layer_changed = visible_layer_change or (rotation and rb_released)
        self._rotation = rotation
        boundary = layer_changed or lb_released or rb_released
        if self._arm_points and (self._arm_ready or self._point_id):
            conflicted = inputs.lb and any(inputs.hat)
            mixed_layer = layer_changed and inputs.lb and not inputs.centered
            centered_layer_change = visible_layer_change and inputs.lb and inputs.centered and not lb_released
            point_interrupted = boundary and self._point_id and not (inputs.neutral or centered_layer_change)
            if conflicted or mixed_layer or point_interrupted:
                self._arm_ready = False
                self._clear_point()
                self._layer_pending = False
                return self._idle(), True
        if self._arm_points and (boundary or not inputs.lb):
            self._clear_point(rearm=inputs.neutral)
        if not inputs.lb or lb_released:
            self._arm_ready = inputs.neutral
            self._layer_pending = False
        elif layer_changed:
            self._layer_pending = True
        elif self._layer_pending and inputs.centered:
            # 当前帧只提供新的零证据，下一帧才可动作。
            self._layer_pending = False
            if self._arm_points and self._arm_ready:
                self._point_ready = True
            return self._idle(), False
        if boundary or not inputs.lb or self._layer_pending:
            return self._idle(), boundary
        if self._arm_ready:
            return self._arm_motion(inputs, sample_ns), False
        if self._grip_ready and grip_centered:
            return Command(mode=MODE_ARM, arm=self.arm, enabled=True, precision=self.precision,
                           gripper=self._gripper_rate(inputs.triggers)), False
        return self._idle(), False

    def _update_grip_ready(self, inputs, centered, shoulder_released):
        """一次全中立可随后预扣一个扳机，松肩撤销本次夹爪授权。"""
        if shoulder_released:
            self._grip_ready = inputs.neutral
        elif not inputs.lb:
            self._grip_ready = inputs.neutral or (
                self._grip_ready and centered and not all(inputs.triggers)
            )
        elif centered and not any(inputs.triggers):
            # 选臂后保持 LB 的干净零帧只恢复后续扳机权限。
            self._grip_ready = True

    def _gripper_rate(self, triggers):
        """按档位转换扳机压力，双扳机同按时请求零速。"""
        lt, rt = triggers
        limit = GRIPPER_FINE_MPS if self.precision else GRIPPER_NORMAL_MPS
        return (lt - rt) * limit if not (lt and rt) else 0.0

    def _arm_motion(self, inputs, sample_ns):
        """按当前映射生成方向；独立入口只捕获已获权的单次有效拨杆。"""
        left_x, left_y, right_x, right_y = inputs.sticks
        linear_limit, angular_limit = ARM_FINE_LIMITS if self.precision else ARM_NORMAL_LIMITS
        if self._rotation:
            stick_vector, limit = (right_x, left_y, left_x), angular_limit
        else:
            stick_vector, limit = (left_y, left_x, right_y), linear_limit
        motion = bounded(stick_vector, limit)
        if self._arm_points:
            if not any(inputs.sticks):
                self._point_ready = True
            elif self._point_ready and max(map(abs, stick_vector)) >= POINT_TRIGGER:
                self._point_ready = False
                self._point_id = sample_ns
                self._point_motion = motion
            motion = self._point_motion
        return Command(mode=MODE_ARM, arm=self.arm, enabled=True, precision=self.precision,
                       rotation_mode=self._rotation, gripper=self._gripper_rate(inputs.triggers),
                       linear=(0.0, 0.0, 0.0) if self._rotation else motion,
                       angular=motion if self._rotation else (0.0, 0.0, 0.0),
                       point_id=self._point_id)
