import argparse
import os
import select
import signal
import shutil
import sys
import termios
import time
import tty

import numpy as np

from .information_center import (
    ROB_REF_DATA_SHM_NAME,
    ROB_REF_DATA_SIZE,
    Rob_Ref_Data,
    get_shared_memory,
    write_struct_to_shm,
)


MODE_BOTH = "both"
MODE_LEFT = "left"
MODE_RIGHT = "right"

MODE_LABELS = {
    MODE_BOTH: "BOTH / 双手同步",
    MODE_LEFT: "LEFT / 仅左手",
    MODE_RIGHT: "RIGHT / 仅右手",
}


def clamp(value, min_value, max_value):
    return max(min_value, min(max_value, value))


def approach_zero(value, rate, dt):
    """以指定速率将数值线性减小到零。"""
    step = rate * dt
    if value > 0.0:
        return max(0.0, value - step)
    if value < 0.0:
        return min(0.0, value + step)
    return 0.0


class NonBlockingKeyboard:
    """Linux 终端非阻塞按键读取器。"""

    def __init__(self):
        self.fd = None
        self.old_termios = None
        self._esc_buffer = ""

    def __enter__(self):
        if not os.isatty(sys.stdin.fileno()):
            raise RuntimeError("stdin is not a tty. Please run in an interactive terminal.")

        self.fd = sys.stdin.fileno()
        self.old_termios = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)

        # 关闭按键回显，避免状态面板被输入字符打乱。
        new_attr = termios.tcgetattr(self.fd)
        new_attr[3] = new_attr[3] & ~termios.ECHO
        termios.tcsetattr(self.fd, termios.TCSANOW, new_attr)

        if os.isatty(sys.stdout.fileno()):
            sys.stdout.write("\033[?1049h\033[?25l\033[H\033[J")
            sys.stdout.flush()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        if os.isatty(sys.stdout.fileno()):
            sys.stdout.write("\033[?25h\033[?1049l")
            sys.stdout.flush()
        if self.fd is not None and self.old_termios is not None:
            termios.tcsetattr(self.fd, termios.TCSANOW, self.old_termios)

    def poll(self):
        """读取当前所有可用按键事件，并返回状态更新。"""
        updates = {}
        supported = {
            "w", "s", "a", "d",              # 底盘 ds / dpsi
            "q", "e",                           # 双手间距
            "i", "k", "j", "l", "u", "o",  # 手部 x/y/z
            "b", "n", "m",                     # 双手/左手/右手模式
            "1", "2",
            "x", " ",
        }

        while True:
            rlist, _, _ = select.select([sys.stdin], [], [], 0)
            if not rlist:
                break

            ch = sys.stdin.read(1)
            if not ch:
                break
            self._esc_buffer += ch

            if self._esc_buffer == "x":
                updates["quit"] = True
                self._esc_buffer = ""
                continue
            if self._esc_buffer == " ":
                updates["clear"] = True
                self._esc_buffer = ""
                continue
            if self._esc_buffer == "1":
                updates["code"] = 1500
                self._esc_buffer = ""
                continue
            if self._esc_buffer == "2":
                updates["code"] = 2500
                self._esc_buffer = ""
                continue

            if len(self._esc_buffer) == 1:
                key = self._esc_buffer.lower()
                if key in supported:
                    updates[key] = True
                    self._esc_buffer = ""
                    continue

            # 兼容方向键：上/下/右/左分别映射为 W/S/D/A。
            if self._esc_buffer.endswith("\x1b[A"):
                updates["w"] = True
                self._esc_buffer = ""
            elif self._esc_buffer.endswith("\x1b[B"):
                updates["s"] = True
                self._esc_buffer = ""
            elif self._esc_buffer.endswith("\x1b[C"):
                updates["d"] = True
                self._esc_buffer = ""
            elif self._esc_buffer.endswith("\x1b[D"):
                updates["a"] = True
                self._esc_buffer = ""
            elif len(self._esc_buffer) > 8:
                self._esc_buffer = ""

        return updates


def make_hand_position(x, y, z):
    return np.array([float(x), float(y), float(z)], dtype=float)


def build_ref_struct(ref_state):
    ref = Rob_Ref_Data()
    ref.code = int(ref_state["code"])
    ref.s = float(ref_state["s"])
    ref.ds = float(ref_state["ds"])
    ref.phi = float(ref_state["psi"])
    ref.dphi = float(ref_state["dpsi"])
    ref.h = 0.0

    left = ref_state["left_pos"]
    right = ref_state["right_pos"]

    # 姿态矩阵沿用原脚本，仅将左右手平移目标改为独立保存。
    fp_t_lee_ref = np.array(
        [
            [1, 0, 0, left[0]],
            [0, 1, 0, left[1]],
            [0, 0, 1, left[2]],
            [0, 0, 0, 1],
        ],
        dtype=float,
    )
    fp_t_ree_ref = np.array(
        [
            [-1, 0, 0, right[0]],
            [0, 1, 0, right[1]],
            [0, 0, -1, right[2]],
            [0, 0, 0, 1],
        ],
        dtype=float,
    )

    ref.lefthand_fp[:] = fp_t_lee_ref.reshape(16).tolist()
    ref.righthand_fp[:] = fp_t_ree_ref.reshape(16).tolist()
    ref.lefthand_world[:] = fp_t_lee_ref.reshape(16).tolist()
    ref.righthand_world[:] = fp_t_ree_ref.reshape(16).tolist()
    ref.axis_l = 0.0
    ref.axis_r = 0.0
    ref.axis_force_l = 0.0
    ref.axis_force_r = 0.0
    return ref


def update_hand_positions(ref_state, mode, dx, dy, dz, width_delta, args):
    """根据当前控制模式更新目标手；未选中的手保持原目标不变。"""
    selected = []
    if mode in (MODE_BOTH, MODE_LEFT):
        selected.append("left_pos")
    if mode in (MODE_BOTH, MODE_RIGHT):
        selected.append("right_pos")

    for name in selected:
        pos = ref_state[name]
        pos[0] = clamp(pos[0] + dx, args.vb_x_min, args.vb_x_max)
        pos[1] = clamp(pos[1] + dy, args.vb_y_min, args.vb_y_max)
        pos[2] = clamp(pos[2] + dz, args.vb_z_min, args.vb_z_max)

    # Q/E 只在双手模式下调整间距，保持原脚本的左右对称变化规律。
    if mode == MODE_BOTH and width_delta != 0.0:
        left = ref_state["left_pos"]
        right = ref_state["right_pos"]
        current_width = right[2] - left[2]
        target_width = clamp(
            current_width + width_delta,
            args.vb_w_min,
            args.vb_w_max,
        )
        applied_delta = target_width - current_width
        left[2] = clamp(left[2] - applied_delta / 2.0, args.vb_z_min, args.vb_z_max)
        right[2] = clamp(right[2] + applied_delta / 2.0, args.vb_z_min, args.vb_z_max)


def render_status_panel(ref_state, control_mode):
    """生成终端状态面板。"""
    term_width = shutil.get_terminal_size((100, 30)).columns
    sep = "=" * max(60, min(120, term_width - 2))
    left = ref_state["left_pos"]
    right = ref_state["right_pos"]

    lines = [
        sep,
        "Keyboard Remote Status (100 Hz SHM Writer)",
        sep,
        "Controls:",
        "  N -> 仅控制左手，M -> 仅控制右手，B -> 双手同步控制",
        "  I/K -> 手部 x (+/-)，U/O -> 手部 y (+/-)，L/J -> 手部 z (+/-)",
        "  Q/E -> 双手模式下缩小/增大双手 z 向间距；单手模式下不动作",
        "  W/S -> ds (+/-)，A/D -> dpsi (+/-)，松开后平滑回零",
        "  1/2 -> code = 1500 / 2500",
        "  SPACE -> 释放所有持续按键，X -> 退出",
        sep,
        f"Control mode : {MODE_LABELS[control_mode]}",
        f"Left target  : x={left[0]:+.4f}, y={left[1]:+.4f}, z={left[2]:+.4f}",
        f"Right target : x={right[0]:+.4f}, y={right[1]:+.4f}, z={right[2]:+.4f}",
        sep,
        f"  {'code':<8}: {int(ref_state['code']):>10}",
        f"  {'s':<8}: {ref_state['s']:>+10.4f}",
        f"  {'ds':<8}: {ref_state['ds']:>+10.4f}",
        f"  {'psi':<8}: {ref_state['psi']:>+10.4f}",
        f"  {'dpsi':<8}: {ref_state['dpsi']:>+10.4f}",
        sep,
    ]
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="Keyboard remote for Rob_Ref_Data shared memory")
    parser.add_argument("--hz", type=float, default=100.0, help="Main loop frequency")
    parser.add_argument("--ds-init", type=float, default=0.0)
    parser.add_argument("--dpsi-init", type=float, default=0.0)
    parser.add_argument("--ds-accel", type=float, default=0.02)
    parser.add_argument("--dpsi-accel", type=float, default=0.1)
    parser.add_argument("--ds-min", type=float, default=-0.1)
    parser.add_argument("--ds-max", type=float, default=0.1)
    parser.add_argument("--dpsi-min", type=float, default=-0.5)
    parser.add_argument("--dpsi-max", type=float, default=0.5)
    parser.add_argument("--vb-w-init", type=float, default=0.2)
    parser.add_argument("--vb-x-init", type=float, default=0.5)
    parser.add_argument("--vb-y-init", type=float, default=0.9)
    parser.add_argument("--vb-z-init", type=float, default=0.0)
    parser.add_argument("--vb-w-rate", type=float, default=0.03)
    parser.add_argument("--vb-x-rate", type=float, default=0.03)
    parser.add_argument("--vb-y-rate", type=float, default=0.03)
    parser.add_argument("--vb-z-rate", type=float, default=0.03)
    parser.add_argument("--vb-w-min", type=float, default=0.1)
    parser.add_argument("--vb-w-max", type=float, default=1.0)
    parser.add_argument("--vb-x-min", type=float, default=0.4)
    parser.add_argument("--vb-x-max", type=float, default=1.0)
    parser.add_argument("--vb-y-min", type=float, default=0.7)
    parser.add_argument("--vb-y-max", type=float, default=1.3)
    parser.add_argument("--vb-z-min", type=float, default=-0.3)
    parser.add_argument("--vb-z-max", type=float, default=0.3)
    parser.add_argument("--idle-timeout", type=float, default=0.15)
    parser.add_argument("--print-every", type=float, default=0.1)
    args = parser.parse_args()

    if args.hz <= 0:
        raise ValueError("--hz must be > 0")

    dt = 1.0 / args.hz
    shm = get_shared_memory(ROB_REF_DATA_SHM_NAME, ROB_REF_DATA_SIZE)

    # 初始目标与原脚本完全一致：左右手位于虚拟箱体中心两侧。
    ref_state = {
        "s": 0.0,
        "ds": float(args.ds_init),
        "psi": 0.0,
        "dpsi": float(args.dpsi_init),
        "code": 1500,
        "left_pos": make_hand_position(
            args.vb_x_init, args.vb_y_init, args.vb_z_init - args.vb_w_init / 2.0
        ),
        "right_pos": make_hand_position(
            args.vb_x_init, args.vb_y_init, args.vb_z_init + args.vb_w_init / 2.0
        ),
    }
    control_mode = MODE_BOTH

    key_state = {
        "w": False, "s": False, "a": False, "d": False,
        "q": False, "e": False,
        "i": False, "k": False, "j": False, "l": False,
        "u": False, "o": False,
    }
    key_last_seen = {k: 0.0 for k in key_state}
    should_exit = False

    def handle_sigint(_sig, _frame):
        nonlocal should_exit
        should_exit = True

    signal.signal(signal.SIGINT, handle_sigint)
    signal.signal(signal.SIGTERM, handle_sigint)

    print("Keyboard remote started.")
    print(f"Shared memory: {ROB_REF_DATA_SHM_NAME} ({ROB_REF_DATA_SIZE} bytes)")
    last_print = time.perf_counter()

    with NonBlockingKeyboard() as kb:
        while not should_exit:
            loop_start = time.perf_counter()
            updates = kb.poll()
            now = time.perf_counter()

            if updates.get("quit", False):
                should_exit = True
            if updates.get("clear", False):
                for key in key_state:
                    key_state[key] = False
            if "code" in updates:
                ref_state["code"] = int(updates["code"])

            # 模式键是一次触发事件，不加入按住/超时状态。
            if updates.get("n", False):
                control_mode = MODE_LEFT
            elif updates.get("m", False):
                control_mode = MODE_RIGHT
            elif updates.get("b", False):
                control_mode = MODE_BOTH

            for key in key_state:
                if updates.get(key, False):
                    key_state[key] = True
                    key_last_seen[key] = now

            for key in key_state:
                if key_state[key] and now - key_last_seen[key] > args.idle_timeout:
                    key_state[key] = False

            ds_cmd = float(key_state["w"]) - float(key_state["s"])
            dpsi_cmd = float(key_state["a"]) - float(key_state["d"])

            if ds_cmd == 0.0:
                ref_state["ds"] = approach_zero(ref_state["ds"], args.ds_accel, dt)
            else:
                ref_state["ds"] = clamp(
                    ref_state["ds"] + ds_cmd * args.ds_accel * dt,
                    args.ds_min,
                    args.ds_max,
                )

            if dpsi_cmd == 0.0:
                ref_state["dpsi"] = approach_zero(ref_state["dpsi"], args.dpsi_accel, dt)
            else:
                ref_state["dpsi"] = clamp(
                    ref_state["dpsi"] + dpsi_cmd * args.dpsi_accel * dt,
                    args.dpsi_min,
                    args.dpsi_max,
                )

            ref_state["psi"] += ref_state["dpsi"] * dt
            ref_state["s"] += ref_state["ds"] * dt

            x_cmd = float(key_state["i"]) - float(key_state["k"])
            y_cmd = float(key_state["u"]) - float(key_state["o"])
            z_cmd = float(key_state["l"]) - float(key_state["j"])
            width_cmd = float(key_state["e"]) - float(key_state["q"])

            update_hand_positions(
                ref_state=ref_state,
                mode=control_mode,
                dx=x_cmd * args.vb_x_rate * dt,
                dy=y_cmd * args.vb_y_rate * dt,
                dz=z_cmd * args.vb_z_rate * dt,
                width_delta=width_cmd * args.vb_w_rate * dt,
                args=args,
            )

            ref_struct = build_ref_struct(ref_state)
            write_struct_to_shm(shm, ref_struct, ROB_REF_DATA_SIZE)

            if now - last_print >= args.print_every:
                panel = render_status_panel(ref_state, control_mode)
                sys.stdout.write("\033[H\033[J")
                sys.stdout.write(panel)
                sys.stdout.flush()
                last_print = now

            sleep_time = dt - (time.perf_counter() - loop_start)
            if sleep_time > 0:
                time.sleep(sleep_time)

    # 退出时只将底盘速度指令归零，手部目标保持在最后位置。
    ref_state["ds"] = 0.0
    ref_state["dpsi"] = 0.0
    ref_struct = build_ref_struct(ref_state)
    write_struct_to_shm(shm, ref_struct, ROB_REF_DATA_SIZE)
    print("Keyboard remote exited cleanly.")


if __name__ == "__main__":
    main()
