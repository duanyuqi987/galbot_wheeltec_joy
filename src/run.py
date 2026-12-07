#!/usr/bin/python3
"""银河 G1 连续遥控发布入口，父进程与 SDK 子进程共用此文件。"""

# 无 ROS 的公开入口。父进程读取手柄并建立通信，SDK 子进程执行控制。
# 两个进程经由这个入口装配同一套连续输入和机械臂后端配置。
from continuous_control import main


if __name__ == "__main__":
    # 把入口路径交给运行时，使子进程从同一发布目录启动，避免混用不同版本。
    raise SystemExit(main(worker_path=__file__))
