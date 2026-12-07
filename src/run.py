#!/usr/bin/python3
"""银河 G1 连续遥控发布入口，父进程与 SDK 子进程共用此文件。"""

from continuous_control import main


if __name__ == "__main__":
    raise SystemExit(main(worker_path=__file__))
