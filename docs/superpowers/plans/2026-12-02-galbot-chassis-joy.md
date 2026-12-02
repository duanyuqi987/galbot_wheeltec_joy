# 银河 G1 手柄底盘遥控实施计划

目标是让操作者按住 LB 后用左摇杆前进、后退和原地转向。银河入口订阅独立手柄话题 `/galbot_joy/joy`，只发布 `/galbot_joy/cmd_vel` 的 `linear.x` 与 `angular.z`。

- [x] 在 `include/wheeltec_joy/galbot_joy_safety.hpp` 实现待归中、待使能和已使能三种状态。启动、错误和接收间隔达到 300 ms 时清除历史，收到松键且归中的有效帧后才能重新使能。用 `test/galbot_joy_safety_test.cpp` 验证四个方向、无效帧、超时和重新使能。
- [x] 在 `src/galbot_joy_control.cpp` 接入 ROS 2 Foxy，使用 20 Hz 定时发布及稳定时钟。按键松开和失效时发送零速度。旧轮趣可执行文件继续使用现有实现。
- [x] 在 `src/galbot_base_bridge.py` 校验速度指令，只向 SDK 传递 `[vx, 0, 0]`、`[0, 0, wz]` 与 SDK 1.10.0 的单次发送参数 `duration_s=0.0`。SDK 进程独立检查 300 ms 时限。默认干运行，真实 SDK 遇到失败时尝试停车并退出。用 `tests/test_galbot_base_bridge.py` 模拟 SDK，覆盖调用、超时和清理。
- [x] 在 `launch/galbot_joy.launch.py` 与 `scripts/run_galbot_joy.sh` 提供入口，更新构建、安装和操作说明。检查旧夹爪与语音目标的显式构建选项。
- [x] 运行 `g++ -std=c++14 -Wall -Wextra -Wpedantic -Werror -Iinclude test/galbot_joy_safety_test.cpp -o /tmp/galbot_joy_safety_test && /tmp/galbot_joy_safety_test`、`python3 -m unittest discover -s tests -v`、`python3 -m py_compile src/galbot_base_bridge.py launch/galbot_joy.launch.py`、`bash -n scripts/run_galbot_joy.sh` 和 `git diff --check`。主控在目标主机复验 Foxy 构建和干运行。
