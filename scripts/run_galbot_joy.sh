#!/usr/bin/env bash
set -eo pipefail

# GALBOT_JOY_WS 指向已构建的 colcon 工作区，默认使用当前目录。
workspace="${GALBOT_JOY_WS:-$PWD}"
ros_setup=/opt/ros/foxy/setup.bash
workspace_setup="$workspace/install/setup.bash"

if [[ ! -r "$ros_setup" || ! -r "$workspace_setup" ]]; then
    printf '缺少 ROS Foxy 或工作区的环境脚本。工作区为 %s\n' "$workspace" >&2
    exit 1
fi

# 清除调用终端的 Python 和库搜索路径，随后由 ROS 与工作区设置。
# GALBOT_SDK_DIR 只由 SDK 子进程读取，当前进程不会加载银河原生库。
unset PYTHONHOME PYTHONPATH LD_LIBRARY_PATH LD_PRELOAD
export PYTHONNOUSERSITE=1
source "$ros_setup"
source "$workspace_setup"
exec /usr/bin/python3 /opt/ros/foxy/bin/ros2 launch wheeltec_joy galbot_joy.launch.py "$@"
