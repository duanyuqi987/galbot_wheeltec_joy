"""启动银河 G1 底盘和双臂手柄遥控，干运行使用独立话题。"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def parameter(name, value_type):
    """将 launch 字符串转换为 Foxy 节点声明的参数类型。"""
    return ParameterValue(LaunchConfiguration(name), value_type=value_type)


def stop_on_exit(process, reason):
    """任一节点退出即关闭整组，触发仍存活的底盘链路停车。"""
    return RegisterEventHandler(
        OnProcessExit(target_action=process, on_exit=[EmitEvent(event=Shutdown(reason=reason))])
    )


def device_node(context, remappings, joy_topic):
    """有 by-id 路径时直接绑定目标接收器，保留手动模式的普通 SDL 驱动。"""
    path = LaunchConfiguration("device_path").perform(context)
    name = LaunchConfiguration("device_name").perform(context)
    if path:
        mapping = {
            "axis_linear": "1", "axis_angular": "0", "enable_button": "4",
            "axis_waist": "3", "axis_torso": "4", "right_enable_button": "5",
        }
        if any(LaunchConfiguration(key).perform(context) != value
               for key, value in mapping.items()):
            raise ValueError("by-id 模式固定使用飞智手柄的双摇杆和肩键映射")
        return Node(
            package="wheeltec_joy", executable="galbot_joy_device_guard.py", output="screen",
            remappings=remappings,
            parameters=[{
                "device_path": path,
                "device_name": name or "Microsoft X-Box360 pad",
                "deadzone": parameter("deadzone", float),
            }],
        )
    device_id = int(LaunchConfiguration("device_id").perform(context))
    if not 0 <= device_id <= 2_147_483_647:
        raise ValueError("device_id 必须是非负 SDL 设备编号")
    return Node(
        package="joy", executable="joy_node", output="screen",
        remappings=[("joy", joy_topic)],
        parameters=[{
            "device_id": device_id, "device_name": name, "deadzone": 0.0,
            "autorepeat_rate": 20.0, "sticky_buttons": False,
        }],
    )


def require_service_lock(device_path):
    """真机模式必须继承服务对固定锁文件的独占权，并绑定 by-id 接收器。"""
    import fcntl

    if not device_path:
        raise RuntimeError("真机模式必须绑定接收器，请使用 sudo systemctl start galbot-joy.service")
    try:
        expected = Path("/run/galbot-joy/control.lock").stat()
        opened = os.fstat(9)
        if (opened.st_dev, opened.st_ino) != (expected.st_dev, expected.st_ino):
            raise OSError("继承的 FD 9 与服务锁不同")
        fcntl.flock(9, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as error:
        raise RuntimeError("真机模式请使用 sudo systemctl start galbot-joy.service") from error


def start_group(context):
    """按模式隔离手柄和速度话题，避免干运行影响已经待命的实机服务。"""
    dry_run = IfCondition(LaunchConfiguration("dry_run")).evaluate(context)
    if not dry_run:
        require_service_lock(LaunchConfiguration("device_path").perform(context))
    namespace = "/galbot_joy_dry_run" if dry_run else "/galbot_joy"
    joy_topic = namespace + "/joy"
    remappings = [
        ("/galbot_joy/joy", joy_topic),
        ("/galbot_joy/control", namespace + "/control"),
        ("/galbot_joy/status", namespace + "/status"),
        ("/galbot_joy/sdk_ready", namespace + "/sdk_ready"),
    ] if dry_run else []
    driver = device_node(context, remappings, joy_topic)
    control = Node(
        package="wheeltec_joy", executable="galbot_joy_control", output="screen",
        remappings=remappings,
        parameters=[{
            "axis_linear": parameter("axis_linear", int),
            "axis_angular": parameter("axis_angular", int),
            "enable_button": parameter("enable_button", int),
            "axis_waist": parameter("axis_waist", int),
            "axis_torso": parameter("axis_torso", int),
            "right_enable_button": parameter("right_enable_button", int),
            "deadzone": parameter("deadzone", float),
            "v_linear": parameter("v_linear", float),
            "v_angular": parameter("v_angular", float),
            "v_waist": parameter("v_waist", float),
            "v_torso": parameter("v_torso", float),
            "dry_run": dry_run,
        }],
    )
    bridge = Node(
        package="wheeltec_joy", executable="galbot_base_bridge.py", output="screen",
        remappings=remappings,
        parameters=[{"dry_run": dry_run}],
        sigterm_timeout="5", sigkill_timeout="5",
    )
    return [
        stop_on_exit(driver, "手柄驱动已退出"),
        stop_on_exit(control, "手柄速度控制已退出"),
        stop_on_exit(bridge, "银河遥控桥接已退出"),
        driver, control, bridge,
    ]


def generate_launch_description():
    """声明 Foxy 启动参数，保持默认干运行。"""
    defaults = {
        "device_id": "0", "device_name": "", "device_path": "",
        "axis_linear": "1", "axis_angular": "0", "enable_button": "4",
        "axis_waist": "3", "axis_torso": "4", "right_enable_button": "5",
        "deadzone": "0.12", "v_linear": "0.35", "v_angular": "0.30",
        "v_waist": "0.10", "v_torso": "0.01", "dry_run": "true",
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        OpaqueFunction(function=start_group),
    ])
