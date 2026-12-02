"""启动银河 G1 底盘手柄遥控，SDK 模式须在启动时明确启用。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def validate_device_id(context):
    """在启动 joy_node 前拒绝负数或无法转换为 SDL 整型索引的值。"""
    value = int(LaunchConfiguration("device_id").perform(context))
    if not 0 <= value <= 2_147_483_647:
        raise ValueError("device_id 必须是非负 SDL 设备编号")
    return []


def parameter(name, value_type):
    """将 launch 字符串转换为 Foxy 节点声明的参数类型。"""
    return ParameterValue(LaunchConfiguration(name), value_type=value_type)


def stop_on_exit(process, reason):
    """任一节点退出即关闭整组，触发仍存活的底盘链路停车。"""
    return RegisterEventHandler(
        OnProcessExit(target_action=process, on_exit=[EmitEvent(event=Shutdown(reason=reason))])
    )


def generate_launch_description():
    """组装输入、底盘映射和 SDK 桥接，不拉起其他机器人节点。"""
    driver = Node(
        package="joy", executable="joy_node", output="screen",
        remappings=[("joy", "/galbot_joy/joy")],
        parameters=[{
            "device_id": parameter("device_id", int),
            "device_name": parameter("device_name", str),
            "deadzone": 0.0,
            "autorepeat_rate": 20.0,
            "sticky_buttons": False,
        }],
    )
    control = Node(
        package="wheeltec_joy", executable="galbot_joy_control", output="screen",
        parameters=[{
            "axis_linear": parameter("axis_linear", int),
            "axis_angular": parameter("axis_angular", int),
            "enable_button": parameter("enable_button", int),
            "deadzone": parameter("deadzone", float),
            "v_linear": parameter("v_linear", float),
            "v_angular": parameter("v_angular", float),
        }],
    )
    bridge = Node(
        package="wheeltec_joy", executable="galbot_base_bridge.py", output="screen",
        parameters=[{"dry_run": parameter("dry_run", bool)}],
        sigterm_timeout="5", sigkill_timeout="5",
    )
    defaults = {
        "device_id": "0", "device_name": "", "axis_linear": "1", "axis_angular": "0",
        "enable_button": "4", "deadzone": "0.12", "v_linear": "0.15", "v_angular": "0.30",
        "dry_run": "true",
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        OpaqueFunction(function=validate_device_id),
        stop_on_exit(driver, "手柄驱动已退出"),
        stop_on_exit(control, "手柄速度控制已退出"),
        stop_on_exit(bridge, "银河底盘桥接已退出"),
        driver, control, bridge,
    ])
