from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """启动 Xbox 手柄遥控：joy_node + joy_remote（共享内存遥控节点）。

    语音包 preset_voice 需单独启动：
        ros2 launch preset_voice preset_voice.launch.py audio_device:="hw:2,0"
    """
    return LaunchDescription(
        [
            # Node(
            #     package="joy",
            #     executable="joy_node",
            #     name="joy_node",
            #     output="screen",
            # ),
            Node(
                package="wheeltec_joy",
                executable="joy_remote",
                name="joy_remote",
                output="screen",
                parameters=[
                    {
                        # 底盘/臂速度系数（可调）
                        "v_linear": 0.3,
                        "v_angular": 0.5,
                        "arm_x_rate": 0.03,
                        "arm_y_rate": 0.03,
                        "arm_z_max": 0.03,
                        "width_rate": 0.03,
                        # 控制码
                        "code1": 1500,
                        "code2": 2500,
                        # 右夹爪（左夹爪预留，未接入）
                        "gripper_action_name": "/gripper/gripper_cmd",
                        "gripper_param_node": "/gripper/z_efg_c65_gripper",
                        "gripper_speed_mmps": 5.0,
                        "gripper_open": 0.065,
                        "gripper_close": 0.0,
                        "gripper_effort": 60.0,
                        "gripper_deadband": 0.001,
                    }
                ],
            ),
        ]
    )
