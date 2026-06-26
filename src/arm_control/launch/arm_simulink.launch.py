from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare('arm_control'), 'config', 'robstride_motors.yaml'
    ])

    simulink_bridge = Node(
        package='arm_control',
        executable='simulink_bridge',
        name='simulink_bridge',
        parameters=[config],
        output='screen',
        emulate_tty=True,
    )

    joint_state_feedback = Node(
        package='arm_control',
        executable='joint_state_feedback',
        name='joint_state_feedback',
        parameters=[config],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([simulink_bridge, joint_state_feedback])
