import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params_file = os.path.join(
        get_package_share_directory('main_executor'),
        'config',
        'params.yaml',
    )

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Path to ROS 2 parameters YAML file',
    )

    params_file = LaunchConfiguration('params_file')

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[params_file],
        output='screen',
    )

    teleop_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        parameters=[params_file],
        output='screen',
    )

    main_executor_node = Node(
        package='main_executor',
        executable='main_executor',
        parameters=[params_file],
        output='screen',
    )

    return LaunchDescription([
        params_file_arg,
        joy_node,
        teleop_node,
        main_executor_node,
    ])
