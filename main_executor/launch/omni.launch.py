import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('main_executor')
    default_params_file = os.path.join(pkg_share, 'config', 'params.yaml')
    can_up_script = os.path.join(pkg_share, 'scripts', 'can_up.sh')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Path to ROS 2 parameters YAML file',
    )
    can_iface_arg = DeclareLaunchArgument(
        'can_iface',
        default_value='can0',
        description='SocketCAN interface name',
    )
    can_bitrate_arg = DeclareLaunchArgument(
        'can_bitrate',
        default_value='1000000',
        description='CAN bitrate [bps]',
    )

    params_file = LaunchConfiguration('params_file')
    can_iface = LaunchConfiguration('can_iface')
    can_bitrate = LaunchConfiguration('can_bitrate')

    # 1. まず SocketCAN を 1Mbps で立ち上げる
    can_up_proc = ExecuteProcess(
        cmd=['bash', can_up_script, 'up', can_iface, can_bitrate],
        output='screen',
    )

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

    # 2. can_up.sh 完了後に main_executor を起動（ソケット接続失敗を防止）
    start_main_after_can = RegisterEventHandler(
        OnProcessExit(
            target_action=can_up_proc,
            on_exit=[main_executor_node],
        )
    )

    return LaunchDescription([
        params_file_arg,
        can_iface_arg,
        can_bitrate_arg,
        can_up_proc,
        joy_node,
        teleop_node,
        start_main_after_can,
    ])
