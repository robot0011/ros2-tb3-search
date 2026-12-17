"""rosbridge + web_video_server + static server for the TB3 web dashboard.

Binds to localhost by default. Pass ``host:=0.0.0.0`` to reach the dashboard
from another machine on a trusted LAN; rosbridge has no authentication.
"""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('tb3_web')
    pkg_prefix = get_package_prefix('tb3_web')
    web_dir = os.path.join(pkg_share, 'web')
    server_executable = os.path.join(pkg_prefix, 'lib', 'tb3_web', 'web_server')
    spectator_config = os.path.join(
        get_package_share_directory('tb3_sim'),
        'config',
        'ros_gz_bridge_spectator.yaml',
    )

    host = LaunchConfiguration('host')
    rosbridge_port = LaunchConfiguration('rosbridge_port')
    video_port = LaunchConfiguration('video_port')
    web_port = LaunchConfiguration('web_port')

    rosbridge = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[{
            'port': ParameterValue(rosbridge_port, value_type=int),
            'address': host,
        }],
    )

    rosapi = Node(
        package='rosapi',
        executable='rosapi_node',
        name='rosapi',
        output='screen',
    )

    video_server = Node(
        package='web_video_server',
        executable='web_video_server',
        name='web_video_server',
        output='screen',
        parameters=[{
            'port': ParameterValue(video_port, value_type=int),
            'address': host,
        }],
    )

    # The Gazebo spectator camera only renders while something subscribes to
    # its gz topic; keeping this bridge in tb3_web keeps headless Nav2/SLAM
    # runs free of the extra render cost.
    spectator_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='spectator_bridge',
        output='screen',
        parameters=[{'config_file': spectator_config}],
    )

    # Lets the dashboard move the spectator camera model with
    # ros_gz_interfaces/srv/SetEntityPose (the camera child follows the model).
    spectator_pose_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='spectator_pose_bridge',
        output='screen',
        arguments=[
            '/world/tb3_world/set_pose@ros_gz_interfaces/srv/SetEntityPose',
        ],
    )

    dashboard = ExecuteProcess(
        cmd=[
            server_executable,
            '--directory', web_dir,
            '--host', host,
            '--port', web_port,
        ],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'host',
            default_value='127.0.0.1',
            description='Bind address for rosbridge, video and dashboard servers',
        ),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        DeclareLaunchArgument('video_port', default_value='8080'),
        DeclareLaunchArgument('web_port', default_value='8000'),
        rosbridge,
        rosapi,
        video_server,
        spectator_bridge,
        spectator_pose_bridge,
        dashboard,
    ])
