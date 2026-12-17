"""Headless object-search stack + web dashboard (no Gazebo GUI or RViz).

Convenience launch for WSL/remote setups where the X/Wayland GUI is
unavailable: starts the search stack (headless Nav2 + camera + perception +
tb3_search) and then ``tb3_web`` (rosbridge, web_video_server and the static
dashboard).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    search_launch = os.path.join(
        get_package_share_directory('tb3_search'), 'launch', 'search.launch.py')
    web_launch = os.path.join(
        get_package_share_directory('tb3_web'), 'launch', 'web.launch.py')

    search_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(search_launch),
        launch_arguments={
            'gui': 'false',
            'rviz': 'false',
            'sim': LaunchConfiguration('sim'),
            'map': LaunchConfiguration('map'),
        }.items(),
    )

    web = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(web_launch),
        launch_arguments={
            'host': LaunchConfiguration('host'),
            'rosbridge_port': LaunchConfiguration('rosbridge_port'),
            'video_port': LaunchConfiguration('video_port'),
            'web_port': LaunchConfiguration('web_port'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim',
            default_value='true',
            description='Launch tb3_sim (false if the simulation is already running)',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(
                get_package_share_directory('tb3_slam'),
                'maps', 'tb3_world.yaml'),
            description='Saved SLAM map used by AMCL/Nav2',
        ),
        DeclareLaunchArgument(
            'host',
            default_value='127.0.0.1',
            description='Bind address for rosbridge, video and dashboard servers',
        ),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        DeclareLaunchArgument('video_port', default_value='8080'),
        DeclareLaunchArgument('web_port', default_value='8000'),
        search_stack,
        web,
    ])
