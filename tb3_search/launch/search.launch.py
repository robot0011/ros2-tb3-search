"""Simulation + Nav2 + perception + search mission manager (headless-friendly).

This launch is the full object-search stack:
  * tb3_sim (Gazebo + Waffle Pi + camera bridge; optional GUI)
  * tb3_nav (AMCL on the saved map + Nav2)
  * tb3_perception (OpenCV colour/shape detector on /camera/image_raw)
  * tb3_search (natural-language search mission manager on /search_command)

The web dashboard (tb3_web) can be layered on top with ``web_nav.launch.py``.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav_launch = os.path.join(
        get_package_share_directory('tb3_nav'), 'launch', 'nav.launch.py')
    rooms_file = os.path.join(
        get_package_share_directory('tb3_search'), 'config', 'rooms.yaml')
    nav_params = os.path.join(
        get_package_share_directory('tb3_nav'), 'config', 'nav2_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim = ParameterValue(use_sim_time, value_type=bool)

    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_launch),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
            # Perception needs the camera stream.
            'camera': 'true',
            'sim': LaunchConfiguration('sim'),
            'map': LaunchConfiguration('map'),
            'params_file': nav_params,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    perception = Node(
        package='tb3_perception',
        executable='color_detector',
        name='tb3_perception',
        output='screen',
        parameters=[{'use_sim_time': use_sim}],
    )

    search = Node(
        package='tb3_search',
        executable='search_node',
        name='tb3_search',
        output='screen',
        parameters=[rooms_file, {'use_sim_time': use_sim}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'sim', default_value='true',
            description='Launch tb3_sim (false if already running)'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(
                get_package_share_directory('tb3_slam'), 'maps', 'tb3_world.yaml'),
            description='Saved SLAM map used by AMCL/Nav2'),
        nav,
        perception,
        search,
    ])
