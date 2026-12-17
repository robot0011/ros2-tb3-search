"""Simulation + 2D LiDAR SLAM (slam_toolbox online async) + RViz.

Starts the TurtleBot3 sim from ``tb3_sim`` (without its own RViz), then runs
slam_toolbox on top and a SLAM-focused RViz layout.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _require(package, install_hint):
    try:
        return get_package_share_directory(package)
    except PackageNotFoundError:
        raise RuntimeError(
            f"Package '{package}' is not installed.\n"
            f"Install it with:\n  {install_hint}"
        )


def generate_launch_description():
    slam_pkg = _require(
        'slam_toolbox',
        'sudo apt update && sudo apt install ros-lyrical-slam-toolbox',
    )
    sim_pkg = _require(
        'tb3_sim',
        'colcon build --packages-select tb3_sim && source install/setup.bash',
    )

    pkg = get_package_share_directory('tb3_slam')
    params_file = os.path.join(pkg, 'config', 'mapper_params_online_async.yaml')
    rviz_config = os.path.join(pkg, 'rviz', 'slam.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    # Named 'rviz' (not 'use_rviz'): the included sim launch also has a
    # 'use_rviz' argument, and launch include arguments leak into the global
    # context, which would otherwise hide this RViz too.
    rviz_enabled = LaunchConfiguration('rviz')
    slam_params_file = LaunchConfiguration('slam_params_file')

    # WSLg: software rendering is often more reliable for RViz/Gazebo
    set_qt = SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_rviz': 'false',
            # SLAM never consumes the camera and rendering it costs more than
            # the rest of the simulation on a GPU-less (software) setup.
            'camera': 'false',
        }.items(),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz_enabled),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('slam_params_file', default_value=params_file),
        set_qt,
        simulation,
        slam,
        rviz,
    ])
