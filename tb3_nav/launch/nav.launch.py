"""Simulation + Nav2 for the TurtleBot3 Waffle Pi on the saved SLAM map.

Includes ``tb3_sim`` (without its RViz), localizes with AMCL against the saved
map from ``tb3_slam`` and brings up the Nav2 planners/controllers. Commands
leave Nav2 on ``/cmd_vel_nav`` and pass through ``cmd_vel_guard`` (in tb3_sim)
before reaching the robot, so the simulator and teleop safety gate stay in
charge of the wheels.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _require(package, install_hint):
    try:
        return get_package_share_directory(package)
    except PackageNotFoundError:
        raise RuntimeError(
            f"Package '{package}' is not installed.\n"
            f"Install it with:\n  {install_hint}"
        )


def generate_launch_description():
    nav_pkg = get_package_share_directory('tb3_nav')
    sim_pkg = _require(
        'tb3_sim',
        'colcon build --packages-select tb3_sim && source install/setup.bash',
    )
    slam_pkg = _require(
        'tb3_slam',
        'colcon build --packages-select tb3_slam && source install/setup.bash',
    )
    _require(
        'nav2_map_server',
        'sudo apt install ros-lyrical-nav2-bringup',
    )

    default_map = os.path.join(slam_pkg, 'maps', 'tb3_world.yaml')
    default_params = os.path.join(nav_pkg, 'config', 'nav2_params.yaml')
    rviz_config = os.path.join(nav_pkg, 'rviz', 'nav.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    sim_enabled = LaunchConfiguration('sim')
    gui = LaunchConfiguration('gui')
    camera = LaunchConfiguration('camera')
    rviz_enabled = LaunchConfiguration('rviz')
    autostart = LaunchConfiguration('autostart')

    sim_use = ParameterValue(use_sim_time, value_type=bool)

    set_qt = SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_rviz': 'false',
            'gui': gui,
            # Off by default: Nav2 only needs LiDAR + odom and the camera is
            # the most expensive sensor on software rendering. The web
            # dashboard enables it (camera:=true).
            'camera': camera,
        }.items(),
        condition=IfCondition(sim_enabled),
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            params_file,
            {'yaml_filename': map_yaml, 'use_sim_time': sim_use},
        ],
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[params_file, {'use_sim_time': sim_use}],
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': sim_use}],
    )

    # Output the controller on /cmd_vel_nav: cmd_vel_guard merges it with
    # teleop (/cmd_vel_raw) and applies the LiDAR obstacle gate.
    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': sim_use}],
        remappings=[('cmd_vel', 'cmd_vel_nav')],
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': sim_use}],
        remappings=[('cmd_vel', 'cmd_vel_nav')],
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[params_file, {'use_sim_time': sim_use}],
    )

    # Re-seed AMCL at the spawn pose when reset_on_key respawns the robot.
    reset_localization = Node(
        package='tb3_nav',
        executable='reset_localization',
        name='reset_localization',
        output='screen',
        parameters=[{'use_sim_time': sim_use}],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': sim_use,
            'autostart': ParameterValue(autostart, value_type=bool),
            'node_names': [
                'map_server',
                'amcl',
                'planner_server',
                'controller_server',
                'behavior_server',
                'bt_navigator',
            ],
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': sim_use}],
        condition=IfCondition(rviz_enabled),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'map', default_value=default_map,
            description='Map yaml to localize on and plan through',
        ),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Nav2 parameters for the Waffle Pi',
        ),
        DeclareLaunchArgument(
            'sim', default_value='true',
            description='Also launch tb3_sim (false to use an already-running sim)',
        ),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Gazebo GUI (when sim:=true; false for headless)',
        ),
        DeclareLaunchArgument(
            'camera', default_value='false',
            description='Bridge the Waffle Pi camera (enable for the web dashboard)',
        ),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start RViz with the Nav2 layout',
        ),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Automatically configure and activate Nav2 lifecycle nodes',
        ),
        set_qt,
        simulation,
        map_server,
        amcl,
        planner_server,
        controller_server,
        behavior_server,
        bt_navigator,
        reset_localization,
        lifecycle_manager,
        rviz,
    ])
