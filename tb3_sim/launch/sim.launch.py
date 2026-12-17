"""Gazebo Sim + official TurtleBot3 Waffle Pi model + teleop + safety guard.

Uses the stock ``turtlebot3_gazebo`` model.sdf and description (no custom
URDF). Our ``tb3_world.world`` is a five-room office search arena (large
open-plan main room surrounded by meeting/manager/storage/pantry rooms with
1.1 m doorways and three target boxes) with
the Gazebo Teleop / KeyPublisher GUI plugins, and we bring our own ros_gz
bridge so teleop traffic goes through ``cmd_vel_guard``.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

MODEL = 'waffle_pi'
WORLD_NAME = 'tb3_world'


def _require(package, install_hint):
    try:
        return get_package_share_directory(package)
    except PackageNotFoundError:
        raise RuntimeError(
            f"Package '{package}' is not installed.\n"
            f"Install it with:\n  {install_hint}"
        )


def generate_launch_description():
    pkg = get_package_share_directory('tb3_sim')
    ros_gz_sim_pkg = _require(
        'ros_gz_sim',
        'sudo apt update && sudo apt install ros-lyrical-ros-gz',
    )
    tb3_share = _require(
        'turtlebot3_gazebo',
        'sudo apt update && sudo apt install ros-lyrical-turtlebot3-gazebo',
    )

    world = os.path.join(pkg, 'worlds', f'{WORLD_NAME}.world')
    bridge_config = os.path.join(pkg, 'config', 'ros_gz_bridge.yaml')
    camera_bridge_config = os.path.join(pkg, 'config', 'ros_gz_bridge_camera.yaml')
    rviz_config = os.path.join(pkg, 'rviz', 'sim.rviz')
    model_sdf = os.path.join(tb3_share, 'models', f'turtlebot3_{MODEL}', 'model.sdf')
    urdf_path = os.path.join(tb3_share, 'urdf', f'turtlebot3_{MODEL}.urdf')

    with open(urdf_path, 'r') as infp:
        robot_description = infp.read()

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    gui = LaunchConfiguration('gui')
    camera = LaunchConfiguration('camera')
    gpu = LaunchConfiguration('gpu')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

    # WSLg: software rendering is often more reliable for RViz/Gazebo
    set_qt = SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb')
    # Lets gz resolve model://turtlebot3_common/... meshes used by model.sdf.
    set_resources = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3_share, 'models'))

    # WSL2 exposes the Windows GPU through /dev/dxg, but Mesa does not select
    # its d3d12 driver on its own: GL reports "llvmpipe" and every pixel is
    # rasterized on the CPU. Forcing it here (only where /dev/dxg exists, i.e.
    # WSL2) gives real GPU rendering for Gazebo and RViz. If the driver cannot
    # start, Mesa silently falls back to llvmpipe, so this is safe to default on.
    wsl_gpu = os.path.exists('/dev/dxg')
    gpu_env = []
    if wsl_gpu:
        gpu_env = [
            SetEnvironmentVariable(
                'MESA_LOADER_DRIVER_OVERRIDE', 'd3d12', condition=IfCondition(gpu),
            ),
            SetEnvironmentVariable(
                'GALLIUM_DRIVER', 'd3d12', condition=IfCondition(gpu),
            ),
        ]

    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items(),
        condition=IfCondition(gui),
    )
    gz_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -s ', world]}.items(),
        condition=UnlessCondition(gui),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', MODEL,
            '-file', model_sdf,
            '-x', x_pose,
            '-y', y_pose,
            '-z', '0.01',
        ],
        output='screen',
    )

    # Topics and services (including the Gazebo remove/create services used by
    # reset_on_key) are all declared in config/ros_gz_bridge.yaml.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': use_sim_time}],
        output='screen',
    )

    # The camera sensor costs more than everything else on software rendering,
    # so it is only bridged when asked for (camera:=true while developing the
    # web dashboard; off keeps SLAM/teleop sessions light).
    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': camera_bridge_config, 'use_sim_time': use_sim_time}],
        condition=IfCondition(camera),
        output='screen',
    )

    reset_on_key = Node(
        package='tb3_sim',
        executable='reset_on_key',
        parameters=[{
            'model_name': MODEL,
            'world': WORLD_NAME,
            'sdf_file': model_sdf,
            'spawn_x': ParameterValue(x_pose, value_type=float),
            'spawn_y': ParameterValue(y_pose, value_type=float),
            'spawn_z': 0.01,
        }],
        output='screen',
    )

    # Safety gate: teleop -> /cmd_vel_raw -> cmd_vel_guard -> /cmd_vel -> Gazebo.
    # It stops forward motion before an obstacle so the wheels do not spin
    # against a wall (which makes wheel odometry and therefore SLAM drift).
    cmd_vel_guard = Node(
        package='tb3_sim',
        executable='cmd_vel_guard',
        parameters=[{
            'use_sim_time': use_sim_time,
            'stop_distance': 0.30,
            'clear_distance': 0.42,
            'front_half_angle': 0.6,
        }],
        output='screen',
    )

    # Wheel odometry misses the body's angular coast after a stop command,
    # which makes SLAM smear the map when the robot spins. Fuse the IMU heading
    # into /odom and re-publish odom -> base_footprint from this node (the gz
    # /tf bridge is disabled in the bridge config).
    odom_fusion = Node(
        package='tb3_sim',
        executable='odom_fusion',
        parameters=[{
            'use_sim_time': use_sim_time,
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'spawn_x': ParameterValue(x_pose, value_type=float),
            'spawn_y': ParameterValue(y_pose, value_type=float),
            'spawn_yaw': 0.0,
        }],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    # Give gz server / robot_state_publisher a moment before spawning.
    spawn_delayed = TimerAction(period=3.0, actions=[spawn])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument(
            'camera',
            default_value='true',
            description='Bridge the Waffle Pi camera (expensive without a GPU)',
        ),
        DeclareLaunchArgument(
            'gpu',
            default_value='true' if wsl_gpu else 'false',
            description='On WSL2, force Mesa d3d12 so Gazebo/RViz use the real GPU',
        ),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        set_qt,
        set_resources,
        *gpu_env,
        gz_gui,
        gz_headless,
        robot_state_publisher,
        spawn_delayed,
        bridge,
        camera_bridge,
        reset_on_key,
        cmd_vel_guard,
        odom_fusion,
        rviz,
    ])
