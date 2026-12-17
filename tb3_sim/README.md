# tb3_sim

Gazebo Sim bringup for the official **TurtleBot3 Waffle Pi** model in the
five-room search world, with in-GUI teleop, `r`-key respawn, a C++ safety gate
(`cmd_vel_guard`) and IMU-assisted odometry (`odom_fusion`). No custom
URDF/SDF for the robot: it uses the stock `turtlebot3_gazebo` Waffle Pi
`model.sdf` and URDF.

## Files

- `launch/sim.launch.py` — gz sim + world, spawns the Waffle Pi at the
  main-room origin, `robot_state_publisher`, `ros_gz_bridge` (plus optional
  camera bridge), `reset_on_key`, `cmd_vel_guard`, `odom_fusion`, RViz
- `worlds/tb3_world.world` — five-room world (see below), three target
  boxes, local sun/ground plane (offline, no shadows), Gazebo
  `Teleop` + `KeyPublisher` GUI plugins and the optional `spectator_camera`
- `config/ros_gz_bridge.yaml` — `/clock`, teleop `/cmd_vel_raw`, `/cmd_vel`,
  `/odom_wheel`, `/joint_states`, `/scan`, `/imu`, `/keyboard/keypress` and
  the blocking Gazebo remove/create services
- `config/ros_gz_bridge_camera.yaml` — optional `/camera/image_raw` +
  `/camera/camera_info` (only when `camera:=true`)
- `src/cmd_vel_guard.cpp` — multiplexes teleop and Nav2 with a front-LiDAR
  obstacle gate
- `src/odom_fusion.cpp` — integrates wheel twist along IMU heading to publish
  drift-resistant `/odom` and `odom -> base_footprint` TF
- `src/reset_on_key.cpp` — respawns the robot on `r` / `/reset_robot`
- `rviz/sim.rviz` — LiDAR + robot model view

## Five-room office world

```text
        meeting (-3.75, 2.9)                   manager (3.9, 2.75)
   +---------------------+                 +-------------------+
   |   x [-5.4, -2.1]    |                 |  x [2.4, 5.4]     |
   |   y [ 1.6,  4.2]    |                 |  y [1.9, 4.2]     |
   +-------[door]--------+                 +------[door]-------+
                 \                             /
                  \     main open-plan       /
                   +-------------------------+
                   |   around origin 0, 0    |
                   +-------------------------+
                 /                             \
   +-------[door]--------+                 +------[door]-------+
   |   x [-5.4, -2.5]    |                 |  x [1.7, 5.4]     |
   |   y [-4.2, -1.8]    |                 |  y [-4.2, -1.7]   |
   +---------------------+                 +-------------------+
        pantry (-3.95, -2.6)                  storage (3.55, -2.95)
```

Outer office shell `x ∈ [-5.4, 5.4]`, `y ∈ [-4.2, 4.2]` (10.8 × 8.4 m).
The central open-plan **main** room (around the origin) is much larger than
the four differently sized corner rooms:

| Room | Bounds (x, y) | Size | Door |
|---|---|---|---|
| meeting (NW) | `[-5.4, -2.1] × [1.6, 4.2]` | 3.3 × 2.6 m | south, 1.1 m |
| manager (NE) | `[2.4, 5.4] × [1.9, 4.2]` | 3.0 × 2.3 m | south, 1.1 m |
| storage (SE) | `[1.7, 5.4] × [-4.2, -1.7]` | 3.7 × 2.5 m | north, 1.1 m |
| pantry (SW) | `[-5.4, -2.5] × [-4.2, -1.8]` | 2.9 × 2.4 m | north, 1.1 m |

Every room connects to the main room through a 1.1 m wide doorway. The robot
spawns at `(0, 0)` facing +x.

Three static target boxes are searched by id (`tb3_search/config/rooms.yaml`)
and identified by colour + box silhouette:

| Target | Box | Room | Position (x, y) |
|---|---|---|---|
| Box A | red box | main | `(-1.9, 1.3)` |
| Box B | blue box | manager | `(3.05, 3.55)` |
| Box C | green box | pantry | `(-3.25, -3.55)` |

All boxes are 0.5 × 0.5 × 0.35 m (wider than tall, classed as `box`).
`tb3_perception` still supports cylinder silhouettes for future props, but the
world only contains the three search targets.

Wall height is 0.8 m, so the 2D LiDAR sees all walls and doorways. World name
is `tb3_world` (matching the bridge service names for remove/create).

## Launch

```bash
ros2 launch tb3_sim sim.launch.py
ros2 launch tb3_sim sim.launch.py gui:=false use_rviz:=false   # headless
ros2 launch tb3_sim sim.launch.py camera:=false                # no camera bridge
ros2 launch tb3_sim sim.launch.py gpu:=false                   # force software GL
```

Launch arguments: `use_sim_time`, `use_rviz`, `gui`, `camera`, `gpu` (force
Mesa `d3d12` on WSL2, default true there), `x_pose`, `y_pose`.

## Teleop and reset

Use the Gazebo Teleop pad (limits 0.26 m/s, 1.8 rad/s) or:

```bash
ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
ros2 service call /reset_robot std_srvs/srv/Trigger "{}"
```

Always publish motion commands to `/cmd_vel_raw` (teleop) so
`cmd_vel_guard` can gate them. Nav2 and `tb3_search` publish to
`/cmd_vel_nav`; the guard muxes both sources into `/cmd_vel`.

## cmd_vel_guard

The stock DiffDrive plugin controls wheel velocity. Pushing forward against
a wall spins the wheels in place and corrupts odometry, so `cmd_vel_guard`
republishes the active command at 20 Hz but drops forward motion when `/scan`
sees an obstacle closer than `stop_distance` (0.30 m) within
±`front_half_angle` (0.6 rad / ±34°), clearing again above `clear_distance`
(0.42 m). Reverse and turning always pass.

Two sources: teleop on `/cmd_vel_raw` (latched until Nav2 takes over) and
Nav2 / search spin commands on `/cmd_vel_nav` (active while messages arrive
within `nav_timeout` 0.5 s; afterwards the guard outputs zero instead of
replaying old teleop). `/robot_reset` clears both latched commands.

## `odom_fusion`

Wheel odometry on the stock model under-reports heading during a spin and
keeps coasting after a stop, which smears SLAM. `odom_fusion` subscribes to
`/odom_wheel` + `/imu`, integrates wheel linear velocity along the IMU
heading, takes yaw rate from the IMU, publishes `/odom` and owns the
`odom -> base_footprint` TF (the gz `/tf` bridge is disabled).
`reset_on_key` publishes `/robot_reset`; `odom_fusion` re-seeds at the spawn
pose and discards pre-reset wheel samples.

## Spectator camera

`tb3_world.world` includes `spectator_camera` at `(0, -9.15, 8.52)` with
pitch 0.75, yaw π/2, 1280×720 @ 10 Hz, `always_on=false` (only renders while
`/spectator/image_raw` has a subscriber). `tb3_web` bridges it for the
dashboard's Gazebo panel and exposes `/world/tb3_world/set_pose` so the
dashboard's orbit/pan/zoom controls can move it.

## Notes

- Camera bridge is optional (`camera:=true` by default in `sim.launch.py`,
  forced off by SLAM/headless targets). On GPU-less rendering the 640×480 @
  30 Hz stream is the most expensive sensor.
- The bridge keeps plain `geometry_msgs/msg/Twist` for `/cmd_vel` (stock
  TurtleBot3 bridge uses `TwistStamped`) so teleop, Nav2 and the dashboard
  share one command path.
- On WSL2 `/dev/dxg` exists; `sim.launch.py` sets
  `MESA_LOADER_DRIVER_OVERRIDE=d3d12` + `GALLIUM_DRIVER=d3d12` when
  `gpu:=true` to use the real GPU instead of `llvmpipe`.
