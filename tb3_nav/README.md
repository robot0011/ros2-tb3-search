# tb3_nav

Nav2 bringup and parameters for the TurtleBot3 Waffle Pi in the five-room
world. Localizes with AMCL on the saved SLAM map, plans with NavFn (A*) and
drives with Regulated Pure Pursuit.

## Launch

```bash
ros2 launch tb3_nav nav.launch.py
ros2 launch tb3_nav nav.launch.py gui:=false rviz:=false       # headless
ros2 launch tb3_nav nav.launch.py camera:=true                 # bridge camera
```

Arguments: `use_sim_time`, `map` (default
`tb3_slam/maps/tb3_world.yaml`), `params_file`, `sim` (also launch `tb3_sim`),
`gui`, `camera`, `rviz`, `autostart`.

Nodes: `map_server`, `amcl`, `planner_server`, `controller_server`,
`behavior_server`, `bt_navigator`, `reset_localization` and a lifecycle
manager that activates them in order.

## TF and command flow

```text
map --AMCL--> odom --odom_fusion--> base_footprint --> base_link --> base_scan
```

- `controller_server` and `behavior_server` publish plain
  `geometry_msgs/msg/Twist` on `/cmd_vel_nav` (`enable_stamped_cmd_vel:
  false`).
- `tb3_sim`'s `cmd_vel_guard` muxes `/cmd_vel_nav` with teleop
  `/cmd_vel_raw`, applies the front-LiDAR obstacle gate and publishes
  `/cmd_vel` to the DiffDrive plugin. `tb3_search` publishes its in-place
  scan rotation on the same `/cmd_vel_nav` while Nav2 is idle.
- `/robot_reset` (from `r` or `/reset_robot`) re-seeds AMCL at the spawn pose
  `(0, 0, 0)` via `/initialpose`, so pressing `r` with Nav2 running keeps
  map localization in sync.

## Key parameters (`config/nav2_params.yaml`)

- AMCL starts at `(0, 0, 0)` on `map` with the LiDAR scan (`laser_max_range`
  3.5 m, likelihood field, 500–2000 particles).
- Robot radius 0.22 m; local costmap 3 × 3 m, rolling window on `odom`.
- Costmap inflation radius **0.42 m** with scaling factor 4.0: the doorways
  are 1.1 m wide, so this leaves a zero-cost channel through each door for
  the 0.22 m robot.
- NavFn planner with A*; Regulated Pure Pursuit `max_linear_vel 0.22 m/s`,
  `rotate_to_heading_angular_vel 0.8 rad/s`, collision detection enabled.
- `behavior_server` spin/backup/wait recoveries available.

## Send goals manually

```bash
ros2 run tb3_nav send_goal -3.75 2.9 1.5708     # meeting room viewpoint
ros2 run tb3_nav send_goal 3.9 2.75 1.5708      # manager office viewpoint
ros2 run tb3_nav send_goal 3.55 -2.95 -1.5708   # storage room viewpoint
ros2 run tb3_nav send_goal 0.0 0.0 0.0          # main room origin
# or raw action:
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}" --feedback
```

`send_goal` prints feedback and exits non-zero on abort/cancel. The web
dashboard sends the same `NavigateToPose` goals on map clicks.
