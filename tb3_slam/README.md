# tb3_slam

2D LiDAR SLAM for the five-room TurtleBot3 Waffle Pi world using
`slam_toolbox` (online async). Builds an occupancy grid from `/scan` and
publishes `map -> odom`.

Frames: `map -> odom -> base_footprint -> base_link -> base_scan` and
`base_link -> camera_rgb_frame`. `tb3_sim`'s `odom_fusion` supplies
`odom -> base_footprint` (wheel twist integrated along IMU heading) so
in-place spins do not smear the map; `slam_toolbox` supplies `map -> odom`.

## Files

- `launch/slam.launch.py` — includes `tb3_sim` with `camera:=false`, then
  `slam_toolbox` (online async) and an optional SLAM RViz layout
- `config/mapper_params_online_async.yaml` — tuned for the world and the
  LDS-01 range (0.12–3.5 m); `check_min_dist_and_heading_precisely: true` so
  spins add map nodes
- `rviz/slam.rviz` — fixed frame `map`, Map, LaserScan, RobotModel
- `maps/tb3_world.yaml` + `maps/tb3_world.pgm` — saved map used by AMCL/Nav2

## Saved map

Recorded by driving the Waffle Pi through all five room viewpoints
(`(0,0)`, `(-3.75,2.9)`, `(3.9,2.75)`, `(3.55,-2.95)`, `(-3.95,-2.6)`) along
the clear centre lines through the 1.1 m doorways, spinning 360° at each
room centre so every wall and prop is seen, then returning to the origin.

The saved map is 216 × 169 cells at 0.05 m/cell (10.8 × 8.45 m), origin
`[-5.471, -4.214, 0]`: all five rooms, the 1.1 m doorways and the coloured
props are visible, with straight walls.

## Launch

```bash
ros2 launch tb3_slam slam.launch.py
ros2 launch tb3_slam slam.launch.py gui:=false rviz:=false
```

Arguments: `use_sim_time`, `rviz` (default true), `slam_params_file`.

The included simulation runs with `camera:=false`: SLAM never uses the camera
and it is the most expensive sensor without GPU acceleration.

## Save a map

With SLAM running:

```bash
make map
# or:
ros2 run nav2_map_server map_saver_cli -f src/ros2-tb3-search/tb3_slam/maps/tb3_world -t /map
```

To serve the committed map standalone:

```bash
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:$HOME/ros2_ws_search/install/tb3_slam/share/tb3_slam/maps/tb3_world.yaml
```

## Known behaviour

- `/scan` runs at 10 Hz with 250 Hz physics, camera bridge off and GPU
  rendering (or ~8 Hz on software `llvmpipe`); SLAM handles either.
- `cmd_vel_guard` stops forward motion into walls so wheel odometry does not
  run away; `odom_fusion` integrates wheel speed along the IMU heading.
- During mapping, teleop goes to `/cmd_vel_raw`; the guard muxes it to
  `/cmd_vel`.
