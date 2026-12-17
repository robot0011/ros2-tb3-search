# ros2-tb3-search

Box search with a **TurtleBot3 Waffle Pi** in a five-room Gazebo Sim world
on ROS 2 (Lyrical).

One robot maps the rooms once with SLAM, then localizes on the saved map and
searches them on demand: you pick **Box A**, **Box B** or **Box C** with a
button in the web dashboard (or run `search_cli box_a`); the mission manager
drives room to room with Nav2, spins 360° at each room viewpoint, runs
lightweight OpenCV colour/shape perception on the Waffle Pi camera, remembers
every object it saw, and stops when it finds the requested box — or reports
that it is not in any room.

This is a separate repository from the
[`ros2-tb3`](https://github.com/robot0011/ros2-tb3) foundation project; the
simulation bridge, SLAM/Nav2 tuning and dashboard shell are adapted from it
and made self-contained here.

## Packages

| Package | What it does |
|---|---|
| `tb3_sim` | Five-room Gazebo world, stock Waffle Pi `model.sdf`/URDF, `cmd_vel_guard`, `odom_fusion`, `r`-key respawn, ros_gz bridges |
| `tb3_slam` | `slam_toolbox` (online async), tuned params, saved map `maps/tb3_world.{yaml,pgm}` |
| `tb3_nav` | Nav2 bringup: AMCL on saved map, NavFn A*, Regulated Pure Pursuit, `send_goal` and AMCL reset helpers |
| `tb3_perception` | C++ OpenCV colour/blob + shape detector on `/camera/image_raw` → JSON `/perception/detections` + annotated stream |
| `tb3_search` | C++ mission manager + target catalog (Box A/B/C), `/search_command` → `/search_status`, `search_cli` |
| `tb3_web` | rosbridge, web_video_server, C++ static server and the React dashboard (`web/`) |

All custom nodes and helpers are C++17; `launch/` files are Python and the
dashboard is React/Vite. External Python packages (`slam_toolbox`,
`nav2_*`, `rosbridge_server`, `web_video_server`) stay system dependencies.

## Architecture

```text
Browser dashboard (web/)
   |  /search_command (std_msgs/String JSON)       /search_status, /perception/detections
   v                                                       ^
tb3_search (C++ state machine + semantic memory)           |
   |  NavigateToPose action  /cmd_vel_nav (360 spin)       |
   v                                                       |
Nav2 (AMCL + NavFn + RPP) -> /cmd_vel_nav -> cmd_vel_guard -> /cmd_vel -> Gazebo DiffDrive
                                                   ^
                             teleop /cmd_vel_raw --+

tb3_perception (C++ OpenCV) <-- /camera/image_raw (Waffle Pi camera)
   +--> /perception/detections (JSON) --> tb3_search (match + memory)
   +--> /perception/annotated (boxes) --> web_video_server -> dashboard
```

### World

A 10.8 × 8.4 m office shell (x ∈ [-5.4, 5.4], y ∈ [-4.2, 4.2]) with a large
open-plan central main room around the origin and four differently sized
corner rooms — meeting (NW), manager (NE), storage (SE), pantry (SW) — each
connected to main through a 1.1 m doorway. Three static target boxes
(0.5 × 0.5 × 0.35 m, low and wide so OpenCV classifies them as `box`):

| Target | Colour | Room | Position (x, y) |
|---|---|---|---|
| Box A | red | main | `(-1.9, 1.3)` |
| Box B | blue | manager | `(3.05, 3.55)` |
| Box C | green | pantry | `(-3.25, -3.55)` |

The Waffle Pi spawns at the origin facing +x. See
[`tb3_sim/README.md`](tb3_sim/README.md) for the layout and object table.

## Workspace note

The package names (`tb3_sim`, `tb3_slam`, ...) intentionally mirror
`ros2-tb3`, so **do not put both repositories in the same colcon workspace**
(duplicate package names). Keep this project in its own workspace:

```text
~/ros2_ws_search/src/ros2-tb3-search/
```

## Install

```bash
sudo apt install ros-lyrical-turtlebot3-gazebo ros-lyrical-slam-toolbox \
  ros-lyrical-nav2-bringup ros-lyrical-nav2-map-server \
  ros-lyrical-rosbridge-suite ros-lyrical-web-video-server \
  ros-lyrical-cv-bridge libopencv-dev nlohmann-json3-dev
```

## Build

From `~/ros2_ws_search` (a workspace containing this repo under `src/`):

```bash
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install \
  --packages-select tb3_sim tb3_slam tb3_nav tb3_perception tb3_search tb3_web
source install/setup.bash
```

`web/dist` is committed, so npm is only needed if you edit the dashboard.
`make build` wraps the command above.

## Run the demo

### Full search stack + dashboard (headless, recommended on WSL)

```bash
make web       # headless sim + Nav2 + perception + tb3_search + tb3_web
```

Open <http://localhost:8000>, click **Box A**, **Box B** or **Box C** (or
**Stop search** to cancel). The Object Search panel shows button targets,
live mission state from `/search_status`, visited rooms, the confirmed
finding with confidence/bearing, the annotated perception stream and the
semantic memory table; the dashboard also shows the map, raw camera and
Gazebo arena view.

### Search stack with Gazebo GUI / RViz

```bash
make search    # sim + Nav2 + perception + tb3_search (GUI + RViz)
make find TEXT=box_c                     # CLI client in another terminal
```

Or without GUI/RViz: `ros2 launch tb3_search search.launch.py gui:=false
rviz:=false` and `ros2 run tb3_search search_cli box_a`.

### Components

```bash
make sim           # simulation + RViz
make slam          # simulation + slam_toolbox + RViz
make nav           # simulation + Nav2 + RViz
make web-bridge    # only rosbridge/video/dashboard against a running stack
```

### Targets

The mission manager listens for structured JSON on `/search_command`:

| Command | Meaning |
|---|---|
| `{"action":"search","target":"box_a"}` | find the red box (main room) |
| `{"action":"search","target":"box_b"}` | find the blue box (manager room) |
| `{"action":"search","target":"box_c"}` | find the green box (pantry room) |
| `{"action":"stop"}` | cancel mission |

Raw target ids (`box_a`, `Box A`, `a`) and `stop` are accepted too. Every
mission eventually ends in a deterministic terminal state (`found`,
`not_found`, `canceled`, `error`), shown in the dashboard and returned as a
CLI exit code. See [`tb3_search/README.md`](tb3_search/README.md) for the
state machine, status schema and parameters. An LLM bridge can later
translate free-form text into these same JSON commands without touching the
mission logic.

## Makefile shortcuts

```bash
make help          # list targets
make build         # colcon build --symlink-install for the six packages
make sim           # Gazebo + RViz
make slam          # simulation + slam_toolbox + RViz
make nav           # simulation + Nav2 + RViz
make search        # simulation + Nav2 + perception + search (full stack)
make web           # headless full stack + web dashboard (http://localhost:8000)
make web-bridge    # only rosbridge + web_video_server + dashboard
make web-build     # rebuild web/dist with npm after editing web/
make find TEXT=box_a
make goal GOAL_X=0 GOAL_Y=0           # manual Nav2 goal
make map           # save live /map to tb3_slam/maps/tb3_world
make reset         # call /reset_robot
make test          # colcon test on the custom packages
make clean         # remove build/install dirs for the six packages
```

## Verification

End-to-end run on ROS 2 Lyrical with Gazebo Sim headless (`web_nav.launch.py`):

- **Map** — the SLAM mapping tour drove all five viewpoints through the 1.1 m
  doorways and saved `tb3_slam/maps/tb3_world.{yaml,pgm}` (216 × 168 cells,
  0.05 m/cell, 10.8 × 8.4 m, origin `[-5.434, -4.251, 0]`); the saved map
  shows the office shell, all four corner rooms and every doorway.
- **Perception** — `/perception/detections` and `/perception/annotated`
  identify the coloured boxes by colour + silhouette; border/occlusion slivers
  are rejected. A full five-room scan recorded all three boxes (red/blue/green,
  confidence 1.0) with no false detections.
- **Box searches** — `search_cli box_a` found **Box A** (red box) in `main`
  (exit 0); `box_b` scanned `main` and `meeting` then found **Box B** (blue
  box) in `manager` (exit 0); `box_c` visited all five rooms and found
  **Box C** (green box) in `pantry` (exit 0). Semantic memory kept every
  detected box with its room, confidence 1.0, bearing and robot pose.
- **Invalid / stop / reset** — `search_cli box_z` returned `error` with exit
  code 2; `search_cli stop` during an active mission ended both the mission
  and stop CLIs in `canceled` (exit 3); `/reset_robot` re-seeded the robot and
  AMCL at the origin, after which `search_cli box_b` found Box B in `manager`
  (exit 0).
- **Web** — the dashboard at `http://localhost:8000` served the rebuilt React
  app with the button-driven Object Search panel (Box A/B/C target buttons,
  Stop search, mission state, visited rooms, confirmed finding, semantic
  memory table and annotated stream). A rosbridge round-trip confirmed
  `{"action":"search","target":"box_a|box_b|box_c"}` each ended in `found` in
  the right room, `{"action":"stop"}` ended in `canceled`, and an unknown
  target id ended in `error`; the status payload included the three-target
  catalog. `web_video_server` served JPEG snapshots from `/camera/image_raw`,
  `/perception/annotated` and `/spectator/image_raw`, and the spectator
  camera framed the whole office layout.

## Next ideas

- Optional LLM front-end (web or a small bridge node) that converts free-form
  text to the existing structured target JSON (`{"action":"search",
  "target":"box_a"}`); the deterministic C++ mission logic remains untouched
  and rule/target handling stays the fallback.
- Multiple viewpoints per room for large/cluttered layouts, and frontier
  exploration (`tb3_autonomy`) to build the map without a guided tour.
- Lightweight YOLO/ONNX model alongside the colour/label detector.
- Record room snapshots when an object is found, and persistent semantic map
  across missions.

## License

MIT — see [LICENSE](LICENSE). The TurtleBot3 description, meshes and model
SDF remain under their own licenses in `turtlebot3_gazebo`
(ROBOTIS / Apache-2.0).
