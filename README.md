# ros2-tb3-search

Natural-language object search with a **TurtleBot3 Waffle Pi** in a five-room
Gazebo Sim world on ROS 2 (Lyrical).

One robot maps the rooms once with SLAM, then localizes on the saved map and
searches them on request: you chat with it in the web dashboard, e.g. *"cari
kotak merah"* (Indonesian) or *"find blue cylinder"* (English); the mission
manager
drives room to room with Nav2, spins 360° at each room viewpoint, runs
lightweight OpenCV colour/shape perception on the Waffle Pi camera, remembers
every object it saw, and stops when it finds the requested one — or reports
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
| `tb3_search` | C++ mission manager + offline natural-language parser, `/search_command` → `/search_status`, `search_cli` |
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
connected to main through a 1.1 m doorway. 14 static coloured props: low wide
boxes (0.5 × 0.5 × 0.35 m) and tall narrow cylinders (0.34 m diameter ×
0.65 m), in red, green, blue, yellow and orange. The Waffle Pi spawns at the
origin facing +x. See [`tb3_sim/README.md`](tb3_sim/README.md) for the layout
and object table.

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

Open <http://localhost:8000> and chat with the search assistant — type a
request (or click a quick ask), e.g. `cari kotak merah`,
`cari silinder biru`, `find green cylinder`, or `stop`. The conversation
log shows your message and live replies from `/search_status` while the
dashboard shows the map, raw camera, annotated perception stream, Gazebo
arena view, live mission state, visited rooms, confirmed finding and the
semantic memory table.

### Search stack with Gazebo GUI / RViz

```bash
make search    # sim + Nav2 + perception + tb3_search (GUI + RViz)
make find TEXT="cari silinder hijau"     # CLI client in another terminal
```

Or without GUI/RViz: `ros2 launch tb3_search search.launch.py gui:=false
rviz:=false` and `ros2 run tb3_search search_cli cari kotak merah`.

### Components

```bash
make sim           # simulation + RViz
make slam          # simulation + slam_toolbox + RViz
make nav           # simulation + Nav2 + RViz
make web-bridge    # only rosbridge/video/dashboard against a running stack
```

### Requests

The offline parser understands Indonesian and English colour + shape words:

| Request | Meaning |
|---|---|
| `cari kotak merah` / `find red box` | red box |
| `tolong carikan silinder biru` | blue cylinder |
| `cari kotak oranye` | orange box (demonstrates `not_found`: orange cylinder exists, wrong shape) |
| `cari silinder kuning` | yellow cylinder |
| `cari benda hijau` | green, any shape |
| `stop` / `batal` / `berhenti` | cancel mission |

Structured JSON is accepted too: `{"color":"red","shape":"box"}` or
`{"action":"stop"}` on `/search_command`. Every request eventually ends in a
deterministic terminal state (`found`, `not_found`, `canceled`, `error`),
shown in the dashboard and returned as a CLI exit code. See
[`tb3_search/README.md`](tb3_search/README.md) for the state machine, status
schema and parameters.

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
make find TEXT="cari kotak merah"
make goal GOAL_X=0 GOAL_Y=0           # manual Nav2 goal
make map           # save live /map to tb3_slam/maps/tb3_world
make reset         # call /reset_robot
make test          # colcon test on the custom packages
make clean         # remove build/install dirs for the six packages
```

## Verification

End-to-end run on ROS 2 Lyrical with Gazebo Sim headless (`web_nav.launch.py`):

- **Map** — the SLAM mapping tour drove all five viewpoints through the 1.1 m
  doorways and saved `tb3_slam/maps/tb3_world.{yaml,pgm}` (216 × 169 cells,
  0.05 m/cell, 10.8 × 8.45 m, origin `[-5.471, -4.214, 0]`); the saved map
  shows the office shell, all four corner rooms, every doorway and prop.
- **Perception** — `/perception/detections` and `/perception/annotated`
  identify the coloured props by colour + silhouette; border/occlusion slivers
  are rejected. A full five-room scan recorded all 14 props with confidence
  1.0 and no false colour/shape entries.
- **Multi-room search** — `cari silinder kuning` scanned `main`, `meeting`,
  `manager` and `storage` with Nav2 (no match), then drove to `pantry` and
  found the yellow cylinder (confidence 1.0, 3m23s total, CLI exit 0). Its
  semantic memory held every object in every room.
- **Not found** — `cari kotak oranye` visited all five rooms and returned
  `not_found` (CLI exit 1, 3m54s); the orange cylinder in `main` was not
  mistaken for an orange box.
- **Cancel / reset / repeat** — stopping a running mission with
  `search_cli stop` ended both the mission and stop CLIs in `canceled`
  (exit 3); `/reset_robot` re-seeded the robot and AMCL at the origin, after
  which the chat-driven `cari kotak merah` was found in `main`
  (confidence 1.0, exit 0).
- **Web** — the dashboard at `http://localhost:8000` served the built React
  app with the chat-style Object Search panel (greeting and message log,
  composer with Stop, quick-ask chips, room viewpoints); a rosbridge
  round-trip confirmed chat payloads receive assistant replies for
  `spinning` → `found`, typed `stop` → `canceled`, and invalid colour →
  `error`. Rosbridge also showed live state, visited rooms and semantic
  memory; `web_video_server` served JPEG snapshots from `/camera/image_raw`,
  `/perception/annotated` and `/spectator/image_raw`, and the spectator
  camera framed the whole office layout.

## Next ideas

- Optional LLM front-end (web or a small bridge node) that converts free-form
  text to the existing structured JSON; the deterministic C++ mission logic
  and offline parser remain the fallback.
- Multiple viewpoints per room for large/cluttered layouts, and frontier
  exploration (`tb3_autonomy`) to build the map without a guided tour.
- Lightweight YOLO/ONNX model alongside the colour/label detector.
- Record room snapshots when an object is found, and persistent semantic map
  across missions.

## License

MIT — see [LICENSE](LICENSE). The TurtleBot3 description, meshes and model
SDF remain under their own licenses in `turtlebot3_gazebo`
(ROBOTIS / Apache-2.0).
