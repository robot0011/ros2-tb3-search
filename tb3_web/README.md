# tb3_web

Web stack for the object-search dashboard: `rosbridge_websocket`, `rosapi`,
`web_video_server`, a small C++ static file server (`web_server`) and the
built React + Vite + roslibjs frontend from [`../web`](../web).

## Launch

Full headless stack (sim + Nav2 + perception + search + web):

```bash
ros2 launch tb3_web web_nav.launch.py
# or from the repo root: make web
```

Bridge/dashboard only (when the robot stack is already running):

```bash
ros2 launch tb3_web web.launch.py
# or: make web-bridge
```

Then open <http://localhost:8000>.

| Service | Default URL | Notes |
|---|---|---|
| dashboard | `http://localhost:8000` | React app served by `web_server` |
| rosbridge WebSocket | `ws://localhost:9090` | browser ROS connection |
| MJPEG video | `http://localhost:8080/stream?topic=...` | `web_video_server` |

Launch arguments: `host` (default `127.0.0.1`), `rosbridge_port` (9090),
`video_port` (8080), `web_port` (8000); `web_nav.launch.py` also accepts
`sim` and `map`. Pass `host:=0.0.0.0` to expose the dashboard on a trusted
LAN — **rosbridge has no authentication**, so do not expose it to untrusted
networks.

## Dashboard panels

- **Map** — `/map` occupancy grid, AMCL/robot pose via `/tf`, `/plan`,
  click-to-send Nav2 goal, reset.
- **Camera** — raw `/camera/image_raw` MJPEG stream.
- **Gazebo environment** — `/spectator/image_raw` stream with orbit / pan /
  zoom controls that move `spectator_camera` through
  `/world/tb3_world/set_pose` (`ros_gz_interfaces/srv/SetEntityPose`), plus
  Reset view / Top view presets.
- **Object Search** — chat-style assistant: a conversation log with your
  messages and live robot replies streamed from `/search_status` (state,
  target, current room, visited rooms, confirmed finding), quick-ask chips,
  a composer with Stop, the annotated perception stream
  (`/perception/annotated`) with live detection chips, and the semantic
  memory table collected while scanning.
- **Teleop** — pad / keyboard teleop publishing `/cmd_vel_raw`, with a reset
  button.
- **Navigation** — manual Nav2 goals, quick room viewpoints, cancel and
  reset.

## Streams used

| Stream | Topic | Source |
|---|---|---|
| raw camera | `/camera/image_raw` | Waffle Pi camera bridge (`camera:=true`) |
| perception overlay | `/perception/annotated` | `tb3_perception` |
| Gazebo arena view | `/spectator/image_raw` | `spectator_bridge` in `web.launch.py` |

`web.launch.py` starts the spectator camera bridge and the
`set_pose` service bridge; both cost nothing while no dashboard is open.

## Rebuild the frontend

`web/dist` is built and committed so the CMake build does not need npm. After
editing anything under `web/src`:

```bash
cd ../web && npm install && npm run build
cd .. && make build
```

or `make web-build` from the repo root. `web/COLCON_IGNORE` keeps colcon from
treating the frontend folder as a package.

## Files

- `launch/web.launch.py` — rosbridge, rosapi, web_video_server, spectator
  bridge, spectator pose service bridge, static server
- `launch/web_nav.launch.py` — includes `tb3_search/search.launch.py`
  (headless) then `web.launch.py`
- `src/web_server.cpp` — dependency-free C++17 static HTTP server with MIME
  types, index.html fallback and path-traversal protection
- `CMakeLists.txt` — fails the configure step with a clear message if
  `web/dist/index.html` is missing, then installs `web/dist` into the package
  share directory
