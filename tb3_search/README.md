# tb3_search

Deterministic, room-by-room box search mission manager for the five-room
TurtleBot3 Waffle Pi world.

The node takes a target command on `/search_command` (the web dashboard has
one button per box), drives the robot to each room's viewpoint with Nav2
`NavigateToPose`, spins 360° while `tb3_perception` looks for the object,
records every detection in semantic memory and stops as soon as the target
colour + shape is seen. If no room contains the target it reports
`not_found`.

## Files

- `src/search_node.cpp` — mission state machine, target catalog, semantic
  memory, `/search_status` publisher
- `src/search_cli.cpp` — CLI front end (`search_cli`) with exit codes
- `config/rooms.yaml` — room order, viewpoints and target catalog
- `launch/search.launch.py` — full stack: `tb3_nav` (with camera) +
  `tb3_perception` + `tb3_search`

## State machine

```text
idle --target--> navigating --goal success--> spinning --360 deg--> next room
                     |                            |
                     | goal failed/timeout        +-- target match --> found
                     v                            +-- last room -----> not_found
                  next room
any active state --stop--> canceled
invalid target / Nav2 unavailable ----> error
```

- **Viewpoints**: one per room from `rooms.yaml` — `main` (0, 0),
  `meeting` (-3.75, 2.9), `manager` (3.9, 2.75), `storage` (3.55, -2.95),
  `pantry` (-3.95, -2.6).
  If the robot is already within `skip_distance` of the first viewpoint (the
  spawn point is the main room centre) the Nav2 goal is skipped and it starts
  scanning immediately.
- **Scan**: publishes a constant yaw rate on `/cmd_vel_nav` (consumed by
  `tb3_sim`'s `cmd_vel_guard`), tracks integrated heading from TF
  (`map -> base_link`) and stops after 360° or `spin_timeout`.
- **Match**: detection colour equals the target colour,
  `shape` equals the target shape when one was requested, and
  `confidence >= min_confidence`. On match the robot stops and status becomes
  `found` with the room, bearing, confidence and robot pose.
- **Semantic memory** (per mission): every detection seen while scanning is
  deduplicated by `room|colour|shape`, storing best confidence, bearing,
  robot pose, count and last timestamp. Shown live in the web dashboard.
- **Stop**: cancels the active Nav2 goal, publishes zero twist and sets
  `canceled`.

## Commands

Send JSON on `/search_command` (the dashboard buttons and `search_cli` do
this):

| JSON / raw text | Meaning |
|---|---|
| `{"action":"search","target":"box_a"}` (or `box_b`, `box_c`) | search for that box |
| `{"action":"stop"}` | cancel the active mission |

Raw target ids (`box_a`, `box_b`, `box_c`), labels (`Box A`), or single
letters (`a`, `b`, `c`) are accepted for convenience; `stop` / `batal` /
`berhenti` / `cancel` cancel a mission. Targets are configured in
`rooms.yaml`:

| Id | Label | Colour | Shape | Location |
|---|---|---|---|---|
| `box_a` | Box A | red | box | main room |
| `box_b` | Box B | blue | box | manager room |
| `box_c` | Box C | green | box | pantry room |

Matching stays deterministic: the perception JSON must report the target
colour + shape with confidence ≥ `min_confidence` and the room records every
detection into semantic memory regardless of target.

No LLM/chat parser is attached: an optional LLM bridge can be added later in
front of this same structured command interface without touching mission
logic.

## Status JSON (`/search_status`)

Published on every transition and at 2 Hz:

```json
{
  "state": "spinning",
  "message": "Memindai ruangan main",
  "command": "box_a",
  "target": {"id": "box_a", "label": "Box A", "color": "red", "shape": "box"},
  "targets": [{"id": "box_a", "label": "Box A", "color": "red", "shape": "box"}, ...],
  "current_room": "main",
  "rooms": [{"name": "main", "visited": false, "current": true}, ...],
  "found": null,
  "memory": [
    {"room": "main", "color": "blue", "shape": "box", "confidence": 0.91,
     "bearing_deg": -12.5, "robot_x": 0.0, "robot_y": 0.0, "count": 4,
     "last_seen": 1797481000.2}
  ],
  "robot": {"x": 0.0, "y": 0.0, "yaw": 0.0, "valid": true},
  "stamp": 1797481000.4
}
```

`found` is filled on success:

```json
{"target": "box_a", "label": "Box A", "room": "main", "color": "red",
 "shape": "box", "confidence": 0.93, "bearing_deg": -35.2, "robot_x": 0.0,
 "robot_y": 0.0, "robot_yaw": 1.2, "stamp": 1797481000.3}
```

## CLI

```bash
ros2 run tb3_search search_cli box_a
ros2 run tb3_search search_cli box_b
ros2 run tb3_search search_cli box_c
ros2 run tb3_search search_cli stop
```

The CLI republishes the command, prints state transitions and exits with:
`0` found, `1` not found, `2` invalid target / error / timeout, `3` canceled.

## Parameters (`config/rooms.yaml`)

| Parameter | Default | Meaning |
|---|---|---|
| `room_names` | `[main, meeting, manager, storage, pantry]` | search order |
| `room_x`, `room_y`, `room_yaw` | viewpoint poses | one entry per room |
| `target_ids` | `[box_a, box_b, box_c]` | target ids accepted on `/search_command` |
| `target_labels` | `[Box A, Box B, Box C]` | dashboard labels |
| `target_colors` | `[red, blue, green]` | perception colour to match |
| `target_shapes` | `[box, box, box]` | perception shape to match |
| `spin_angular_speed` | `0.8` | rad/s while scanning (limit 1.82) |
| `skip_distance` | `0.25` | skip Nav2 if already this close to viewpoint |
| `spin_timeout` | `15.0` | s fallback for a 360° scan |
| `nav_timeout` | `60.0` | s per room before the goal is cancelled |
| `min_confidence` | `0.50` | perception confidence floor for a match |

## Dependencies

`nav2_msgs`, `tf2`, `tf2_ros`, `geometry_msgs`, `std_msgs`, `rclcpp_action`,
plus `tb3_nav`, `tb3_perception`, `tb3_sim` at launch time. The JSON handling
uses the header-only `nlohmann/json` already in `/usr/include`.
