# tb3_perception

Lightweight OpenCV colour + shape perception for the TurtleBot3 Waffle Pi
camera, written in C++. It is the perception layer of `ros2-tb3-search`:
`tb3_search` uses its JSON output to decide when the requested object has been
found and to build the semantic memory shown in the web dashboard.

## Pipeline

```text
/camera/image_raw (sensor_msgs/Image, 640x480 RGB)
        |
        v  cv_bridge bgr8 -> HSV
  per-colour inRange (red wraps hue 0/179)
        |
        v  morphology open 3x3 + close 5x5
  findContours -> area / fill filters -> aspect-ratio shape
        |
        +--> /perception/detections (std_msgs/String JSON, throttled)
        +--> /perception/annotated  (sensor_msgs/Image bgr8 with boxes)
```

The annotated stream can be viewed as MJPEG through `web_video_server`:

```text
http://localhost:8080/stream?topic=/perception/annotated&type=mjpeg
```

## Colours and shapes

HSV thresholds live in `src/color_detector.cpp`:

| Colour | OpenCV hue range | Min S | Min V |
|---|---|---|---|
| red | 0–8, 172–179 | 110 | 55 |
| orange | 9–21 | 120 | 70 |
| yellow | 22–36 | 110 | 70 |
| green | 40–88 | 80 | 45 |
| blue | 95–130 | 90 | 50 |

Objects in the five-room world are deliberately separable by silhouette:

- **box** — 0.5 × 0.5 × 0.35 m, wider than tall (`width / height >= 1.12`)
- **cylinder** — 0.34 m diameter × 0.65 m tall (`height / width >= 1.25`)
- anything in between is reported as `unknown` and never matches a shape
  request (a colour-only request still matches it)

Shape classification only accepts plausible aspect ratios: box
`width / height >= 1.12`, cylinder `height / width` in `[1.25, 2.8]`;
anything else is `unknown` and never matches a shape request (a colour-only
request still matches it).

Contours also need:

- `area >= min_area` (default 220 px) and
  `fill = area / bbox_area >= min_fill` (default 0.42) to reject noise;
- `width >= min_width` (60 px) and `height >= min_height` (55 px) — from the
  room viewpoints real props are much larger than this, while slivers of
  objects in adjacent rooms peeking through a doorway stay far below it;
- no touching the image border within `border_margin` (2 px), which rejects
  box/cylinder silhouettes clipped as the robot spins past the frame edge.

These filters keep scan detections attributable to the room the robot is
currently in and prevent partially visible props from changing shape
classification. Confidence combines fill and area scores.

## Detection JSON

Published on `/perception/detections` at up to 10 Hz (parameter
`min_interval`, default 0.10 s):

```json
{
  "stamp": 1797481000.123,
  "width": 640,
  "height": 480,
  "detections": [
    {
      "color": "red",
      "shape": "box",
      "confidence": 0.93,
      "bearing_deg": -4.2,
      "center_x": 312,
      "center_y": 240,
      "width": 96,
      "height": 68,
      "area": 5400
    }
  ]
}
```

`bearing_deg` is the horizontal angle of the blob centre from the camera
optical axis (positive = to the right), computed from the Waffle Pi camera
horizontal FOV (`hfov`, default 1.085595 rad). It is monocular: distance is
not estimated, the semantic memory stores room + robot pose + bearing.

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `min_area` | `220.0` | minimum contour area in pixels |
| `min_fill` | `0.42` | minimum contour area / bounding-box fill ratio |
| `min_width` | `60.0` | minimum blob width in pixels |
| `min_height` | `55.0` | minimum blob height in pixels |
| `border_margin` | `2` | reject blobs touching the image border |
| `min_interval` | `0.10` | minimum seconds between processed frames |
| `hfov` | `1.085595` | camera horizontal field of view in rad |
| `box_aspect` | `1.12` | width/height ratio at or above = box |
| `cylinder_aspect` | `1.25` | height/width ratio at or above = cylinder |
| `cylinder_max_aspect` | `2.8` | height/width ratio above = unknown sliver |
| `publish_annotated` | `true` | publish `/perception/annotated` |

## Run

Started automatically by `tb3_search/launch/search.launch.py` (`make search`
or `make web`). Standalone:

```bash
ros2 run tb3_perception color_detector --ros-args -p min_interval:=0.1
```

Dependencies are all in the base ROS 2 Lyrical install here (`cv_bridge`,
OpenCV 4). On a fresh machine:
`sudo apt install ros-lyrical-cv-bridge libopencv-dev`.
