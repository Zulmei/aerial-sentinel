# aerial-sentinel

Isaac Sim 6.0 quadrotor (Iris) with a downward-facing RealSense D455. It detects the people below it and shows their distance live: a green box and a distance label on each person, over ROS 2.

![Live people detection from 2.7 m](people_detection_snapshot.png)

## Contents

| Path | What it is |
|---|---|
| `scene/drone_project.usd` | The scene (text-format USD, ~9 MB). Iris drone at z = 0.1 m, D455 camera mounted under the body looking straight down, Simple Room, Rubik's cube, 24 static half-size people (~0.85 m tall, 10 different characters; three stand 0.8 m from the take-off spot, the rest are spread across the room), ROS 2 camera/clock graphs. Loads NVIDIA's public asset servers for the room, cube, people and camera. |
| `scripts/drone_keyboard_flight.py` | Keyboard flight controller for `/World/iris` (see below). |
| `scripts/start_people_detection.py` | One-line start for live people detection (runs the three scripts below). |
| `scripts/ros_rgb_publisher.py` | Publishes the drone camera's colour image on `/rgb` (works around a black-image bug, see Notes). |
| `scripts/people_detector_node.py`, `scripts/run_people_detector.sh` | ROS 2 node that finds people and measures their distance, and its launcher. |
| `scripts/people_viewer.py` | "Drone People Detection" window inside Isaac Sim showing the annotated image and distances. |
| `scripts/check_camera_pipeline.py` | Diagnostic: attaches rgb/depth annotators to the viewport and reports whether camera data flows. |
| `isaac_mcp.py` | Small MCP server that forwards Python to a running Isaac Sim (`127.0.0.1:8226`). |

The scripts expect to live in `/isaac-sim/` inside the Isaac Sim container.

## Flying the drone

1. Open `scene/drone_project.usd` in Isaac Sim 6.0 and make sure the simulation is **stopped**.
2. In the Script Editor: `exec(open("/isaac-sim/drone_keyboard_flight.py").read())`
3. Press **Play**, click once in the viewport, then hold **I** to lift off.

| Key | Action |
|---|---|
| Arrow keys | forward / back / strafe |
| I / K | climb / descend |
| J / L | yaw left / right |

Other code can fly it with `drone_ctl["command"](vx, vy, vz, yaw_rate)`.

## People detection

After loading the flight script, run in the Script Editor:

```python
exec(open("/isaac-sim/start_people_detection.py").read())
```

Press **Play** and climb. The "Drone People Detection" window shows the camera image with a green box and distance on each person. At ~2.7 m the camera sees about 5 × 3.5 m of floor; lower down the people are easier to detect but fewer fit in view. If you close the window, `people_viewer["window"].visible = True` brings it back.

How it works:

1. The scene's ROS 2 graph publishes `/depth` and `/camera_info`; `ros_rgb_publisher.py` publishes `/rgb` (640×400, same camera, pixel-aligned with depth).
2. `people_detector_node.py` runs as its own ROS 2 process on the GPU, using Isaac Sim's bundled Python, ROS 2 (Jazzy) and PyTorch, so nothing has to be installed. Faster R-CNN (COCO), run on the image enlarged 3× so small people are found, proposes person boxes; each is checked against the depth image (pixels standing clearly above the fitted floor plane), which removes split, group and part boxes and gives each person's pixels.
3. Distance = straight-line distance from the camera to the median 3D point of the person's visible body (mostly head and shoulders from above).

| Topic | Type | Content |
|---|---|---|
| `/people/image_annotated` | `sensor_msgs/Image` (rgb8) | camera image with boxes and distance labels |
| `/people/detections` | `vision_msgs/Detection2DArray` | box, score and 3D position (camera frame, m) per person |
| `/people/distances` | `std_msgs/Float32MultiArray` | distance (m) per person, same order as detections |

Checked against Isaac Sim's ground-truth segmentation while hovering at 2.7 m over the half-size crowd: when a person is detected, the distance is usually within 0–7 cm (worst seen 17 cm). Detection is the weak part: clearly visible people are found in roughly 70–95% of frames, but some (often people in a T-pose straight below the drone) are missed most of the time, and slivers at the image edge are not found. Other known weak spots: a person touching the wall at the edge of the image can read up to ~0.5 m too far, and a person mostly out of frame can show as two boxes. The detector runs at about 7–8 fps.

(With the earlier full-size people, all three were detected in every frame over the middle of the room with errors under 3 cm.)

## Notes

- Stage timeline must be 60 Hz, 0 to 3600 s, not looping.
- The RealSense assembly must stay a non-rigid-body (`rigidBodyEnabled = False`), or the drone cannot fly.
- All four D455 cameras use exposure f/5, 1/50 s, responsivity 1.10; at 1/1/1 they render pure white.
- In Isaac Sim 6.0 the graph's built-in `/rgb` publisher sends all-black images (its RGBA-to-RGB conversion step outputs zeros; depth is unaffected). `ros_rgb_publisher.py` disables it and publishes the colour image itself.
- Playback runs at about 15 fps, so the simulation moves slower than real time.
- Known issue: both viewports flash black while the simulation is playing. Cause not found.
- Keep backups of the scene. A binary `.usd` saved earlier became corrupted; this one is plain text so it can be diffed and repaired.
