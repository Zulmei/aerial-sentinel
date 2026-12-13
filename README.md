# aerial-sentinel

Isaac Sim 6.0 quadrotor (Iris) with a downward-facing RealSense D455. It detects the people below it and shows their distance live: a green box and a distance label on each person, over ROS 2. A web dashboard shows a minimap of the room with the drone, its camera view and the people it has found.

> **New here? Start with [HANDOVER.md](HANDOVER.md)**: what works and what does not, costs, ports to keep closed, and how to rebuild everything on a fresh cloud GPU. Then [ARCHITECTURE.md](ARCHITECTURE.md) and [FUTURE_WORK.md](FUTURE_WORK.md). Day-to-day steps are in [RUNBOOK.md](RUNBOOK.md).

![Dashboard while hovering at 2.8 m](dashboard_screenshot.jpg)

![Live people detection from 2.7 m](people_detection_snapshot.png)

## Contents

| Path | What it is |
|---|---|
| `drone_project.usd` | The scene (text-format USD, ~9 MB). Iris drone at z = 0.1 m, D455 camera mounted under the body looking straight down, Simple Room, Rubik's cube, 24 static half-size people (~0.85 m tall, 10 different characters; three stand 0.8 m from the take-off spot, the rest are spread across the room), ROS 2 camera/clock graphs. Loads NVIDIA's public asset servers for the room, cube, camera and the people's textures. |
| `people_static/` | The 10 character models as plain meshes, posed as before but with no skeleton or control rig (baked from NVIDIA's characters). The scene references them with relative paths, so keep this folder next to `drone_project.usd`. |
| `start_people_detection.py` | One-line start for everything below: keyboard flight, people detection, the autopilot and the dashboard. |
| `drone_keyboard_flight.py` | Keyboard flight controller for `/World/iris` (see below). |
| `drone_autopilot.py` | Runs inside Isaac Sim: take off, land, hold, fly to a point and sweep the room, commanded from the dashboard over `/drone/goal`. |
| `ros_rgb_publisher.py` | Publishes the drone camera's colour image on `/rgb` (works around a black-image bug, see Notes) and its depth on `/depth` with the same timestamps. |
| `people_detector_node.py`, `run_people_detector.sh` | ROS 2 node that finds people and measures their distance, and its launcher. |
| `people_viewer.py` | "Drone People Detection" window inside Isaac Sim showing the annotated image and distances. |
| `drone_state_publisher.py` | Runs inside Isaac Sim: publishes the drone and camera pose and the people's true positions, and writes the room's floor plan for the dashboard. |
| `vslam_node.py`, `run_vslam.sh` | Visual SLAM: a ROS 2 node that estimates the camera's position from its colour and depth images with NVIDIA cuVSLAM, and its launcher (see Visual SLAM). |
| `dashboard_node.py`, `run_dashboard.sh`, `dashboard.html` | The dashboard: a ROS 2 node that places detected people on the floor and serves the web page, its launcher, and the page itself. |
| `nano_detector.py`, `nano_yolo.py`, `nano_run_detector.sh` | Optional onboard detector for a Jetson Nano: YOLOv8n on TensorRT, sends person boxes back to `people_detector_node.py` (`DETECTOR=nano`); and its launcher (runs on the Nano). |
| `nano_tunnel.sh`, `nano_setup.sh` | Mac: the ssh tunnels linking the Nano to the detector on the instance. Nano: one-time setup (power mode, swap, Docker). See `RUNBOOK.md` section 12. |
| `nano_bench.py`, `nano_bench_yolo.py`, `nano_score.py`, `nano_link_test.py` | Model benchmark tools: run detectors on saved frames on the Nano, score them with the production depth check, and test the link end to end. |
| `check_camera_pipeline.py` | Diagnostic: attaches rgb/depth annotators to the viewport and reports whether camera data flows. |
| `fix_stream_ip.sh` | Run on the cloud machine after its public IP changes: points the running web viewer and Isaac Sim's stream at the new IP without a rebuild (`--check` only shows the IPs). |
| `isaac_mcp.py` | Small MCP server that forwards Python to a running Isaac Sim (`127.0.0.1:8226`). |
| `ROADMAP.md` | Next steps: the lag investigation, dashboard plans and ideas, and Visual SLAM results and next steps. |

The scripts expect to live in `/isaac-sim/` inside the Isaac Sim container, with `drone_project.usd` and `people_static/` next to them.

## Getting started

1. Open `drone_project.usd` in Isaac Sim 6.0 and make sure the simulation is **stopped**.
2. In the Script Editor:
   ```python
   exec(open("/isaac-sim/start_people_detection.py").read())
   ```
   This installs keyboard flight (only while stopped), the `/rgb` fix, the people detector, the "Drone People Detection" window and the dashboard. Run it again at any time to restart them.
3. Press **Play**, click once in the viewport, then hold **I** to lift off.

## Flying the drone

| Key | Action |
|---|---|
| Arrow keys | forward / back / strafe |
| I / K | climb / descend |
| J / L | yaw left / right |

Other code can fly it with `drone_ctl["command"](vx, vy, vz, yaw_rate)`.

## People detection

After running the start script, press **Play** and climb. The "Drone People Detection" window shows the camera image with a green box and distance on each person. At ~2.7 m the camera sees about 5 × 3.5 m of floor; lower down the people are easier to detect but fewer fit in view. If you close the window, `people_viewer["window"].visible = True` brings it back.

How it works:

1. The scene's ROS 2 graph publishes `/depth` and `/camera_info`; `ros_rgb_publisher.py` publishes `/rgb` (640×400, same camera, pixel-aligned with depth).
2. `people_detector_node.py` runs as its own ROS 2 process on the GPU, using Isaac Sim's bundled Python, ROS 2 (Jazzy) and PyTorch, so nothing has to be installed. Faster R-CNN (COCO), run on the image enlarged 3× so small people are found, proposes person boxes; each is checked against the depth image (pixels standing clearly above the fitted floor plane), which removes split, group and part boxes and gives each person's pixels.
3. Distance = straight-line distance from the camera to the median 3D point of the person's visible body (mostly head and shoulders from above).

| Topic | Type | Content |
|---|---|---|
| `/people/image_annotated` | `sensor_msgs/Image` (rgb8) | camera image with boxes and distance labels |
| `/people/detections` | `vision_msgs/Detection2DArray` | box, score and 3D position (camera frame, m) per person |
| `/people/distances` | `std_msgs/Float32MultiArray` | distance (m) per person, same order as detections |

Checked against Isaac Sim's ground-truth segmentation while hovering at 2.7 m over the half-size crowd: when a person is detected, the distance is usually within 0–7 cm (worst seen 17 cm). Detection is the weak part: clearly visible people are found in roughly 70–95% of frames, but some (often people in a T-pose straight below the drone) are missed most of the time, and slivers at the image edge are not found. Other known weak spots: a person touching the wall at the edge of the image can read up to ~0.5 m too far, and a person mostly out of frame can show as two boxes. The detector checks every 3rd simulation frame (about 4 times per real second; `DETECT_EVERY` in `people_detector_node.py`), which makes the simulation about 25% faster with the same detection results as checking every frame.

(With the earlier full-size people, all three were detected in every frame over the middle of the room with errors under 3 cm.)

**Onboard option: Jetson Nano.** With `detector_backend = "nano"`, the boxes come from YOLOv8n on a Jetson Nano acting as the drone's companion computer, instead of Faster R-CNN on the cloud GPU. The depth check, distances and topics stay the same, plus `/people/detector_status` (JSON: backend, connected, round trip). On a live room pass it found people as well as Faster R-CNN did (64% vs 59% per frame, no false detections), at about 3.3 frames per real second with a 250–300 ms round trip, and the simulation ran about 45% faster. Setup: `RUNBOOK.md` section 12; results: `ROADMAP.md` section 4.

## Dashboard

A web page with live tiles (people in view, detected now, found so far, drone height, detector rate), a minimap (walls, table, take-off spot, the drone and its heading, the floor area the camera sees, detected people labelled with their distance, people found earlier), the annotated camera feed, and a chart of the distance to the nearest detected person. The minimap also shows where the people really are (missed ones ringed in orange), the flight trail and the floor the detector has seen; an accuracy panel compares the detections with the true positions. Buttons fly the drone (Take off, Land, Hold here, Sweep the room, Stop autopilot), and a click on the minimap flies it there; any flight key takes control back.

The start script runs it. It serves `http://127.0.0.1:8230/` on the machine running Isaac Sim; from a laptop, tunnel that port and open http://localhost:8230:

```bash
ssh -N -L 8230:127.0.0.1:8230 <user>@<host>
```

How it works: `drone_state_publisher.py` (inside Isaac Sim) publishes the drone pose (`/drone/pose`), the camera pose (`/drone/camera_pose`) and where the people really are (`/people/ground_truth`), all stamped with simulation time. `dashboard_node.py` matches each detection to the camera pose at the same moment, turns the camera-frame point into a floor position (`/people/world_positions`, within 4–8 cm of the true positions in testing), merges repeat sightings into "found" people, and streams the state to the page as server-sent events, with the camera as an MJPEG stream. Nothing extra is installed: it uses Isaac Sim's bundled Python, ROS 2 and OpenCV.

Known rough edges: the camera feed is rotated 90° relative to the minimap (the camera is mounted sideways); the nearest-distance line is jagged when the detector drops people between frames; one person can occasionally be counted twice in "found so far".

## Visual SLAM

`vslam_node.py` works out where the drone's camera is from what it sees, the way a real drone must, instead of being told by the simulation. It uses [NVIDIA cuVSLAM](https://github.com/nvidia-isaac/cuVSLAM) in RGB-D mode: it tracks image features in `/rgb` and takes their distance from `/depth`, and its SLAM part corrects drift when the drone comes back to a place it has seen (loop closure). It publishes the estimated camera pose on `/vslam/camera_pose` and its state on `/vslam/status`. The estimate is placed in the room once, at the drone's starting pose; after that it uses the camera only. The dashboard draws its path in dotted purple on the minimap and compares it with the true camera position in a Visual SLAM panel.

cuVSLAM is not part of Isaac Sim and is not in this repo (its licence limits it to NVIDIA hardware); install it once into the container as described in `RUNBOOK.md`. The start script starts the node when it is installed.

First results (2026-11-12, 2.6 m high): a straight 6.3 m pass ended 26 cm off; a full room sweep (about 30 m) never lost tracking, drifted about 10 cm per metre between loop closures and was pulled back to under 1 cm when it crossed its start; average error over the sweep 33 cm. Tracking takes 2–7 ms per image and no measurable frame rate. The plain grey floor was not a problem; the people and furniture give it enough to track.

## Notes

- Stage timeline must be 60 Hz, 0 to 3600 s, not looping.
- The RealSense assembly must stay a non-rigid-body (`rigidBodyEnabled = False`), or the drone cannot fly.
- All four D455 cameras use exposure f/5, 1/50 s, responsivity 1.10; at 1/1/1 they render pure white.
- In Isaac Sim 6.0 the graph's built-in `/rgb` publisher sends all-black images (its RGBA-to-RGB conversion step outputs zeros; depth is unaffected). `ros_rgb_publisher.py` disables it and publishes the colour image itself.
- Playback runs at about 12 fps with everything running (each frame advances the simulation 1/60 s, so it moves at about 1/5 of real time). The detector is the biggest single cost while flying over people, because it shares the GPU with Isaac Sim; it runs on every 3rd frame for that reason. Measurements are in `ROADMAP.md`.
- The people were turned into plain meshes (no skeleton) on 2026-11-06. They look the same and can still be moved by changing their position, but they cannot play walking animations.
- If the web viewer stream stops connecting after the cloud machine restarts, its public IP has probably changed: Isaac Sim's livestream `publicIp` and the web viewer were set up with the old one. `bash fix_stream_ip.sh` on the cloud machine fixes it in place (see `RUNBOOK.md` step 4).
- Known issue: both viewports flash black while the simulation is playing. Cause not found.
- Keep backups of the scene. A binary `.usd` saved earlier became corrupted; this one is plain text so it can be diffed and repaired.
