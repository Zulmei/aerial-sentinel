# Aerial Sentinel

Find people with a camera, measure how far away they are, and put them on a live map.

Aerial Sentinel was a team project for **ENGR 423: Drone Science Fundamentals** (Fall 2026). It started as a computer-vision situational-awareness quadcopter and was built in two forms:

1. **A simulated drone** in NVIDIA Isaac Sim 6.0: an Iris quadrotor with a downward-facing RealSense D455 that detects the people below it, measures their distance, maps them on a live web dashboard, and navigates with visual SLAM (NVIDIA cuVSLAM).
2. **A handheld unit**, the final deliverable: a Kinect v1 depth camera and a Jetson Nano carried through a real room. The Nano finds people with YOLOv8n and measures their distance; a cloud GPU tracks the camera with cuVSLAM and draws the walked path and each person on a live map.

**Status: finished (December 2026).** The project is no longer developed. A real drone, flight controller and serial link were designed but never built or flown.

### Handheld unit

<p>
  <img src="docs/images/handheld_room_map.jpg" alt="Live room map after a real walk: the walked loop in blue, people placed as green dots, and the Nano's camera view detecting a seated person at 2.22 m" width="66%">
  <img src="docs/images/handheld_setup.jpg" alt="The test setup in the hallway: the Kinect v1 on a tripod, and the cart carrying the electronics and cables" width="31%">
</p>

*Left: the live map after a walk around a hallway. The blue line is the walked path, the green dots are where people were placed, and the camera view shows a detection at 2.22 m. The loop closed 4 times with no tracking loss. Right: the setup in the same hallway, with the Kinect v1 on a tripod and the electronics on the cart.*

### Simulated drone

![Dashboard after a full autopilot sweep: the route over the room, the visual SLAM path, the people it found, and the drone camera with distance labels](docs/images/sim_sweep_done.jpg)

*The dashboard after a full autopilot sweep at 2.7 m, navigating on visual SLAM. The camera saw the whole floor and all 24 people. "Found so far" reads 28 because it is a simple count: a person whose detections land more than 0.35 m apart is counted again. Lasting person numbers that fix this were built on the `aerial-sentinel-v2` branch.*

![Live people detection from 2.7 m](people_detection_snapshot.png)

## Results

| Part | Result |
|---|---|
| Simulated drone: distance to a detected person | Usually within 0 to 7 cm of ground truth (worst seen 17 cm), hovering at 2.7 m |
| Simulated drone: detection | About 60 to 85% of visible people found per frame (Faster R-CNN on the cloud GPU) |
| Simulated drone: placing people on the floor map | Within 4 to 8 cm of their true positions |
| Simulated drone: visual SLAM | Full room sweep (~30 m) never lost tracking; 25 to 33 cm average error, pulled back under 1 cm at loop closure |
| Jetson Nano as the simulation's detector | YOLOv8n on TensorRT matched Faster R-CNN (64% vs 59% per frame, no false detections) and made the simulation ~45% faster |
| Handheld unit: Kinect distance | Reads ~2.5% short, corrected by x1.026; steady to 3 to 10 mm at 1 and 2 m; detector ~10 fps on the Nano |
| Handheld unit: live map | Two walks closed 11 and 12 cm from their start; a final hallway walk lost no frames and closed the loop seven times |
| Handheld unit: accuracy of people's positions | Not measured |

## How it fits together

See [ARCHITECTURE.md](ARCHITECTURE.md) for the diagram. In short: both systems ran on one rented cloud GPU (NVIDIA Brev, 1x L40S) inside the Isaac Sim container. The simulated drone's parts talk over ROS 2 (Jazzy); the handheld unit streams colour, depth and people from the Nano to the cloud over SSH tunnels and does not use ROS or the simulation.

## Documentation

| Page | What it covers |
|---|---|
| [HANDOVER.md](HANDOVER.md) | **Start here to run it.** What works, costs, ports to keep closed, and how to rebuild everything on a fresh cloud GPU. Where other pages disagree, this one wins. |
| [ARCHITECTURE.md](ARCHITECTURE.md) | How the parts connect |
| [RUNBOOK.md](RUNBOOK.md) | Day-to-day steps for an instance that is already set up, including the Jetson Nano and Kinect |
| [ROADMAP.md](ROADMAP.md) | The development log: profiling, dashboard, visual SLAM, Jetson Nano and handheld map results |
| [FUTURE_WORK.md](FUTURE_WORK.md) | Proposed enhancements that were not built |
| [docs/kinect-room-map-design.md](docs/kinect-room-map-design.md) | Design of the handheld room map |
| [NOTES.md](NOTES.md), [TEAMMATE_GUIDE.md](TEAMMATE_GUIDE.md) | Original setup notes and the team's step-by-step guide |

Branches: `main` is the finished project. `aerial-sentinel-v2` adds lasting person numbers and a SLAM jump-guard fix; `aerial-sentinel-v2-mono` adds an evaluation of depth from a single camera. See [HANDOVER.md](HANDOVER.md#branches).

## Contents

### Simulated drone

| Path | What it is |
|---|---|
| `drone_project.usd` | The scene (text-format USD, ~9 MB). Iris drone at z = 0.1 m, D455 camera mounted under the body looking straight down, Simple Room, Rubik's cube, 24 half-size people (~0.85 m tall, 10 different characters; three stand 0.8 m from the take-off spot, the rest are spread across the room), ROS 2 camera/clock graphs. Loads NVIDIA's public asset servers for the room, cube, camera and the 10 people characters. |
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
| `nano_bench.py`, `nano_bench_yolo.py`, `nano_score.py`, `nano_link_test.py` | Model benchmark tools: run detectors on saved frames on the Nano, score them with the production depth check, and test the link end to end. |
| `check_camera_pipeline.py` | Diagnostic: attaches rgb/depth annotators to the viewport and reports whether camera data flows. |
| `fix_stream_ip.sh` | Run on the cloud machine after its public IP changes: points the running web viewer and Isaac Sim's stream at the new IP without a rebuild (`--check` only shows the IPs). |
| `isaac_mcp.py` | Small MCP server that forwards Python to a running Isaac Sim (`127.0.0.1:8226`). |

The scripts expect to live in `/isaac-sim/` inside the Isaac Sim container, with `drone_project.usd` next to them.

### Handheld unit (Kinect v1 + Jetson Nano)

| Path | What it is |
|---|---|
| `nano_kinect_people.py`, `nano_run_kinect.sh` | Runs on the Nano: Kinect colour + depth, YOLOv8n person boxes, distance and 3D point per person; with `--brev` it streams frames and people to the cloud. And its launcher. |
| `kinect_link.py` | The framed Nano-to-cloud link (used on both ends). |
| `kinect_map_node.py`, `kinect_map.html` | Cloud side: tracks the camera with cuVSLAM, places people on a levelled floor map, records every walk, and serves the live map page (port 8233). |
| `kinect_map_state.py`, `kinect_geometry.py`, `kinect_people_tracks.py` | The map's state, geometry and a simple people tracker for the radar view (numpy / plain Python, unit-tested). |
| `kinect_replay.py` | Runs the map offline over a recorded walk. |
| `kinect_measure.py` | Measures Kinect depth at the image centre, for checking against a tape measure. |
| `nano_tunnel.sh`, `nano_setup.sh` | Laptop: the SSH tunnels linking the Nano to the cloud. Nano: one-time setup (power mode, swap, Docker). |
| `tests/` | Unit tests for the map code: `python3 -m pytest tests` (needs only numpy). |

Running the handheld map is described in [HANDOVER.md](HANDOVER.md#run-the-handheld-kinect-map). Ask everyone in the room before recording: the map node records every frame.

## Simulated drone in detail

### Getting started

1. Open `drone_project.usd` in Isaac Sim 6.0 and make sure the simulation is **stopped**.
2. In the Script Editor:
   ```python
   exec(open("/isaac-sim/start_people_detection.py").read())
   ```
   This installs keyboard flight (only while stopped), the `/rgb` fix, the people detector, the "Drone People Detection" window and the dashboard. Run it again at any time to restart them.
3. Press **Play**, click once in the viewport, then hold **I** to lift off.

### Flying the drone

| Key | Action |
|---|---|
| Arrow keys | forward / back / strafe |
| I / K | climb / descend |
| J / L | yaw left / right |

Other code can fly it with `drone_ctl["command"](vx, vy, vz, yaw_rate)`.

### People detection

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

Checked against Isaac Sim's ground-truth segmentation while hovering at 2.7 m over the half-size crowd: when a person is detected, the distance is usually within 0–7 cm (worst seen 17 cm). Detection is the weak part: clearly visible people are found in roughly 70–95% of frames on a hover over the crowd (60–85% across whole passes, see HANDOVER.md), but some (often people in a T-pose straight below the drone) are missed most of the time, and slivers at the image edge are not found. Other known weak spots: a person touching the wall at the edge of the image can read up to ~0.5 m too far, and a person mostly out of frame can show as two boxes. The detector checks every 3rd simulation frame (about 4 times per real second; `DETECT_EVERY` in `people_detector_node.py`), which makes the simulation about 25% faster with the same detection results as checking every frame.

(With the earlier full-size people, all three were detected in every frame over the middle of the room with errors under 3 cm.)

**Onboard option: Jetson Nano.** With `detector_backend = "nano"`, the boxes come from YOLOv8n on a Jetson Nano acting as the drone's companion computer, instead of Faster R-CNN on the cloud GPU. The depth check, distances and topics stay the same, plus `/people/detector_status` (JSON: backend, connected, round trip). On a live room pass it found people as well as Faster R-CNN did (64% vs 59% per frame, no false detections), at about 3.3 frames per real second with a 250–300 ms round trip, and the simulation ran about 45% faster. Setup: `RUNBOOK.md` section 12; results: `ROADMAP.md` section 4.

### Dashboard

A web page with live tiles (people in view, detected now, found so far, drone height, detector rate), a minimap (walls, table, take-off spot, the drone and its heading, the floor area the camera sees, detected people labelled with their distance, people found earlier), the annotated camera feed, and a chart of the distance to the nearest detected person. The minimap also shows where the people really are (missed ones ringed in orange), the flight trail and the floor the detector has seen; an accuracy panel compares the detections with the true positions. Buttons fly the drone (Take off, Land, Hold here, Sweep the room, Stop autopilot), and a click on the minimap flies it there; any flight key takes control back.

The start script runs it. It serves `http://127.0.0.1:8230/` on the machine running Isaac Sim; from a laptop, tunnel that port and open http://localhost:8230:

```bash
ssh -N -L 8230:127.0.0.1:8230 <user>@<host>
```

How it works: `drone_state_publisher.py` (inside Isaac Sim) publishes the drone pose (`/drone/pose`), the camera pose (`/drone/camera_pose`) and where the people really are (`/people/ground_truth`), all stamped with simulation time. `dashboard_node.py` matches each detection to the camera pose at the same moment, turns the camera-frame point into a floor position (`/people/world_positions`, within 4–8 cm of the true positions in testing), merges repeat sightings into "found" people, and streams the state to the page as server-sent events, with the camera as an MJPEG stream. Nothing extra is installed: it uses Isaac Sim's bundled Python, ROS 2 and OpenCV.

Known rough edges: the camera feed is rotated 90° relative to the minimap (the camera is mounted sideways); the nearest-distance line is jagged when the detector drops people between frames; one person can occasionally be counted twice in "found so far".

### Visual SLAM

`vslam_node.py` works out where the drone's camera is from what it sees, the way a real drone must, instead of being told by the simulation. It uses [NVIDIA cuVSLAM](https://github.com/nvidia-isaac/cuVSLAM) in RGB-D mode: it tracks image features in `/rgb` and takes their distance from `/depth`, and its SLAM part corrects drift when the drone comes back to a place it has seen (loop closure). It publishes the estimated camera pose on `/vslam/camera_pose` and its state on `/vslam/status`. The estimate is placed in the room once, at the drone's starting pose; after that it uses the camera only. The dashboard draws its path in dotted purple on the minimap and compares it with the true camera position in a Visual SLAM panel.

cuVSLAM is not part of Isaac Sim and is not in this repo (its licence limits it to NVIDIA hardware); install it once into the container as described in `RUNBOOK.md`. The start script starts the node when it is installed.

First results (2026-11-12, 2.6 m high): a straight 6.3 m pass ended 26 cm off; a full room sweep (about 30 m) never lost tracking, drifted about 10 cm per metre between loop closures and was pulled back to under 1 cm when it crossed its start; average error over the sweep 33 cm. Tracking takes 2–7 ms per image and no measurable frame rate. The plain grey floor was not a problem; the people and furniture give it enough to track.

### Notes

- Stage timeline must be 60 Hz, 0 to 3600 s, not looping.
- The RealSense assembly must stay a non-rigid-body (`rigidBodyEnabled = False`), or the drone cannot fly.
- All four D455 cameras use exposure f/5, 1/50 s, responsivity 1.10; at 1/1/1 they render pure white.
- In Isaac Sim 6.0 the graph's built-in `/rgb` publisher sends all-black images (its RGBA-to-RGB conversion step outputs zeros; depth is unaffected). `ros_rgb_publisher.py` disables it and publishes the colour image itself.
- Playback runs at about 12 fps with everything running (each frame advances the simulation 1/60 s, so it moves at about 1/5 of real time). The detector is the biggest single cost while flying over people, because it shares the GPU with Isaac Sim; it runs on every 3rd frame for that reason. Measurements are in `ROADMAP.md`.
- The people are NVIDIA's Isaac Sim characters, loaded from NVIDIA's asset server rather than copied into this repo. During the project they were baked into plain meshes (no skeleton) to test whether that sped up the sim; it did not (see ROADMAP), so the public scene uses the originals.
- If the web viewer stream stops connecting after the cloud machine restarts, its public IP has probably changed: Isaac Sim's livestream `publicIp` and the web viewer were set up with the old one. `bash fix_stream_ip.sh` on the cloud machine fixes it in place (see `RUNBOOK.md` step 4).
- Known issue: both viewports flash black while the simulation is playing. Cause not found.
- Keep backups of the scene. A binary `.usd` saved earlier became corrupted; this one is plain text so it can be diffed and repaired.

## Credits

Built by Zulmei Eshaqzaie, Bartosz Bryg and Luis Hernandez for ENGR 423: Drone Science Fundamentals, Fall 2026. Uses NVIDIA Isaac Sim, NVIDIA cuVSLAM, Ultralytics YOLOv8, torchvision Faster R-CNN and libfreenect.

## License

The code and docs in this repository are under the [MIT License](LICENSE). The third-party tools listed above, and the NVIDIA assets the scene loads, keep their own licenses.
