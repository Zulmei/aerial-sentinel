# Roadmap

Plans and ideas for aerial-sentinel after the ROS 2 people detection (November 2026). Work in the order below.

## 1. Find out why the simulation is laggy (next session)

Playback runs at about 10 fps (it was ~15–20 fps before the 24-person crowd was added). Measure first: switch the likely causes off one at a time and note the frame rate after each change, then keep the changes that help.

| Likely cause | Why it costs | What could help |
|---|---|---|
| Render mode | The scene uses Real-Time Path Tracing, the heavier real-time renderer | Try "RTX Real-Time" (RaytracedLighting) |
| Several camera renders per frame | Viewport (1280×720) + drone camera for ROS (640×400) + any extra viewports are all rendered every frame | Close unused viewports, lower viewport resolution |
| 24 people | Each character is a detailed model; fps dropped after the crowd was added | Simpler characters or fewer people |
| Detector on the same GPU | ~40 ms of GPU time per frame since detection runs at 3× image size | Run detection less often (e.g. 5 times a second) |
| Web viewer streaming | Continuous video encoding | Usually the smallest cost |

Related open issue: both viewports flash black during playback (cause unknown); check whether it changes with the above.

Note: Visual SLAM would **not** make the simulation smoother; it adds load (an extra stereo camera pair to render and more GPU work).

## 2. Dashboard

A web page in the browser on the Mac, fed live from the simulation over ROS 2.

### Data it needs (not published yet)

1. **Drone pose** — `/drone/pose` (position, heading, height) plus the ROS transform tree, so the camera's position is known.
2. **People on the room floor** — the detector already gives each person's 3D position relative to the camera; combined with the drone pose this becomes a floor position, published as `/people/world_positions`.
3. **Static floor plan** — walls, table and take-off spot, read once from the scene file and drawn as the minimap background.

### How it is built

Recommended: a small ROS 2 node that streams the data (JSON over a websocket) to a custom web page. It runs on the ROS 2 copy bundled inside Isaac Sim, like the detector, so nothing needs installing; one more SSH tunnel port reaches the Mac. The dashboard itself runs in the browser and adds almost no load to Isaac Sim (sending the 640×400 camera feed is the only real cost).

Alternative: [Foxglove](https://foxglove.dev) (ready-made robotics dashboard with 3D, image and plot panels). Quicker to start but generic-looking, and its bridge needs a full ROS 2 install on the instance.

### First version

- **Minimap** — room floor plan from above, the drone icon with its heading and a shaded camera footprint, detected people as dots coloured by distance and labelled with it
- **Live camera feed** with the green boxes and distances
- **Headline numbers** — people in view, detected now, total found so far, drone height, detector frame rate
- **Chart** — distance to the nearest person over time

### Later ideas

Minimap
- Ground-truth overlay: where the people really are (faint outlines), so missed people stand out
- Flight trail that fades over time
- Coverage heatmap of floor the camera has already seen (search-and-rescue style sweep)

Camera
- Depth view as a colour image (near = warm, far = cool)
- Click a person on the minimap to highlight their box in the feed, and the reverse

Numbers and charts
- Detection accuracy panel: every frame compared with the simulation's ground truth (running detection rate and distance error)
- Speed and height chart

Event log
- Running list: "New person found at (x, y)", "Person lost from view", "Drone took off" (needs people to keep stable IDs between frames)
- People table: first seen, closest distance, number of detections

Controls
- Fly from the dashboard: take off, land, go to a point clicked on the minimap
- Auto-sweep: fly a back-and-forth pattern over the room while the coverage heatmap fills in

Recording
- Record runs and replay them on the dashboard

## 3. Visual SLAM (optional, later)

[Isaac ROS Visual SLAM](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam) (NVIDIA cuVSLAM) estimates the camera's position from a stereo pair (optionally plus an IMU) and publishes odometry, pose and the transform tree over ROS 2.

- **Why:** the drone would work out its own position the way a real drone must, instead of being told by the simulation. The minimap could show estimated vs true position side by side.
- **Fits:** the RealSense D455 has a stereo pair (its two infrared cameras); Isaac Sim would need to publish them, ideally with an IMU.
- **Catch:** the camera looks straight down at a mostly plain grey floor; visual SLAM needs visible texture, so tracking may fail. A textured floor or rug, or a forward-angled camera, would likely be needed. Test tracking first.
- **Setup:** normally runs in NVIDIA's Isaac ROS Docker container with a full ROS 2 install, as one more container next to the existing Isaac Sim and web viewer containers on the instance. Not needed for the dashboard.

Isaac ROS in general (GPU-accelerated ROS 2 packages) would mainly matter for a real drone with a Jetson, or if the detector's ~7–8 fps becomes a bottleneck; its detection packages could replace `people_detector_node.py` while the camera topics stay the same.
