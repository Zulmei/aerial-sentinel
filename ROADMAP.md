# Roadmap

Plans and ideas for aerial-sentinel after the ROS 2 people detection (November 2026). Work in the order below. The final deliverable (handheld camera + Jetson Nano people map, no real drone) is section 5.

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

### Measured 2026-11-06 (8 s windows while playing, ±1 fps noise)

Baseline 8–10 fps. Each frame advances the sim by 1/60 s, so speed vs real time = fps / 60 (~0.15×). **Paused with everything on: 49 fps**, so most of the cost only appears while playing; rendering is not the main problem.

| Change (one at a time) | fps | Verdict |
|---|---|---|
| 24 people deactivated (bare sim) | 17.5 → 29 | Big, but NOT the skeletons: after converting the people to static meshes (no skeleton/rig) the bare sim is still 17.9. Hiding gives nothing either. Cause unknown; needs a profiler |
| Detector paused | +3–4 | Big: shares the GPU |
| RGB republisher closed | +3 | Big: `ann.get_data()` copies the image back from the GPU every frame |
| ROS camera + clock graphs disabled | +2.5 | Medium |
| Flight loop stopped | +1.5 | Small |
| RTX Real-Time instead of path tracing | +1 | Small |
| Viewport 640×360 / viewer window closed | 0 | None |
| CPU physics instead of GPU | −2 | Worse, keep GPU |

Everything above off at once ≈ 20 fps; bare sim without people ≈ 29 fps.

**Update (same day):** people converted to static meshes (`/isaac-sim/people_static/`, backup before: `drone_project_backup_2026-11-06_before_static_people.usd`). Looks identical, detection works, but **no fps gain**. New measurement with the drone hovering at 2.7 m over people: everything on 9.7 fps, **detector paused 18 fps**, so the detector is the biggest cost while actually flying (the floor-level test understated it).

### Profiled 2026-11-12 (Kit CPU profiler, 150 frames hovering at 2.6 m over the room centre)

Everything on 10 fps (102 ms per frame); detector process stopped 16 fps (64 ms). The detector is a separate process on the same GPU, and two processes on one GPU take turns rather than running together, so Isaac Sim's GPU waits grow while it runs:

| Main-thread time per frame | Detector on | Detector off |
|---|---|---|
| Waiting for the previous frame on the GPU ("Synchronize with present thread") | 32 ms | 21 ms |
| Rendering the camera sensors (of which "GeometryStreaming: Wait for budget") | 32 ms (17) | 18 ms (6) |
| Physics (PhysXUpdate, mostly waiting on its workers) | 11 ms | 5 ms |

Switched off one at a time (detector running): people deactivated: no change (their cost seen 2026-11-06 only shows with the detector off); main viewport updates off: about +1 fps; orphan second viewport texture (1280x720, no window) and the RealSense asset's 2048x1080 template render product: no change, neither is rendered; geometry streaming off at runtime: no change. Detector in half precision (FP16 autocast): same detections, Isaac 9.6 -> 9.8-10.1 fps, within noise, not kept. CPU is not the limit: 8 vCPUs, half idle, the render thread uses one full core; GPU about 49% busy.

**Detector throttled (2026-11-12):** `DETECT_EVERY` (default 3) runs detection on every Nth sim frame. Hovering at 2.6 m over the room centre plus a straight 6.6 m pass across the room (y = 0.6), scored live against ground truth:

| Detect on | Sim fps | Hover: found per frame | Pass: different people found | Pass: found per frame | False | Detections per real second |
|---|---|---|---|---|---|---|
| Every frame | 10.0 | 84% | 17 / 17 | 61% | 1 | 9.8 |
| Every 2nd | 11.5 | 82% | 17 / 17 | 63% | 1 | 5.5 |
| **Every 3rd (default)** | **12.3** | **83%** | **17 / 17** | **60%** | **0** | **3.8** |
| Every 6th | 14.0 | 83% | 17 / 17 | 61% | 0 | 2.1 |

Detection quality is unchanged; only how often boxes update changes. Raise it (e.g. to 6) to win back speed when Visual SLAM adds GPU load.

Remaining levers: run the detector less often (frees GPU turns for Isaac Sim), NVIDIA MPS so both processes can use the GPU at once (system change, gain unknown), smaller DETECT_SCALE (costs accuracy).

Fix ideas, best first: run detection less often / at a smaller DETECT_SCALE, publish /rgb every 2nd–3rd frame or without a blocking readback, profile what the people's geometry costs while playing.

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

### First version — built 2026-11-06

Files (at the top of the repo, copied to `/isaac-sim/`; started by `start_people_detection.py`):
- `drone_state_publisher.py` (inside Isaac Sim): `/drone/pose`, `/drone/camera_pose`, `/people/ground_truth`; writes `/isaac-sim/dashboard_floorplan.json`
- `dashboard_node.py` + `run_dashboard.sh` (separate process, bundled ROS 2): floor positions of detected people (`/people/world_positions`, checked against the true positions: 4–8 cm off), serves `dashboard.html`, live state as server-sent events and the annotated camera as MJPEG on `127.0.0.1:8230`
- Open on the Mac: `ssh -F ~/.brev/ssh_config -o ControlMaster=no -N -L 8230:127.0.0.1:8230 <brev-instance>`, then http://localhost:8230

Ground truth and accuracy (2026-11-09): the minimap shows every person's true position as a faint square and rings the ones in view but not detected in orange; an accuracy panel compares every detector image with the true positions for the current run (detection rate, people found of those seen, position error on the floor plan, false detections per image, missed right now). A detection within 40 cm of a person counts as finding them; people whose middle is within 20 px of the image edge are left out. Position error rather than distance error, because the ground truth is a floor position and the detector's distance is to the top of the person. First readings, hovering at ~3.2 m over the room centre: 30% detection rate, 14 cm mean position error, no false detections. The low rate is mostly the T-pose of the static people: seen from above, Faster R-CNN labels many of them bird or kite (checked 2026-11-09). Detector cut-off lowered 0.5 -> 0.2 (2026-11-12): the person straight below the drone still gets a "person" box, just a weak one, and the depth check keeps false boxes out. Room sweep at 2.6 m: 52% -> 64% found, 0 false; hovering over the room centre: 60% -> 84%, 0 false. Tested but not used yet: also running the detector on the image rotated 90/180/270 deg (2x enlargement) found 85% in the sweep with 0 false at cut-off 0.3, for about 1.5x the detector time per frame.

Flight trail and coverage (2026-11-09): the minimap draws the drone's path over the last 90 s of sim time, fading with age, and shades the floor the detector has looked at, darker where it has looked more often (10 cm grid, walls left out). The header shows the share of floor seen and how many people stand on seen floor, so "never flown over" and "flown over but missed" can be told apart. Images taken with the camera more than 15° off straight down don't count. From ~3.3 m one straight-down image covers about 6.6 × 4.2 m, roughly 40% of the room, so one pass across the middle already reaches about 65%.

Flying from the dashboard (2026-11-09): buttons on the minimap panel for Take off (to 2.7 m), Land, Hold here, Sweep the room and Stop autopilot, and a click on the minimap flies the drone there. `drone_autopilot.py` (inside Isaac Sim) takes the goals from `/drone/goal` and steers through the keyboard controller's `drone_ctl["command"]`; it reports on `/drone/autopilot`, and the page draws the route as a dashed line with a crosshair on the next waypoint. Targets stay 1.1 m inside the room's outer bounds (clear of the corner pillars). It climbs above 1 m before moving sideways, travels at 0.8 m/s (sim time) and holds position on arrival, which also stops the hover drift (checked: within 4 cm). The sweep flies 3 lanes 2.4 m apart along x, 8 waypoints, starting at the nearer end. Pressing any flight key hands control back to the keyboard at once, and Stop always switches the autopilot off, so the drone never takes off by itself on the next Play.

Known rough edges: the camera feed is rotated 90° relative to the minimap (the camera is mounted sideways); the nearest-distance line is jagged when the detector drops people between frames; "found so far" can count one person twice when early detections during a climb are off by more than 0.35 m.

- **Minimap** — room floor plan from above, the drone icon with its heading and a shaded camera footprint, detected people as dots coloured by distance and labelled with it
- **Live camera feed** with the green boxes and distances
- **Headline numbers** — people in view, detected now, total found so far, drone height, detector frame rate
- **Chart** — distance to the nearest person over time

### Later ideas

Minimap
- ~~Ground-truth overlay: where the people really are (faint outlines), so missed people stand out~~ (done 2026-11-09)
- ~~Flight trail that fades over time~~ (done 2026-11-09)
- ~~Coverage heatmap of floor the camera has already seen (search-and-rescue style sweep)~~ (done 2026-11-09)

Camera
- Depth view as a colour image (near = warm, far = cool)
- Click a person on the minimap to highlight their box in the feed, and the reverse

Numbers and charts
- ~~Detection accuracy panel: every frame compared with the simulation's ground truth (running detection rate and distance error)~~ (done 2026-11-09, position error instead of distance error)
- Speed and height chart

Event log
- Running list: "New person found at (x, y)", "Person lost from view", "Drone took off" (needs people to keep stable IDs between frames)
- People table: first seen, closest distance, number of detections

Controls
- ~~Fly from the dashboard: take off, land, go to a point clicked on the minimap~~ (done 2026-11-09)
- ~~Auto-sweep: fly a back-and-forth pattern over the room while the coverage heatmap fills in~~ (done 2026-11-09)

Recording
- Record runs and replay them on the dashboard

Detector
- Rotated-image passes: also run Faster R-CNN on the image turned 90/180/270 deg and merge the boxes (2x enlargement instead of 3x, cut-off 0.3). Room sweep at 2.6 m (2026-11-12, offline on 45 saved frames): 85% found vs 64% now, 0 false, about 1.5x the detector time per frame (~7.5 -> ~5 fps; batching the four views may win some back). Catches people straight below the drone that read as bird/kite (e.g. P2 at the room centre). Test script: /isaac-sim/det_tta.py on the container.

## 3. Visual SLAM (started 2026-11-12)

Working: `vslam_node.py` runs NVIDIA cuVSLAM 17.0.1 (the standalone Python package, PyCuVSLAM) in **RGB-D mode** on `/rgb` + `/depth`, with SLAM loop closure on, and the dashboard compares its path with the true camera path. It starts once the depth image shows the drone is in the air (median depth over 1 m). The IMU mode (RGB-D + IMU, below) is available with `VSLAM_IMU=1` but is off by default: it levels the estimate but made the position over the floor worse on some flights (see "Navigation accuracy" below).

- **Why not Isaac ROS Visual SLAM:** current Isaac ROS needs NVIDIA driver 580+ (release 4.x, ROS 2 Jazzy) or 595+ (release 5, ROS 2 Lyrical); the instance has 565. The standalone cuVSLAM package (CUDA 12 build) runs with it, inside the Isaac Sim container, with Isaac Sim's bundled ROS 2, like the people detector. No extra container.
- **Why RGB-D first:** it uses the camera and depth image already published, so it costs no extra rendering. A real D455 also gives colour + depth.
- **Found on the way:** the camera graph's `/depth` came ~4 times per second with stamps ~16 sim-s behind `/rgb`, so images and depth almost never matched. `ros_rgb_publisher.py` now publishes `/depth` with the same stamps (also better for the detector).
- **The plain floor was not a problem:** people, furniture and walls give enough features at 2.6 m.

Results (2.6 m high, autopilot):

| Test | Tracking | Error |
|---|---|---|
| Straight 6.3 m pass (odometry only, offline test) | 408/408 images | 26 cm at the end (4.1% of the path) |
| Full room sweep, ~30 m, loop closure on | 3055 images, none lost, 10 loop closures | grows ~10 cm per metre on a lane; back to 0.4 cm after a loop closure near the start; 81 cm max, 33 cm average |
| Hovering | — | under 1 cm |

Cost: 2–7 ms per image on the GPU, no measurable change in simulation fps (13.4 with, 12.4 without, within noise).

### Adding the IMU (2026-11-15)

**Why:** the RGB-D estimate drifted in roll/pitch (2026-11-12): while the drone tilted to accelerate the estimate tilted with it, but kept ~6° after the drone levelled, building up to ~11°. That tilted the whole path, so almost all of the error was height (±90 cm); yaw (0.2–2°) and scale (1.006) were fine. Offline replays with synchronous/asynchronous bundle adjustment, SLAM on/off, no motion model, the "moderate" mode and 40% dropped frames gave no improvement (55–78 cm mean). Gravity measured by an IMU fixes roll/pitch directly.

**How:** `ros_rgb_publisher.py` also publishes the RealSense model's `Imu_Sensor` on `/imu` (one sample per physics step, 60 Hz sim time, same stamp as the images, RELIABLE so no samples are lost when images are) and the camera←IMU transform once on the latched `/imu/extrinsics`. `vslam_node.py` hands cuVSLAM every IMU sample up to each image before tracking it. Checked first: the simulated IMU matches the true motion (acceleration correlation 0.997, no lag, no bias).

**Offline replays** of a recorded 38 m room sweep with IMU (`rec_sweep3`; from 2.5 m high; 3 runs each, because cuVSLAM gives different results on the same input):

| Mode | Mean error | Max error | Tilt error | Height error | Loop closures |
|---|---|---|---|---|---|
| RGB-D only | 31–34 cm | 79–95 cm | 2.4° | 16–24 cm | 10/10 |
| RGB-D + IMU, IMU trusted fully (realistic noise model) | 23–176 cm | up to 3.4 m | 0.2° | 1–2 cm | often 0 |
| **RGB-D + IMU, noise model × 3000 (used)** | **17–20 cm** | **~40 cm** | **0.6°** | **~4 cm** | **10/10** |

Trusted fully, the IMU levels the path perfectly but cuVSLAM's position then slides sideways by metres and loop closure stops working; a higher IMU rate (interpolated to 240/480 Hz) did not change that. Weighted weakly (`VSLAM_IMU_NOISE`, default 3000) it keeps the levelling and the loop closures. Starting on the ground fails in every mode (camera a few cm above the floor: ~120 lost images, ~16° tilt), hence the start once airborne.

**Live** full sweep with the node (2026-11-15, autopilot on the true position): 3282 images, none lost, 10 loop closures, **17 cm average, 38 cm max** (RGB-D only, 2026-11-12: 33 cm average, 81 cm max), 9 ms per image.

Next steps, best first:
- ~~Reduce drift~~: done with the IMU (above). Bundle adjustment mode and dropped frames were tested and do not matter.
- **Slow-down over time:** in a long run (2026-11-12) the node's time per image grew to 300–400 ms after ~6000 images (map growth?). Check with a few sweeps in a row.
- **Stereo + IMU** (`OdometryMode.Inertial`): the D455 model already has `Camera_OmniVision_OV9782_Left/Right` (9.5 cm apart). Needs two more render products (costs fps; raise `DETECT_EVERY` to compensate). Closer to how a real drone does it.
- ~~Use the estimate~~: done 2026-11-15, see "Navigating on SLAM" below.
- ~~Live accuracy vs replay~~ and ~~wall margin on SLAM~~: done, see "Navigation accuracy" below.
- **RGB-D time per image:** live RGB-D SLAM averaged ~35 ms per image during sweeps with stretches of ~100-130 ms (IMU mode stayed at 7-13 ms; on 2026-11-12 RGB-D grew to 300-400 ms after ~6000 images). While it lags, its positions reach the autopilot late (older than 0.5 s = not used: the drone hovers). Profile it over a long flight; levers: fewer features / smaller images, `MulticameraMode.Performance`, or limiting the SLAM map.

Isaac ROS in general (GPU-accelerated ROS 2 packages) would mainly matter for a real drone with a Jetson, or if the detector's ~7–8 fps becomes a bottleneck; its detection packages could replace `people_detector_node.py` while the camera topics stay the same.

### Navigating on SLAM (2026-11-15)

The autopilot (`drone_autopilot.py`) now navigates on the drone's own Visual SLAM estimate by default: where it is and which way it faces come from `/vslam/camera_pose` (converted from the camera to the body), not from the simulator. The simulator's true position is only used for scoring on the dashboard. The dashboard's **Navigate on: SLAM / true position** switch flips back for comparison.

- **Still on the simulator:** the flight controller underneath (`drone_keyboard_flight.py`: tilt, speed and height hold), like a real drone's flight controller with its own IMU, optical flow and barometer; and the height the autopilot climbs / lands to. SLAM's start is placed in the room once, at take-off (a real drone knows where it took off).
- **Without a SLAM position** (on the ground before SLAM starts, or lost / not arriving for 0.5 s): no sideways movement, it hovers; after 10 s in the air like that it lands where it is (`AP_LOST_LAND`). The dashboard shows a warning with the time. Take-off climbs straight up and holds where SLAM first gets a fix.

Two room sweeps in a row, navigated on SLAM only: both completed, nothing lost, no collisions.

| Sweep | Position error (estimate vs true) | Max | True position vs waypoint on arrival |
|---|---|---|---|
| 1 | 34 cm average | 82 cm | 21–77 cm |
| 2 (straight after) | 38 cm average | 89 cm | 13–83 cm |

The autopilot follows the estimate closely; the error is SLAM's own (it reported 29 cm average for sweep 1, vs 17 cm in the earlier hands-off run: run-to-run variation). SLAM time per image grew from 7 to 13 ms by 6200 images (the 300-400 ms seen on 2026-11-12 did not happen).

### Navigation accuracy: IMU off, wider wall margin (2026-11-15)

Flying on SLAM with the IMU on, the live error was about twice the replays' (34-38 cm mean, 82-89 cm max vs 17-20 cm). Found by testing, in this order:

- **Not the dropped frames:** replays with 10-25% of image pairs dropped (also in bursts; the IMU still delivered, as live) were no worse.
- **Not the live node:** a live flight was recorded (`rec_live_slamnav1`) and replayed offline with the same settings: same or worse error (37-46 cm). That flight, flown on SLAM with a wider margin, is simply harder than the first recording (flown on the true position).
- **The IMU:** on that flight the IMU made the position over the floor much worse at every weight. Horizontal error, which is all the autopilot uses (its height comes from the flight controller):

| Flight (replay, 3 runs) | RGB-D only | RGB-D + IMU x3000 | x10000 | x30000 |
|---|---|---|---|---|
| `rec_sweep3` (flown on the true position) | 25-33 cm (max 60-77) | 14-23 (max 38-64) | 12-15 (max 38-47) | 15-19 (max 34-39) |
| `rec_live_slamnav1` (flown on SLAM) | 14-22 cm (max 35-53) | 43-55 (max 115-180) | 52-54 (max 122-142) | 33-60 (max 94-170) |

The IMU data itself was checked against the true motion on both flights and is clean. So the IMU is off by default (`VSLAM_IMU=0`); RGB-D's height drifts (~3 deg tilt, 20-40 cm height error), which only affects the dashboard's 3D error. Synchronous optimisation (`VSLAM_SYNC=1`) made results repeatable in replays but stalled the live tracker (128 ms per image), so the background mode stays the default.

The SLAM wall margin is now 1.7 m (`AP_WALL_MARGIN_SLAM`; 1.1 m on the true position), adding 0.6 m for the estimate's error; at 2.7 m the camera still sees ~1.7 m to the side, so the floor along the walls stays covered.

**Live, two sweeps in a row on RGB-D SLAM:** 25 / 28 cm average position error, 53 / 65 cm max, waypoints reached within 9-67 cm (with the IMU: 34 / 38 cm, 82 / 89 cm, 13-83 cm).

## 4. Jetson Nano companion computer (started 2026-11-18)

Goal: run the person detector on the drone's own onboard computer, as a real drone would, instead of on the cloud GPU. The board is the original **Jetson Nano 4 GB** (2019, 128-core Maxwell GPU), which tops out at JetPack 4.6.1 (Ubuntu 18.04, Python 3.6, CUDA 10.2, TensorRT 8.2). That rules out running ROS 2 Jazzy, cuVSLAM or our PyTorch Faster R-CNN on it, so:

- **The Nano runs only the detector** (`nano_detector.py`, YOLOv8n on TensorRT FP16), with no ROS. It gets each camera frame as a JPEG over one TCP connection and sends back person boxes.
- **Brev keeps everything else.** `people_detector_node.py` with `DETECTOR=nano` sends the frames and runs the same depth check, distances and `/people/*` topics on the boxes it gets back, so the dashboard and accuracy panel work unchanged. Visual SLAM, the autopilot and the sim stay on Brev.
- **Link:** Nano `127.0.0.1:8231` → `ssh -R` → Mac → `ssh -L` through the Brev gateway → Brev `127.0.0.1:8231` (`nano_tunnel.sh` on the Mac). Nothing listens on the campus network. If the Nano drops, the camera feed says "Nano detector offline" and the drone keeps flying.

### Choosing the model (offline, 45 saved `det_debug` frames)

Every model's boxes went through the production depth check (`nano_score.py`) and were scored against ground truth like `det_debug.py` (found = within 0.4 m of a true person in view; false = no true person within 0.4 m):

| Model | Runs on | Found | False | ms/frame |
|---|---|---|---|---|
| Faster R-CNN, image ×3 (production) | Brev L40S | 64% at 0.2 (72% at 0.1) | 0 (3) | 42 |
| **YOLOv8n 832×1280** (image ×2) | **Nano** | **62% at 0.1** (50% at 0.2) | **0** | **212** |
| YOLOv8s 832×1280 | Nano | 59% at 0.1 | 0 | 345 |
| SSD-MobileNet-v2, 3×2 tiles + full frame | Nano | 53% at 0.1 | 1 | 272 |
| YOLOv8s 416×640 | Nano | 50% at 0.1 | 0 | 84 |
| YOLOv8n 416×640 | Nano | 40% at 0.1 | 0 | 46 |
| SSD-MobileNet-v2, full frame | Nano | 16% at 0.1 | 0 | 40 |

As with Faster R-CNN, enlarging the image is what matters for the small, half-size people. YOLOv8n at 2× is as good as the bigger YOLOv8s and fast enough, so it is the Nano's model; its cut-off is 0.1 (`NANO_SCORE_MIN`), since it scores people lower than Faster R-CNN does.

**Image format over the link** (`NANO_IMAGE`, same frames, found at cut-off 0.1): JPEG quality 90 21 KB 56%, quality 95 33 KB 56%, **quality 100 86 KB 64%**, PNG 222 KB 62% (PNG reproduces the offline benchmark exactly). JPEG artefacts below quality 100 cost the small people; quality 100 is the default.

### Live (2026-11-18, room pass at 2.7 m on the true position, `pass.sh`)

| Backend | Found per frame | False | People found | Detections per real s | Sim speed (sim s per real s) |
|---|---|---|---|---|---|
| Nano, YOLOv8n | **64%** (260/405) | 0 | 16 / 17 | 3.3 | **0.32** |
| Brev, Faster R-CNN | 59% (414/706) | 0 | 17 / 17 | 4.2 | 0.22 |

Round trip 250–300 ms (Nano 217 ms + about 45–80 ms for JPEG, two ssh tunnels and the campus network). The Nano runs at most ~3.5 frames/s, so it sees about every 6th sim frame instead of every 3rd, but finding people per frame was as good. With the L40S no longer running the detector, the simulation ran about 45% faster. One pass each, so the 64 vs 59% difference is within run-to-run noise.

### Next

- The final deliverable is now handheld (section 5), so the drone-specific items here are optional: repeat the live pass a few times per backend and a full sweep with the dashboard accuracy panel.
- Fine-tuning YOLOv8n on top-down sim frames is dropped: the real camera looks forward, which is the view YOLO is already trained on.
- Licence: ultralytics YOLOv8 is AGPL-3.0. Fine for this course project; it would matter for a commercial product.
- The Nano's wired campus link dropped once (NO-CARRIER until the cable/port was fixed). Long jobs on it run as detached containers.

## 5. Final deliverable: handheld people map (planned 2026-11-18)

No real drone. The deliverable is a **depth camera carried by hand with the Jetson Nano**: it finds people, measures their distance, and places them on a live map. The Isaac Sim drone stays the test bench, where everything can be measured against ground truth first.

```
RealSense (colour + depth) --USB--> Jetson Nano
                                      YOLOv8n: find people
                                      depth check: distance + 3D point per person
                                      | Wi-Fi: frames + people
                                      v
                                    Brev (or a laptop with an NVIDIA GPU)
                                      cuVSLAM: where the camera is
                                      people placed on the map
                                      v
                                    Dashboard: walked path + a dot per person, live
```

What carries over from sections 3-4: the Nano setup, the YOLOv8n TensorRT engine, the frame/box link (`nano_detector.py`, `NanoLink`), `vslam_node.py` (already RGB-D) and the dashboard's map.

### Milestones

1. **Get a depth camera.** *(Done: Kinect v1, see below.)* RealSense **D455** (the model on the sim drone, so its settings match) or D435i. Both have an IMU. Without depth there is no distance worth having and no map. *Blocker for everything below.*
2. **Live detection on the Nano:** RealSense frames into `nano_detector.py`, boxes on screen. Expect better detection than in the sim: YOLO is trained on people seen from eye level, not from above.
3. **Distances onboard (was "phase 2"):** the current depth check fits the floor seen from above, which does not exist for a forward-looking camera. New check: the nearest solid depth cluster inside each person box gives the person's pixels, distance and 3D point. It runs on the Nano, which then outputs finished people by itself.
4. **Map:** the Nano streams colour JPEG + depth PNG and its people over Wi-Fi to Brev. cuVSLAM tracks the camera, each person is placed at camera pose + their 3D point, and the dashboard plots the path and the people. There is no floor plan in the real world; walls drawn from depth could come later.
5. **Demo + report:** a walk through a room or hallway with the live map; distance accuracy measured against a tape measure.

Optional, in the sim: place detected people with the SLAM pose instead of the true pose (about an hour). It is the same logic as milestone 4, and the sim is the only place its accuracy can be measured.

### Camera: Kinect v1 instead of a RealSense (2026-11-24)

We use a **Kinect for Xbox 360 (v1)** on a VSEER USB + 12 V adapter. libfreenect runs it on the Nano (USB 2.0): colour + depth 640x480 at 30 fps, depth registered to the colour image, usable range about 0.5-4.5 m. Setup in RUNBOOK section 13. Milestones 1-3 are done with it.

**Depth vs tape measure** (centre patch, 30 frames): 1.00 m -> 977 mm, 2.00 m -> 1947 mm, steady to 3-10 mm. The Kinect reads about 2.5% short, so distances are multiplied by **1.026** (`--scale`). 3 m not checked.

**Live detector** (`nano_kinect_people.py`, container `nano_kinect`): YOLOv8n 416x640 TensorRT, **~10 fps** (detection 58 ms). Distance = nearest solid 10 cm depth cluster in the middle of the person box (central 50% width, 15-75% height), then x 1.026; 3D point from fx = fy = 525. Output: JSON line per frame + a live MJPEG view (colour | depth) on the Nano's 127.0.0.1:8240.

Walk test, one person, 45 s (493 frames): detected in every frame; standing still at ~1.9 m and ~3.15 m the distance varied by about +-5 cm. Bug found and fixed: closer than ~0.5 m the body has no depth, only the wall behind it, which gave 3.7-4.1 m; now reported as "too close" when under 40% of the box has depth. Not yet tested: two or more people, people partly hidden.

Gotcha: a Kinect whose stream is cut off (process killed) stays stuck ("Failed to fetch const shift") until it is replugged. The detector now closes the stream on stop and USB-resets the Kinect by itself if it cannot open it.

### Live room map (milestone 4, built 2026-11-24)

Nano streams colour JPEG + corrected depth PNG + its people + the Kinect accelerometer (`--brev`, ~1-2 MB/s, detector 9-11 fps) through the Mac to `kinect_map_node.py` on Brev: cuVSLAM RGB-D with loop closure (~2 ms/frame), map levelled from the accelerometer, each person placed at camera pose + their 3D point, live page on port 8233, every walk recorded. Design in `docs/kinect-room-map-design.md`.

| Walk (one person carrying, slow) | Live result |
|---|---|
| out-and-back ~2 m, 30 s | path closed **11 cm** from the start, 0 lost (replays x3: 16 cm) |
| ~2.5 x 1.7 m loop, ~13 m walked, 10 loop closures | path closed **12 cm** from the start, 0 lost, 0 USB drops |

Found on real walks and fixed: with the Kinect set down facing something close (10-13% valid depth) cuVSLAM jumped 4-6 m per frame instead of reporting lost -> frames with < 25% valid depth are not tracked, and a move faster than 1 m + 1.5 m/s counts as lost (restart from the last good pose).

Open:
- Replays of the loop walk end ~1.4 m off (live: 12 cm): each replay hits one > 1 m jump that live did not; the restart after it cannot close the loop. Not understood yet; judge on live runs and 3 replays.
- People placement not measured yet (needs people standing on taped spots).
- The Kinect drops off USB when the cable is tugged; the detector recovers by itself in most cases.
- The accelerometer's sideways (x) sign is unverified (only affects levelling at the start).

### Risks

- **Wi-Fi bandwidth:** cuVSLAM wants a steady ~15 frames/s, about 3-4 MB/s of colour + depth. Test campus Wi-Fi early, or bring a router or phone hotspot.
- **SLAM losing track** on blank walls, glare or fast turns: walk steadily, keep textured things in view.
- **Power:** the Nano needs 5 V 4 A for full speed. Use a power bank with a 5 V 4 A barrel output, or the Nano's 5 W mode (`sudo nvpmodel -m 1`, slower).
- **Network away from the desk:** the Nano needs a USB Wi-Fi dongle (it has no Wi-Fi of its own).
