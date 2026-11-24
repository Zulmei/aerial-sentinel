# Handheld room map: Kinect + Nano -> Brev SLAM -> live people map

Date: 2026-11-24. Step 4 of the final-deliverable step list (ROADMAP section 5, milestone 4).

## Intent

The final deliverable of the ENGR 423 project: a person **walks around a room holding the Kinect v1 up high**, with the
Jetson Nano attached. The Nano already finds people and measures their distance on board (`nano_kinect_people.py`,
pushed 60da614, ~10 fps, +-5 cm at 2-3 m). This step adds **where the camera is** (visual SLAM) so that every person
can be placed on a **live top-down map of the room**, together with the path the camera walked. It is shown live in a
demo and measured for the report.

## Goals

- Live map in a browser on the Mac: the walked path, the current camera position and heading, one dot per person.
- People are placed by the camera pose + the Nano's 3D point for that person, on a flat, top-down floor map.
- The Nano stays the people finder: detection and distances are computed on the Nano (user requirement since 11-18).
- Everything recorded to disk on Brev, so a walk can be replayed offline to tune SLAM or the people placement.
- Works with the setup we have now: Nano on Ethernet, Kinect on its wall adapter, long cords trailing behind.

## Non-goals (for this step)

- Wi-Fi and batteries (later; the design must not depend on Ethernet, only on a TCP link).
- Tracking the same person over time / counting unique people. Each frame's people are plotted; repeated sightings
  of one person form a cluster of dots. Merging them is a later step.
- Walls or a floor plan drawn from depth (later idea).
- Moving people out of the sim or changing the drone dashboard.

## Anti-goals

- A map that looks right but cannot be checked: the report needs measured numbers (distance error vs tape, a person's
  map position vs where they stood).
- Making the Nano slower: the detector should keep ~8-10 fps while streaming.

## Constraints (found)

- **cuVSLAM cannot run on the Nano** (CUDA 10.2; cuVSLAM needs CUDA 12) or the Mac (Intel, no NVIDIA). It runs on Brev
  (L40S) with `run_vslam.sh` (Isaac's Python + `/isaac-sim/pylibs/cuvslam`).
- **The Nano cannot reach Brev directly.** Like the sim detector link, traffic is relayed through the Mac:
  Nano 127.0.0.1:P --ssh -R--> Mac --ssh -L (Brev gateway)--> Brev 127.0.0.1:P (`nano_tunnel.sh` pattern).
- **Bandwidth** through that relay: colour JPEG ~40 KB + depth ~150-300 KB per frame; at 10 fps ~2-3.5 MB/s.
- **Kinect v1 colour and depth are not captured at the same instant** (separate sensors, up to ~1/60 s apart). Slow
  walking and slow turns are fine; fast turns will hurt SLAM. The demo is walked slowly.
- **Kinect intrinsics are nominal** (fx = fy = 525, cx 319.5, cy 239.5, depth registered to colour by libfreenect).
  Distances checked to ~1-2 cm after the x1.026 correction; SLAM accuracy with nominal intrinsics is unknown.
- **No ground truth in the real world**: the map starts where tracking starts (origin = first tracked camera position).
- Sim lesson (rec_sweep replays): cuVSLAM runs are not deterministic -> judge on 3 replays; RGB-D without IMU was the
  most repeatable mode; loop closure on, background optimisation (`async_sba=True`, `sync_mode=False`).

## Approaches considered

- **A. SLAM on Brev (chosen by the user).** The Nano streams colour + depth + its people to Brev through the Mac relay;
  Brev runs cuVSLAM and serves the map. Reuses the tuned cuVSLAM setup; needs Brev, the relay and ~3 MB/s.
- **B. Everything on the Nano with RTAB-Map** (ROS Melodic, supports Kinect v1). Self-contained, but the Nano's CPU/GPU
  would be shared with YOLO (both likely ~3-5 fps), heavy sudo install on 18.04, new SLAM to tune. Kept as a possible
  later "standalone" version.
- Rejected: SLAM on the Mac (no NVIDIA GPU); ROS bridge into the existing `vslam_node.py` + drone dashboard (ties the
  real-world map to the sim's ROS graph, floor plan and true-pose anchoring for no benefit).

## Design

```
Kinect --USB--> Nano: nano_kinect_people.py (exists) + new --brev option
                  each frame: colour JPEG, depth PNG (uint16 mm, already x1.026), people JSON, tilt/accel
                  | TCP 127.0.0.1:8232, relayed Nano -> Mac -> Brev (nano_tunnel.sh with a port option)
                  v
Brev: kinect_map_node.py  (new, run with run_vslam.sh, no ROS, no Isaac Sim needed)
        receive -> cuVSLAM RGB-D (+ loop closure) -> camera pose
        person world point = camera pose * person xyz_m
        record everything to ~/kinect_walks/<date-time>/
        serve http://127.0.0.1:8233/  map page (SSE state ~5/s) + camera.mjpg
                  | ssh -L 8233 (Brev gateway), from the Mac
                  v
Mac browser: kinect_map.html  (top-down: path, camera arrow, people dots, status panel)
```

### Nano side (`nano_kinect_people.py`)

- New option `--brev HOST:PORT` (default off, so today's standalone use is unchanged). When set, a sender thread keeps
  one connection open (reconnects every 2 s when down, never blocks the detector loop; drops frames if the link is
  behind: only the newest frame is queued).
- Message per frame: a small JSON header (frame number, Nano time, people list as already printed, accelerometer,
  JPEG and PNG byte lengths) followed by the colour JPEG (quality 90) and the depth PNG (uint16 millimetres, after the
  x1.026 correction, so Brev never re-applies it). Length-prefixed framing like `NanoLink`.
- Depth sent is the same registered depth the distances were computed from, so SLAM and people share one frame.
- Accelerometer: read once per second from the Kinect motor (libfreenect tilt state, `freenect_get_mks_accel`), used
  by Brev only to level the map. If the Python wrapper's sync API cannot read it while streaming, the builder may
  instead level the map with a floor-plane fit on the first frames (see "Left to the builder").

### Brev side (`kinect_map_node.py`, new)

- TCP server on 127.0.0.1:8232; one Nano at a time.
- cuVSLAM RGB-D tracker, same configuration as `vslam_node.py`'s default (RGB-D odometry, loop closure on, background
  optimisation, depth scale 1000 for uint16 mm), camera = nominal Kinect intrinsics (sent by the Nano in the header so
  they live in one place).
- Start: tracking begins on the first frame with enough valid depth (median depth > 0.6 m and > 30% valid pixels;
  the sim's 1.0 m "take-off" gate does not apply). The first tracked camera position is the map origin.
- **Levelling:** the map's "down" comes from the Kinect accelerometer averaged over the first second (or the floor
  fit). The map is drawn in a floor frame: x/y on the floor, heading = camera's forward direction projected onto it.
- **On tracking loss:** restart the tracker from the last good pose (as `vslam_node.py` does) and mark the gap in the
  path; people seen while lost are not placed (counted as "unplaced").
- **People placement:** for each person with a distance, world point = T_world_cam(frame) * xyz_m (optical frame).
  Shown as a dot at its floor x/y. Dots fade with age (e.g. last 30 s bright, older dim) so the current view stays
  readable; all are kept in the recording.
- **Recording** to `~/kinect_walks/<YYYY-MM-DD_HHMMSS>/` on the Brev host: `rgb/NNNNNN.jpg`, `depth/NNNNNN.png`,
  `frames.jsonl` (header + people + SLAM pose + state per frame). A replay script runs the same pipeline from a
  recording (for tuning; repeat 3x because cuVSLAM is not deterministic).
- HTTP on 127.0.0.1:8233: `/` (kinect_map.html), `/events` (SSE JSON ~5/s: path, camera pose, people, status:
  fps in, SLAM ms, state, lost frames, restarts, loop closures, link MB/s), `/camera.mjpg` (latest colour with the
  Nano's boxes), `POST /reset` (start a new map + new recording).

### Map page (`kinect_map.html`)

```
+--------------------------------------------+--------------------+
|  top-down map, 1 m grid, auto-zoom         |  camera feed       |
|   .....path.....>  camera arrow            |  (boxes + m)       |
|        o o   people dots (fading)          +--------------------+
|                                            |  SLAM: tracking    |
|                                            |  fps in 9.8        |
|                                            |  people now 2      |
|                                            |  [New map]         |
+--------------------------------------------+--------------------+
```

Plain HTML + canvas like `dashboard.html`. Grid labelled in metres; origin = start point.

### Relay (`nano_tunnel.sh`)

Add a port argument / second port so one script can forward 8232 (Nano -> Brev frames). The map page's 8233 is a
plain `-L` from the Mac like the existing dashboard tunnel. RUNBOOK gets the every-session steps.

## How we check it (for the report)

1. **Link:** frames in at Brev >= 8 fps sustained over 5 min; Nano detector fps drop <= 1 fps with `--brev` on.
2. **SLAM sanity:** walk a measured square / out-and-back (e.g. 3 m x 3 m taped on the floor) and return to the start:
   path closes within ~30 cm; record the end-point error.
3. **People placement:** 1-3 people stand on taped spots with known positions relative to the start point; walk around
   them; compare their dot clusters' centres to the tape. Report mean / max error.
4. Repeat 2-3 from the recordings (3 replays each) to separate live glitches from SLAM limits.

## Left to the builder (sensible calls, can change without asking)

- Exact framing format and queue sizes; JPEG quality; PNG compression level (trade CPU on the Nano vs bandwidth:
  measure, keep the detector >= 8 fps).
- Accelerometer vs floor-plane levelling, whichever works first; both are fine.
- Dot fading times, map auto-zoom, colours.
- Whether to send every frame to Brev or every Nth when the link is slow (newest-frame-wins already handles it).

## Decided by the user

- SLAM on Brev (approach A).
- The camera is carried around one room, held up high (not a fixed camera).
- **Dots per sighting** (fading), no merging into tracked people in this step; merging may come after we see how
  much the dots scatter.

## Calls made by Claude (user may correct)

- One standalone Brev process instead of reusing the sim's ROS graph and drone dashboard.
- Ports 8232 (frames) and 8233 (map page).
- Depth sent already corrected by x1.026; nominal Kinect intrinsics, no calibration step for now (add one only if the
  SLAM sanity check is poor).
- Recordings kept on the Brev host disk, not in the git repo.
