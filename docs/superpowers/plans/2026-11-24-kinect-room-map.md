# Kinect Room Map Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Walk a room holding the Kinect + Nano; the Nano streams colour, depth and its people to Brev, cuVSLAM tracks the camera, and a live top-down map shows the walked path and a fading dot per person sighting.

**Architecture:** A small shared link module (framing + a newest-frame-wins sender) and a numpy-only geometry module are unit-tested on the Mac. The Nano detector gains `--brev`; a standalone Brev process (`kinect_map_node.py`, run with `run_vslam.sh`, no ROS) receives frames, runs cuVSLAM RGB-D, places people, records, and serves the map page over HTTP/SSE. Relay through the Mac as with the sim detector.

**Tech Stack:** Python 3.6 on the Nano (no dataclasses, no walrus), Isaac Sim's Python 3.12 on Brev with cuVSLAM 17.0.1 (`/isaac-sim/pylibs`), numpy, OpenCV (Nano + Brev only; the Mac has numpy only), libfreenect via ctypes for the accelerometer, plain HTML + canvas.

**Spec:** `docs/superpowers/specs/2026-11-24-kinect-room-map-design.md`

## Global Constraints

- Everything that runs on the Nano must run on Python 3.6.9 + numpy 1.13 (no f-string `=` specifier, no dataclasses, no `:=`).
- Unit tests are plain scripts with asserts, run as `python3 tests/<file>.py` (no pytest on the Mac); they may import numpy but not cv2.
- Ports: 8232 = Nano -> Brev frames, 8233 = Brev map page. Both servers bind 127.0.0.1 only.
- Depth sent to Brev is uint16 millimetres **already multiplied by 1.026**; Brev never re-applies the correction.
- Intrinsics travel in the frame header (`"K": [w, h, fx, fy, cx, cy]` = `[640, 480, 525.0, 525.0, 319.5, 239.5]`).
- cuVSLAM config = `vslam_node.py` defaults: RGB-D odometry, `depth_scale_factor=1000`, `async_sba=True`, SLAM on with `sync_mode=False`.
- Tracking start gate: median valid depth > 0.6 m and > 30% valid pixels. First tracked camera pose = map origin.
- Detector must stay >= 8 fps with `--brev` on (it runs ~10 fps today).

## Review Focus

1. **Link drops mid-message** (tunnel restarts, Ctrl+C on the Mac): Brev drops the connection, keeps the map and waits for the Nano to reconnect; the Nano keeps detecting and reconnects every 2 s. -> tests in Task 1 (partial message) and Task 4 (server survives a disconnect).
2. **Nano started before the relay/Brev exists:** detector runs normally, the sender just retries. -> Task 1 test `test_sender_without_server`.
3. **Slow link:** frames pile up -> only the newest is sent, the detector never blocks. -> Task 1 test `test_sender_newest_wins`.
4. **Old or duplicate frames** (Nano restarted, clock equal): frames with `t_ns <= last` are skipped, not fed to cuVSLAM. -> Task 4 test `test_skips_old_frames`.
5. **Person with no distance / tracking lost:** not placed, counted in `unplaced`. -> Task 4 test `test_unplaced_counts`.

---

### Task 1: Shared link module (framing + newest-wins sender)

**Files:**
- Create: `kinect_link.py`
- Test: `tests/test_kinect_link.py`

**Interfaces:**
- Produces:
  - `send_msg(sock, data: bytes) -> None`, `recv_msg(sock) -> bytes` (4-byte big-endian length prefix, same as `NanoLink`; `recv_msg` raises `ConnectionError` on a closed/partial stream)
  - `pack_frame(header: dict, jpeg: bytes, png: bytes) -> bytes` / `unpack_frame(data: bytes) -> (dict, bytes, bytes)`; layout: 4-byte header length, header JSON (utf-8, with `"jpeg_len"`, `"png_len"` filled in by `pack_frame`), jpeg bytes, png bytes.
  - `class FrameSender(host: str, port: int, retry_s: float = 2.0)` with `.put(data: bytes)` (never blocks; replaces any unsent frame), `.stats -> dict` (`sent`, `dropped`, `connected`, `mbps`), `.close()`. Runs a daemon thread.

- [ ] **Step 1: Write the failing tests** in `tests/test_kinect_link.py`:
  - `test_pack_roundtrip`: `unpack_frame(pack_frame({"n": 7}, b"J"*10, b"P"*20))` returns header with `n == 7`, `jpeg_len == 10`, `png_len == 20`, and the same bytes.
  - `test_recv_partial_raises`: over `socket.socketpair()`, write a length of 100 and 10 bytes, close the writer; `recv_msg` raises `ConnectionError`.
  - `test_sender_without_server`: `FrameSender("127.0.0.1", <free port>, retry_s=0.1)`; `put` 3 frames returns immediately (< 50 ms total); after 0.3 s `stats["connected"] is False`, `stats["sent"] == 0`.
  - `test_sender_newest_wins`: no server; `put` frames `b"1"`, `b"2"`, `b"3"`; then start a listening socket on that port; the first message received is `b"3"`; `stats["dropped"] == 2`.
  - `test_sender_reconnects`: server accepts, reads one message, closes; sender `put`s again; a second accept receives the next message.
- [ ] **Step 2: Run** `python3 tests/test_kinect_link.py` -> fails (`No module named kinect_link`).
- [ ] **Step 3: Implement `kinect_link.py`** (Python 3.6 compatible; sender = one slot guarded by a `threading.Condition`, socket `TCP_NODELAY`, `settimeout(5)` on send so a stuck relay disconnects).
- [ ] **Step 4: Run** `python3 tests/test_kinect_link.py` -> prints `ok` for each test.
- [ ] **Step 5: Commit** `git add kinect_link.py tests/test_kinect_link.py && git commit -m "Kinect link: framing + newest-wins sender"`

### Task 2: Geometry module (levelling, placement, map coordinates)

**Files:**
- Create: `kinect_geometry.py` (numpy only, Python 3.6 compatible)
- Test: `tests/test_kinect_geometry.py`

**Interfaces:**
- Produces:
  - `level_from_gravity(g_opt) -> R (3x3)`: rotation floor_from_optical0. `g_opt` = gravity direction in the first camera's optical frame (x right, y down, z forward), any length. Floor frame: z up (= -g), x = camera forward projected onto the floor, y = z cross x (left).
  - `T_world(anchor, T_track) -> 4x4` = `anchor @ T_track`; `anchor_for(start_T, T_track) -> 4x4` = `start_T @ inv(T_track)` (same scheme as `vslam_node.py`; first start uses `start_T = I`).
  - `place(T_world_cam, xyz_opt) -> np.array(3)` person point in the tracker world (first-camera optical frame).
  - `to_floor(R_level, p) -> (x, y, z)`; `heading(R_level, T_world_cam) -> radians` of the camera's forward (+z optical) on the floor (0 = along floor +x).

- [ ] **Step 1: Write the failing tests:**
  - `test_level_camera_straight`: `R = level_from_gravity([0, 9.81, 0])`; `to_floor(R, [0, 0, 2])` ~ `(2, 0, 0)`; `to_floor(R, [0, 1, 0])` ~ `(0, 0, -1)`; `to_floor(R, [1, 0, 0])` ~ `(0, -1, 0)` (camera right = floor -y).
  - `test_level_tilted_down_30`: camera pitched 30 deg down -> gravity in optical axes `g_opt = [0, cos30, sin30]` (down has a +z component because forward points down); a point straight ahead on the optical axis at 2 m maps to floor x = 2*cos30, z = -2*sin30 (within 1e-6).
  - `test_place_identity_and_translation`: identity pose, xyz `[0.5, 0, 2]` -> `[0.5, 0, 2]`; pose translated by `[0, 0, 1]` -> `[0.5, 0, 3]`.
  - `test_anchor_restart_continuity`: `anchor = anchor_for(W_last, T_new_first)`; `T_world(anchor, T_new_first)` equals `W_last`.
  - `test_heading`: camera yawed 90 deg left about the floor's up axis -> `heading ~ +pi/2`.
- [ ] **Step 2: Run** `python3 tests/test_kinect_geometry.py` -> fails (module missing).
- [ ] **Step 3: Implement `kinect_geometry.py`.**
- [ ] **Step 4: Run** -> all `ok`.
- [ ] **Step 5: Commit** `git commit -m "Kinect geometry: levelling, placement, floor map coords"`

### Task 3: Nano side: `--brev` streaming + accelerometer

**Files:**
- Modify: `nano_kinect_people.py` (main loop, new `--brev HOST:PORT` option, new `read_accel()`)
- Modify: `nano_run_kinect.sh` (pass extra args through; already does via `"$@"` - verify)
- Modify: `nano_tunnel.sh` (optional third arg = port, default 8231; `PORT=${3:-8231}`)

**Interfaces:**
- Consumes: `kinect_link.pack_frame`, `kinect_link.FrameSender` (Task 1).
- Produces (frame header sent each frame): `{"n": int, "t_ns": int (Nano time.time()*1e9), "K": [...], "people": [{"box", "score", "dist_m", "xyz_m"}...], "accel": [ax, ay, az] or null (m/s^2, Kinect accelerometer axes, refreshed ~1/s), "det_fps": float}` + colour JPEG (q90, RGB->BGR encoded) + depth PNG (uint16 mm x 1.026, compression 1).

- [ ] **Step 1: Accelerometer probe on the Nano.** `read_accel()` via ctypes: `libfreenect_sync.so` `freenect_sync_get_tilt_state(POINTER(POINTER(raw_tilt_state)), int index)` and `libfreenect.so` `freenect_get_mks_accel(state*, double*, double*, double*)`; struct `freenect_raw_tilt_state` = `int16 accelerometer_x, y, z; int8 tilt_angle; int tilt_status` (check field order in `~/libfreenect/include/libfreenect.h`). Run it on the Nano while the detector streams: Kinect held level -> one axis reads ~9.8; tilted down -> it shifts. Record which Kinect axis maps to which optical axis and write the mapping as `ACCEL_TO_OPT` (3x3) in `nano_kinect_people.py`, and send `accel` already in optical axes. If ctypes reading fails while streaming, send `accel: null` and note it (Task 4 then levels from a floor-plane fit; see Task 4 Step 3).
- [ ] **Step 2: Add `--brev`**: build the header + encode, `sender.put(pack_frame(...))` every frame; print `sender.stats` once per 5 s to stderr. Encoding happens in the main loop only when `--brev` is set.
- [ ] **Step 3: Verify on the Nano without Brev:** start with `--brev 127.0.0.1:8232` and nothing listening -> detector fps stays within 1 of the no-`--brev` fps (~10), stderr shows `connected False`. Then `nc -l 127.0.0.1 8232 > /tmp/x` on the Nano for 10 s -> file grows ~2-3.5 MB/s; detector fps >= 8.
- [ ] **Step 4: Commit** `git commit -m "Nano Kinect: stream frames + people to Brev (--brev)"`

### Task 4: Brev map node: receive, SLAM, place, record

**Files:**
- Create: `kinect_map_node.py` (run as `bash run_vslam.sh /isaac-sim/kinect_map_node.py`; runs inside the Isaac container, host networking)
- Test: `tests/test_kinect_map_state.py` (Mac; tests the pure `MapState` class with a fake tracker)

**Interfaces:**
- Consumes: `kinect_link.recv_msg/unpack_frame` (Task 1), `kinect_geometry.*` (Task 2), the Task 3 header.
- Produces:
  - `class MapState(tracker_factory)`: `.on_frame(header, rgb (HxWx3 uint8), depth (HxW uint16)) -> None`; `.snapshot() -> dict` for SSE: `{"state": "waiting"|"tracking"|"lost", "frames", "lost", "restarts", "loop_closures", "slam_ms", "fps_in", "path": [[x, y], ...] (floor, decimated to <= 2000 pts, None entries mark gaps), "cam": {"x", "y", "heading"}, "dots": [{"x", "y", "z", "age_s", "dist_m"}...], "people_now": int, "unplaced": int, "level": "accel"|"floor"|"none"}`; `.reset()`.
  - `tracker_factory(K) -> obj` with `.track(t_ns, rgb, depth_u16) -> (T_track 4x4 or None, loop_closures int)`; the real one wraps `cuvslam.Tracker` with the Global Constraints config; tests pass a fake.
- Recording: `/isaac-sim/kinect_walks/<YYYY-MM-DD_HHMMSS>/rgb/NNNNNN.jpg`, `depth/NNNNNN.png` (raw received bytes, no re-encode), `frames.jsonl` (header + `T_world` + state per frame). New folder on `.reset()` and on first frame. (Inside the container's data volume, since the host home isn't mounted there; spec said `~/kinect_walks` on the host - this is the builder's call.)

- [ ] **Step 1: Write the failing tests** in `tests/test_kinect_map_state.py` with a fake tracker that returns translations from a list:
  - `test_waits_for_depth`: depth all zeros -> state `waiting`, tracker never called.
  - `test_origin_is_first_pose`: fake returns `T` translated `[5, 0, 0]` first; snapshot cam x,y = (0, 0).
  - `test_skips_old_frames`: frames with `t_ns` 100, 200, 150, 200 -> tracker called twice.
  - `test_unplaced_counts`: one person with `dist_m None` and one while the fake returns `None` (lost) -> `unplaced == 2`, `dots` empty; state `lost`, `restarts == 1` after the next good frame; the path has a `None` gap.
  - `test_person_dot_position`: level camera (accel `[0, 9.81, 0]`), identity pose, person `xyz_m [0, 0, 2]` -> one dot at floor (2, 0).
- [ ] **Step 2: Run** `python3 tests/test_kinect_map_state.py` -> fails.
- [ ] **Step 3: Implement `MapState`** (levelling: average `accel` over the first 1 s of frames; if all `null`, fit a plane to depth points below the image middle over the first 10 frames with RANSAC (normal = up), `level = "floor"`; if neither, identity with `level = "none"`). Start gate and restart scheme per Global Constraints / `kinect_geometry.anchor_for`.
- [ ] **Step 4: Run** tests -> all `ok`.
- [ ] **Step 5: Implement the server part** of `kinect_map_node.py`: TCP accept loop on 127.0.0.1:8232 (one client; on `ConnectionError` log and accept again, `MapState` kept); decode with `cv2.imdecode` (`IMREAD_UNCHANGED` for depth); SLAM in the receive thread; recorder writes in a separate thread with a bounded queue (drop + count when full).
- [ ] **Step 6: Commit** `git commit -m "Brev Kinect map node: SLAM, people placement, recording"`

### Task 5: Map page + HTTP

**Files:**
- Create: `kinect_map.html`
- Modify: `kinect_map_node.py` (HTTP on 127.0.0.1:8233: `/`, `/events` SSE ~5/s of `MapState.snapshot()` + link stats, `/camera.mjpg` latest received JPEG with the Nano's boxes and distances drawn, `POST /reset`)

- [ ] **Step 1: Implement** the HTTP handlers (ThreadingHTTPServer, daemon threads; SSE loop checks for a broken pipe and exits - the dashboard's `readline` gotcha) and the page: canvas map with 1 m grid labelled in metres, auto-fit to path + dots with 1 m margin, path line (gaps at `None`), camera arrow at `cam` with `heading`, dots coloured by age (< 30 s bright, older dim); right column = `<img src="/camera.mjpg">`, status lines (state, fps in, SLAM ms, people now, unplaced, loop closures, restarts, level), a "New map" button (`POST /reset`).
- [ ] **Step 2: Verify on Brev with a fake sender:** a 20-line script on the Brev host sends 200 frames from `/isaac-sim/rec_sweep3` (sim colour+depth, `K` from the sim camera, no people) to 8232; from the Mac with `ssh -F ~/.brev/ssh_config -N -L 8233:127.0.0.1:8233 zestful-amethyst-pike`, http://localhost:8233 shows a path and `state tracking`.
- [ ] **Step 3: Commit** `git commit -m "Kinect map page"`

### Task 6: End-to-end live test, docs

**Files:**
- Modify: `RUNBOOK.md` (section 13: "Live room map" every-session steps), `ROADMAP.md` (section 5 results), `nano_run_kinect.sh` usage line.
- Create: `kinect_replay.py` (runs `MapState` + the real tracker over a recording folder; prints path closure error and dot cluster centres; `--runs 3`).

- [ ] **Step 1: Desk test:** Nano `bash ~/ji/data/nano_run_kinect.sh yolo/yolov8n_416x640.fp16.engine --brev 127.0.0.1:8232`; Mac `bash nano_tunnel.sh a@128.235.239.242 zestful-amethyst-pike 8232` + the 8233 tunnel; Brev node running. Check: fps in >= 8 for 5 min, detector fps >= 8, dots appear where people are.
- [ ] **Step 2: Taped-square walk** (user): 3 m x 3 m square, back to start. Record the end-point error from the map; replay 3x with `kinect_replay.py` and record mean / spread.
- [ ] **Step 3: People spots** (user): 1-3 people on taped spots measured from the start point; walk around them; compare dot cluster centres to the tape; mean / max error.
- [ ] **Step 4: Write results** into ROADMAP section 5; RUNBOOK every-session steps; commit `git commit -m "Kinect room map: live test results + runbook"`.
