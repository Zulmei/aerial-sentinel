# aerial-sentinel

Isaac Sim 6.0 quadrotor (Iris) with a downward-facing RealSense D455, built to detect people below it and estimate their distance.

## Contents

| Path | What it is |
|---|---|
| `scene/drone_project.usd` | The scene (text-format USD, ~9 MB). Iris drone at z = 0.1 m, D455 camera mounted under the body looking straight down, Simple Room, Rubik's cube, three static people, ROS 2 camera/clock graphs. Loads NVIDIA's public asset servers for the room, cube, people and camera. |
| `scripts/drone_keyboard_flight.py` | Keyboard flight controller for `/World/iris` (see below). |
| `scripts/check_camera_pipeline.py` | Diagnostic: attaches rgb/depth annotators to the viewport and reports whether camera data flows. |
| `isaac_mcp.py` | Small MCP server that forwards Python to a running Isaac Sim (`127.0.0.1:8226`). |

## Flying the drone

1. Open `scene/drone_project.usd` in Isaac Sim 6.0 and make sure the simulation is **stopped**.
2. In the Script Editor: `exec(open("/path/to/drone_keyboard_flight.py").read())`
3. Press **Play**, click once in the viewport, then hold **I** to lift off.

| Key | Action |
|---|---|
| Arrow keys | forward / back / strafe |
| I / K | climb / descend |
| J / L | yaw left / right |

Other code can fly it with `drone_ctl["command"](vx, vy, vz, yaw_rate)`.

## Notes

- Stage timeline must be 60 Hz, 0 to 3600 s, not looping.
- The RealSense assembly must stay a non-rigid-body (`rigidBodyEnabled = False`), or the drone cannot fly.
- All four D455 cameras use exposure f/5, 1/50 s, responsivity 1.10; at 1/1/1 they render pure white.
- Known issue: both viewports flash black while the simulation is playing. Cause not found.
- Keep backups of the scene. A binary `.usd` saved earlier became corrupted; this one is plain text so it can be diffed and repaired.
