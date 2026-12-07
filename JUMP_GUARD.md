# Jump guard and loop closure

Status: shown in simulation, **not yet confirmed on a real walk**.

## The problem

The loop walk of 2026-11-24 ended 0.12 m from its start live, but about 1.4 m off in paced replays. Each replay had one jump over 1 m that the live run did not.

`MapState` drops the tracker when the camera moved more than `1.0 m + 1.5 m/s x time since the last good pose` (1.15 m at 10 fps). It was measuring the **SLAM pose**.

## Hypothesis

1. Odometry drifts by more than about 1.15 m before cuVSLAM closes the loop.
2. The closure moves the SLAM pose back by that much in one frame. The odometry pose does not move.
3. The guard takes this for a tracking failure and drops the tracker, with the map needed to close the loop.
4. The new tracker starts from the uncorrected position, so the drift stays until the end.

A real tracking failure should move the odometry pose too. So the guard should measure the odometry pose and let the SLAM pose jump.

## Evidence

| Evidence | What it supports |
|---|---|
| The cuVSLAM v17.0.1 docstring of `Tracker.track` says SLAM poses may have loop closure jumps, and that odometry stays in one coordinate frame until tracking is lost. | Step 2 is normal behaviour. It does not promise that odometry never jumps. |
| `MapState` compared SLAM poses, and a dropped tracker loses its map. | Steps 3 and 4 follow from the code. |
| Simulated walk, `tests/test_jump_guard_loop_closure.py` (5 m out and back, 0.7 m/s, 10 fps, closure 1 s before the end): table below. | The code can produce this error, and the odometry guard avoids it. |

| Simulated case | End error, guard on SLAM pose | End error, guard on odometry pose |
|---|---|---|
| 0.5 m or 1.0 m drift, then closure | 0.00 m (does not fire) | 0.00 m (does not fire) |
| 1.3 m drift, then closure | **1.43 m** (fires) | 0.00 m (does not fire) |
| 1.5 m drift, then closure | **1.63 m** (fires) | 0.00 m (does not fire) |
| 4 m tracking failure, no drift | 0.14 m (fires) | 0.14 m (fires) |

0.14 m is the two steps lost while the tracker restarts.

What the simulation does not show:

- That this happened on the real walk. The end error is the chosen drift plus 0.14 m, so its match with 1.4 m proves nothing.
- That a real cuVSLAM failure moves the odometry pose. The simulated one does because it was written that way.

One point against: the walk was about 13 m long with at least 10 loop closures. Drifting over 1.15 m between closures would be a lot, and frequent closures should each correct little.

## The change

- `kinect_map_state.py`: the guard measures the tracker's `T_odom` when there is one, and otherwise the returned pose, as before. The limit is unchanged.
- `kinect_map_node.py`: `CuvslamTracker` keeps its odometry pose in `T_odom`. Without this the guard would still see only the SLAM pose.
- `tests/test_kinect_map_state.py`: three tests added. `test_pose_jump_treated_as_lost` is unchanged: its tracker has no `T_odom`, so it covers the fallback. `test_odometry_jump_treated_as_lost` is the same check for a tracker that has one.

Side effects:

- A **wrong** loop closure, matching two different places, is no longer stopped by the guard.
- After a large closure the path shows a step, which adds to the path length `kinect_replay.py` prints. People placed before the closure stay where they were.

## Confirm on a real walk

Needs cuVSLAM and a recorded walk that ended where it began. `kinect_replay_poses.py` sets the guard itself, so steps 1 to 3 give the same answer with or without the change above.

Copy the walk out of the container first: recreating the container deletes it. Then copy `kinect_replay_poses.py`, `kinect_map_state.py`, `kinect_map_node.py`, `kinect_geometry.py` and `kinect_link.py` to `/isaac-sim/`, and run inside the container, with `<walk>` the loop walk:

1. Guard on the SLAM pose, the old behaviour:
   ```bash
   bash /isaac-sim/run_vslam.sh /isaac-sim/kinect_replay_poses.py /isaac-sim/kinect_walks/<walk> --out /tmp/poses --guard-on slam --runs 3
   ```
2. Guard on the odometry pose:
   ```bash
   bash /isaac-sim/run_vslam.sh /isaac-sim/kinect_replay_poses.py /isaac-sim/kinect_walks/<walk> --out /tmp/poses --guard-on odometry --runs 3
   ```
3. The same two commands on a walk with real failures: `2026-11-24_213123` (8 m jump after a gap without depth).
4. With the change in place, the normal replay of the loop walk. It should agree with step 2:
   ```bash
   bash /isaac-sim/run_vslam.sh /isaac-sim/kinect_replay.py /isaac-sim/kinect_walks/<walk> --runs 3
   ```

Outside the container, with cuVSLAM, its CUDA 12 libraries, numpy and OpenCV installed, replace `bash /isaac-sim/run_vslam.sh` with `python3`.

Each run prints its totals and one line per frame where a pose moved more than the limit, for example (simulated):

```
file 134: odometry moved 0.06 m, SLAM 1.36 m, limit 1.15 m, loop closures 1: only SLAM jumped, guard fired
```

The `.csv` has every frame. Around the jump, check that `loop_closures` goes up. Closures are found in a background thread, so it may be a few frames early or late. The `.tum` is the accepted path, for trajectory tools.

cuVSLAM is not deterministic. If no SLAM-guard run ends about 1.4 m off, the problem did not reproduce and the test says nothing: use more `--runs`.

**Confirmed** if, on the loop walk, the runs of step 1 that end far off show "only SLAM jumped, guard fired" with a new loop closure near it, and the runs of step 2 end clearly closer to the start (live was 0.12 m).

## What would disprove it

| Result | Meaning |
|---|---|
| "both jumped" at the frame where the guard fires on the loop walk | A tracking failure. The old guard was right and this change does not help. |
| Only SLAM jumped, but no new loop closure near it | Not a loop closure. Find out what moved the SLAM pose before trusting it. |
| Step 1 ends about 1.4 m off without the guard firing | The guard is not the cause. |
| Step 2 still ends about 1.4 m off without the guard firing | The guard is not the main cause, or the closure itself is wrong. |
| Step 3: a false jump shows "only SLAM jumped" | The odometry guard misses real failures. Do not use this change as it is. |

## Not tested

- `kinect_replay_poses.py` with real images or real cuVSLAM. Its calls copy `kinect_replay.py` and `CuvslamTracker`, and the tests use stand-ins for both.
- Whether reading the loop closures every frame (`CuvslamTracker` does it every 30) changes the timing. If step 4 and step 2 disagree, check this first.
