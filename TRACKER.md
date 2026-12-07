# People tracker for the Kinect room map

The room map (`kinect_map_node.py`) draws a dot for every sighting, so one person becomes a cloud of dots. The tracker
joins the sightings of one person into a track with a fixed number (P1, P2, ...) and counts how many different people
were seen.

**Status:** tested on made-up data only. No real walk with several people has been recorded yet (see "Not tested").

## Files

| File | What it does |
|---|---|
| `kinect_people_tracker.py` | `PeopleTracker` (the tracking) and `TrackedMapState` (the room map plus `tracks` and `unique_count`) |
| `kinect_map_tracks.py` | Start script: the same node as `kinect_map_node.py`, with the tracker and the new page. Also replays a recorded walk. |
| `kinect_map_tracks.html` | Map page with one labelled marker per person and the unique count |
| `ground_station/tracks_bridge.py` | Reads the node's `/events` and sends the tracks over UDP to 127.0.0.1 |
| `ground_station/minimap_tracks.py` | Clock-position minimap that keeps one contact per person |
| `ground_station/minimap.py` | The original minimap, unchanged copy from the `scan-demo` branch. `minimap_tracks.py` uses its drawing. |

`kinect_map_node.py`, `kinect_map_state.py` and `kinect_map.html` are unchanged and still work on their own.

## How it works

1. `MapState` places every detected person on the floor map in metres. Camera motion is already removed there, so a
   standing person stays in one place while the camera walks.
2. Every track predicts where its person is now (Kalman filter, constant velocity).
3. The sightings of a frame are matched to the tracks so that the total squared distance is smallest (Hungarian
   method). Pairs further apart than the gate are not allowed. People in view choose first, then people out of view,
   then tracks that have no number yet.
4. A sighting that matches nothing starts a new track. It gets a number, and is counted, only after enough sightings,
   so a single false detection is never counted.
5. A person who is not seen keeps walking in the prediction for 0.5 s, then waits in place. After `lost_s` they are
   shown as out of view. If someone appears within the gate of that place before `reattach_s` is over, they get the old
   number back.

Frames that the map skips, and frames without a camera pose, are ignored. They do not count as "person not seen".

The tracker uses positions only, not what people look like. The unique count is therefore the number of tracks that
were confirmed, not proof of how many people there were:

- Someone who comes back after `reattach_s`, or in another place, is counted again.
- If one person leaves and another stands in the same spot within `reattach_s`, they get the first person's number.

## Parameters

Options of `kinect_map_tracks.py`:

| Option | Default | Meaning | If you raise it |
|---|---|---|---|
| `--gate-m` | 0.7 m | Largest distance between a track and a sighting of the same person | Fewer duplicates, but people close together are mixed up more easily |
| `--birth-hits` | 3 | Sightings needed before a person gets a number ... | Fewer false people, but they appear later |
| `--birth-window` | 5 frames | ... within this many frames | Easier to get a number with a detector that misses often |
| `--lost-s` | 2 s | Unseen for longer than this = "out of view" | Markers stay green longer |
| `--reattach-s` | 30 s | How long a person out of view keeps their number | Fewer people counted twice, more risk of giving a number to someone else |

Constants at the top of `kinect_people_tracker.py`:

| Constant | Value | Meaning |
|---|---|---|
| `MEAS_STD_M` | 0.10 m | Noise of one sighting on the floor |
| `ACCEL_STD` | 1.5 m/s² | How hard people speed up or turn |
| `INIT_SPEED_STD` | 1.0 m/s | Uncertainty of a new person's speed |
| `COAST_S` | 0.5 s | How long an unseen person keeps walking in the prediction |

All of these are reasonable starting values, not values tuned on real data.

## Run it on a recorded walk

Needs Python 3 with numpy and OpenCV (`pip install opencv-python-headless`). No GPU, cuVSLAM, Nano or Kinect.

```
python3 kinect_map_tracks.py --replay <walk folder>
```

Open http://127.0.0.1:8233/. The walk folder is the one the map node wrote, with `frames.jsonl`, `rgb/` and `depth/`.

- `--speed 4` plays four times as fast, `--speed 0` without waiting. The speed does not change the result.
- The terminal prints where and when every new person was first placed, and the unique count at the end.
- Try parameters by running it again, for example `--speed 0 --gate-m 0.5`.
- **New map** on the page clears the map and goes on from the current frame. A replay records nothing.
- Set `KMAP_HTTP_PORT` if port 8233 is in use.

The replay uses the camera poses saved during the walk, so it shows the tracker on exactly what the live map saw, and
gives the same result every time. It does not run SLAM again. Use `kinect_replay.py` for that.

How to judge a run: compare the unique count with the number of people who were really there, and watch whether anyone
changes number. The recording does not say who is who, so note that down during the walk.

## Run it live

Start `kinect_map_tracks.py` instead of `kinect_map_node.py`. Ports, recordings and the Nano side stay the same (RUNBOOK
section 13). Copy these files next to the ones the map node already needs: `kinect_map_tracks.py`,
`kinect_map_tracks.html` and `kinect_people_tracker.py`.

```
bash /isaac-sim/run_vslam.sh /isaac-sim/kinect_map_tracks.py
```

The recording does not contain the tracks. A replay computes them again.

## Minimap on the ground station

Needs matplotlib. Run both on the computer where the map page opens, in two terminals:

```
python ground_station/minimap_tracks.py
python ground_station/tracks_bridge.py
```

The bridge reads http://127.0.0.1:8233/events (`--url`) and sends to UDP port 5005 (`--port`, and `--udp` for the
minimap). Both sides use 127.0.0.1 only. The minimap opens a window if it can and always writes `minimap_tracks.png`.

One message per new snapshot, up to 5 per second:

```
{"user": {"x": 0.4, "y": -0.2}, "unique_count": 2,
 "contacts": [{"id": 1, "x": 2.0, "y": 0.5, "timestamp": 1761170000.0}]}
```

- `user` is the camera on the map. Positions are metres on the floor map; `timestamp` is when the person was last seen.
- 12 o'clock is the map's +x, the direction the camera faced at the start, not where it faces now.
- People out of view fade and disappear 120 s after they were last seen (twice `--max-age`).
- If the camera link stops, the bridge stops sending, so the contacts fade instead of looking fresh.
- **New map** also clears the minimap: the unique count drops, which the minimap takes as a new map.
- Do not send the bridge's messages to `minimap.py`. It ignores the ids and adds new contacts with every message.

## Tests

Plain scripts. `test_ground_station_tracks.py` needs matplotlib, and most of the others numpy:

```
for t in tests/test_*.py; do python3 $t || break; done
```

| Script | Tests | Covers |
|---|---|---|
| `test_people_tracker.py` | 14 | Tracking on made-up walks: crossing, hiding, leaving and coming back, false detections |
| `test_kinect_map_tracks.py` | 8 | Start script, page, `/events`, and that a replay gives the same result as the live run |
| `test_ground_station_tracks.py` | 13 | Bridge messages, stopped camera link, one contact per id, new map, drawing |

One test in `test_kinect_map_tracks.py` reads a walk folder from disk. It needs OpenCV and prints "skipped" without it.

The whole chain (replay, page, bridge, minimap) was also run once on a generated 40 s walk with three people, 5 cm
position noise and 5% missed detections. One person was out of view for 10 s and one SLAM loss was included. It counted
3 people and everyone kept their number.

## Not tested

- **A real walk with several people.** This is the main gap. All results so far come from made-up positions with simple
  noise. Real detections have errors that the tests do not: two people in one box, a box on a chair, a distance taken
  from something in front of the person.
- **Any real recording.** The replay was run on generated files in the recording format, not on a walk from the Kinect.
- **The live start script with cuVSLAM, the Nano and the Kinect.** Only the parts around them were run.
- **SLAM errors.** After a SLAM restart or a correction of the camera position, the same person can appear more than
  0.7 m from their track and be counted again. The tracker does not correct for this.
- **People close together.** Crossing at 0.3 m works in the tests at walking speed with 5 cm noise. Groups standing
  shoulder to shoulder were not tried.
- **The parameters**, see above.
- **The minimap window.** Only the PNG output was checked.

The first real test should be short: 2 or 3 people on taped spots, then the same people walking and crossing, with
someone writing down who was where.
