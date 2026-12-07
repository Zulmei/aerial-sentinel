# Single-camera evaluation on recorded Kinect walks

How well would the room map work with an ordinary camera instead of the Kinect's depth? The scripts in `eval/` answer
two parts of that on walks recorded by `kinect_map_node.py`: the distance to people, and the camera's path.

| Script | What it does | Needs |
|---|---|---|
| `eval/walk_reader.py` | Reads a walk folder, yields the tracking frames | numpy, Pillow |
| `eval/mono_distance.py` | Person distance from one image, compared with the Kinect | numpy, Pillow; the depth model unless `--no-depth` |
| `eval/pseudo_rgbd_replay.py` | Replays a walk through the map with predicted depth | depth model, cuVSLAM, OpenCV |
| `eval/mono_camera_source.py` | Feeds the map from a camera, video or image folder | depth model, cuVSLAM, OpenCV |
| `eval/make_fake_walk.py` | Builds a 30-frame test walk from a TUM sequence | numpy, Pillow |
| `eval/depth_predictor.py` | The depth model, shared by the others | torch, transformers |

The depth model is Depth Anything V2 Metric Indoor Small (about 95 MB, downloaded on first use). It always runs in
fp32, because fp16 gave NaN on a GTX 1650.

## Setup

Use a Python environment with torch, transformers, OpenCV, Pillow, numpy and the cuVSLAM wheel. Isaac Sim is not needed.
cuVSLAM must find four CUDA libraries, which pip's `nvidia-*-cu12` packages contain:

```
NV=<environment that holds the nvidia packages>/lib/python3.10/site-packages/nvidia
export LD_LIBRARY_PATH=$NV/cublas/lib:$NV/cusolver/lib:$NV/cusparse/lib:$NV/nvjitlink/lib:$LD_LIBRARY_PATH
```

Without this, `import cuvslam` fails with `libcusolver.so.11: cannot open shared object file`. `mono_distance.py` does
not use cuVSLAM and runs without it.

## Run it on a real walk

First copy the walk folder (`rgb/`, `depth/`, `frames.jsonl`) out of the container. It is not on a mounted volume, so
recreating the container deletes it. Then, from the repo folder, with `W` = the walk folder and `O` = an output folder
outside the repo:

```
python eval/mono_distance.py $W --out $O/distance
python eval/pseudo_rgbd_replay.py $W --out $O/replay --depth kinect --runs 3
python eval/pseudo_rgbd_replay.py $W --out $O/replay --depth predicted --runs 3
```

- Run the replay with both depth sources. The Kinect run is the baseline: it shows how much of the error comes from the
  replay itself and not from the predicted depth.
- A replay run takes at least as long as the walk, because frames are fed at their recorded speed. Predicting depth
  makes it longer on a small GPU. `--fast` removes the pacing but gives worse SLAM, so use it for quick checks only.
- cuVSLAM gives slightly different results every time. Report all runs, not the best one.

### Rules the scripts follow

- **The 1.026 depth correction is never applied here.** The Nano already applied it to the recorded depth, `dist_m` and
  `xyz_m`. Predicted depth does not get it either, since it corrects the Kinect only.
- **Only tracking frames count for the distance comparison.** In the other frames the recorded pose is the last good
  one. The replay feeds every frame, because SLAM needs the images in between.
- **The replay uses no Kinect depth for anything.** `dist_m` and `xyz_m` of every person are replaced too. Levelling
  still uses the Kinect's accelerometer.

## The two distance methods

Both estimate the same thing as `dist_m`: forward depth z, not straight-line distance.

- **box**: `fx * 1.70 m / box height`, with fx from the frame header. It assumes a standing person of 1.70 m who is fully
  in view. Sitting people and cut-off boxes come out too far away.
- **depth**: the median predicted depth in the central part of the box (middle 50% of the width, 15% to 75% of the
  height). The Kinect distance uses the same region but takes the nearest solid cluster in it.

Boxes within 3 pixels of the image border are flagged in the `edge` column with the edges they touch (`L`, `T`, `R`,
`B`). The table lists all boxes and, separately, only those that touch no edge (`no_edge`).

## Outputs, and what goes into the report

| File | Content | In the report? |
|---|---|---|
| `distance/bins.md` | Error by distance bin, per method, with box counts and the GPU | **Yes**, the `no_edge` rows for the box method and both sets for the depth method |
| `distance/bins.csv` | The same table for plotting | For a chart |
| `distance/boxes.csv` | One row per person box: Kinect distance, both estimates, errors, edge flag | No, keep it as the raw data |
| `distance/run_info.json` | Walk name, frame and box counts, model, precision, GPU | Take the counts and hardware from here |
| `replay/summary_kinect.json`, `replay/summary_predicted.json` | Per run: frames, tracked, lost, restarts, jumps, loop closures, path length, end-to-start distance, GPU | **Yes**, all runs of both |
| `replay/traj_kinect_run*.txt`, `replay/traj_predicted_run*.txt` | Trajectories in TUM format | Plot, and the trajectory error below |
| `replay/traj_recorded.txt` | The live map's own poses on the tracking frames | As the reference for that error |

Trajectory error can be computed with [evo](https://github.com/MichaelGrupp/evo) (not installed by these scripts):

```
evo_ape tum $O/replay/traj_recorded.txt $O/replay/traj_predicted_run1.txt -a
evo_ape tum $O/replay/traj_recorded.txt $O/replay/traj_predicted_run1.txt -as
```

`-a` aligns position and rotation. `-as` also fits a scale, which shows how much of the error is only a wrong depth
scale. Report the fitted scale next to the second number; it is fitted to the reference, so it is not an independent
result.

### Say this next to the numbers

- The Kinect is the reference, not ground truth. Its depth was tape-checked at 1 m and 2 m only. Use taped distances for
  final claims.
- `traj_recorded.txt` is cuVSLAM with Kinect depth, also not ground truth. The end-to-start distance is an error only if
  the walk really ended where it began.
- Errors in neighbouring frames are nearly the same, so many boxes of one person are not many independent measurements.
  State the number of people and walks as well as the number of boxes.
- 1.70 m is an assumption. If the people's real heights are known, give them.

## Try the map without a Kinect

```
python eval/mono_camera_source.py <camera index | video | image folder> --fx <pixels> --out $O/mono --every 3
```

- `--fx` is the focal length in pixels at the source's own resolution. Calibrate it: it changes both the geometry and
  the meaning of the predicted depth.
- Every frame has the Kinect pipeline's format: `(header, rgb, depth in uint16 mm)`. `to_message()` packs it into the
  bytes `kinect_map_node.py` receives.
- Images are scaled to 640 pixels wide, and fx with them.
- There is no accelerometer, so the map is levelled from the floor seen in the predicted depth. Point the camera so that
  the floor is in view at the start.
- The command line has no person detector, so it maps the camera path only. From Python, pass `detect=` to `frames()`.
- Tested offline only, on image folders and a video file. A live camera has not been tried; use `--max-frames` to end it.

It writes `traj_mono.txt` and `summary_mono.json`. These are for trying things out, not for the report.

## The fake walk and the tests

No real walk is needed to check that everything runs. `make_fake_walk.py` builds a 30-frame walk from the TUM RGB-D
sequence `rgbd_dataset_freiburg3_walking_xyz`:

```
python eval/make_fake_walk.py <TUM sequence folder> $O/fake_walk
```

Its images are real. The boxes are hand-labelled, the poses are the sequence's motion capture, and three frames are
marked as not tracking to exercise the reader. **Its numbers are not results**: it is 3 seconds long, and nearly every
box is cut off by the image edge.

```
for t in tests/test_*.py; do python $t; done
```

Each test prints `ok` or `skip`. The fake-walk tests look for the TUM sequence in `$TUM_WALKING_XYZ`, or in `data/tum/`
two folders above the repo. The depth model and video tests are skipped when torch or OpenCV is missing.
