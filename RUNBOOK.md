# Aerial Sentinel: Run Book

How to start the cloud instance, launch Isaac Sim, and open the project. Commands run in the Brev terminal (Instance page > **Open Notebook** > **Terminal**) unless marked "Mac".

> **New team or new cloud instance? Start with [HANDOVER.md](HANDOVER.md).** It explains what works, the costs, and how to build everything on a fresh Brev instance. This page assumes an instance that is already set up.

## 1. Start the instance

1. Go to the Brev **Compute** page and open the instance.
2. Check the credit balance in the top bar. The instance costs about $1.79/hr while running.
3. Click **Start** and wait until the status says **Running**.

## 2. Reset the firewall rules for your current network

The rules lock to the IP you had when you created them, so redo them whenever your network changes (home, school, hotspot).

1. On the instance's **Access** tab, under **Cloud Firewall Ports**, click **Revoke Port** on 8210, 47998, and 49100.
2. For each port: type the number, set the dropdown to **Allow Only My IP**, and click **Expose Port**.
3. Every person who needs the viewer repeats this from their own network.

## 3. Get the instance's public IP

```
curl -s ifconfig.me; echo
```

- Write the number down. If the output is blank, wait 30 seconds and run it again.
- The IP can change every time the instance starts.

## 4. Launch Isaac Sim

```
cd ~/IsaacSim
docker ps -a
```

**Case A: the containers are running and the IP is the same as last time.** Skip to step 5.

**Case B1: the containers are running but the IP changed. Quick fix, no rebuild.** The stream still points at the old IP, in the viewer's code and in Isaac Sim's settings. `fix_stream_ip.sh` (in the repo) changes both in place; nothing restarts, the open scene stays as it is, and no files need copying back. It needs the project files in `~/aerial-sentinel` on the instance (see Case B2).

```
bash ~/aerial-sentinel/fix_stream_ip.sh --check
bash ~/aerial-sentinel/fix_stream_ip.sh
```

The first line only shows the IPs in use. The second switches to the instance's current public IP. It reads the viewer's and Isaac Sim's IPs separately, so it also works when they differ (after an instance restart Isaac Sim goes back to its original IP while the viewer keeps the last one written). Then hard-refresh the viewer tab (Cmd+Shift+R / Ctrl+Shift+R). The fix is lost if the containers are ever recreated.

**Case B2: the containers are not running (or Case B1 did not help).** Rebuild with the new IP. The viewer bakes the IP into its code at build time, so `--build` is required:

```
cd ~/IsaacSim
ISAACSIM_HOST=<NEW_IP> ISAAC_SIM_IMAGE=nvcr.io/nvidia/isaac-sim:6.0.0 \
  docker compose -p isim -f tools/docker/docker-compose.yml up -d --build --force-recreate
```

Then copy the project files back in, because a recreated container starts empty. Put the latest files from the GitHub repo in `~/aerial-sentinel` on the instance first (`git pull` if it is a clone, or upload them through JupyterLab), then:

```
cd ~/aerial-sentinel
for f in drone_project.usd people_static *.py *.sh *.html; do docker cp "$f" isim-isaac-sim-1:/isaac-sim/; done
```

`people_static/` must sit next to `drone_project.usd`, or the 24 people disappear from the scene. `*.html` includes `kinect_map.html`, which the handheld map page needs. The Iris drone is saved inside `drone_project.usd`, so nothing from PegasusSimulator has to be copied.

Optional check that the viewer has the right IP (first command should print a file, second should print nothing):

```
docker exec isim-web-viewer-1 grep -rl "<NEW_IP>" /app/dist
docker exec isim-web-viewer-1 grep -rl "<OLD_IP>" /app/dist
```

## 5. Wait for Isaac Sim to finish loading

```
docker logs isim-isaac-sim-1 2>&1 | grep -E "app ready|Streaming App is loaded"
```

- Wait until a new "app ready" line appears. It takes about 30 seconds to 4 minutes (the first launch is the slowest).
- "Healthy" in `docker ps` shows up earlier than "app ready", so don't go by that.
- The repeating OmniHub warnings are harmless.

## 6. Open the viewer

1. In **Chrome**, open `http://<PUBLIC_IP>:8210`, in **one** tab only. Use `http`, not `https`.
2. Wait up to a minute for the Isaac Sim window.

## 7. Open the project

In Isaac Sim, choose **File > Open** and enter:

```
file:///isaac-sim/drone_project.usd
```

### Start flight, detection and the dashboard

With the simulation **stopped**, run in **Window > Script Editor**:

```python
exec(open("/isaac-sim/start_people_detection.py").read())
```

This installs keyboard flight, the `/rgb` + `/depth` + `/imu` publisher, the people detector, the "Drone People Detection" window, the dashboard and, if cuVSLAM is installed (below), visual SLAM. Then press **Play**, click once in the viewport, and fly: arrow keys move, **I/K** up/down, **J/L** turn. People show up from about 2.5 to 3 m. Run the line again (while stopped) to restart everything. The dashboard (http://localhost:8230 with the 8230 tunnel) can also fly the drone: Take off, Land, Hold here, Sweep the room, or click the minimap to fly there. Any flight key takes control back. The autopilot navigates on the drone's own Visual SLAM estimate ("Navigate on: SLAM"); without it (SLAM not started or lost) the drone only hovers, and lands after 10 s. On SLAM it keeps 1.7 m from the walls instead of 1.1 m, to allow for the estimate's error. "true position" flies on the simulator's position instead.

### One-time: install cuVSLAM for Visual SLAM

The start script runs visual SLAM only if NVIDIA cuVSLAM is installed in the container (it is not part of Isaac Sim, and is lost if the container is recreated). In the **Brev terminal** on the instance:

```bash
mkdir -p ~/vslam_downloads && cd ~/vslam_downloads
W=cuvslam-17.0.1+cu12-cp312-abi3-manylinux_2_39_x86_64.whl
[ -f "$W" ] || curl -sSL -o "$W" "https://github.com/nvidia-isaac/cuVSLAM/releases/download/v17.0.1/cuvslam-17.0.1%2Bcu12-cp312-abi3-manylinux_2_39_x86_64.whl"
sha256sum "$W"   # a02e41dae6e2b6547a0cad81ff59743e5224a8f23d0c4fd42fac095e4a37ac2b
docker cp "$W" isim-isaac-sim-1:/tmp/
docker exec isim-isaac-sim-1 /isaac-sim/python.sh -m pip install --no-deps --target /isaac-sim/pylibs "/tmp/$W"
```

The download stays in `~/vslam_downloads` on the instance, so after a container rebuild only the last two lines are needed. `run_vslam.sh` adds the CUDA libraries cuVSLAM needs from Isaac Sim's own PyTorch. Check it with `docker exec isim-isaac-sim-1 tail -2 /isaac-sim/vslam.log` after starting (it should say `vslam ready (... RGB-D, loop closure on ...)`; `VSLAM_IMU=1` would add the IMU, off by default). Visual SLAM starts tracking only after take-off (the dashboard shows "after take-off" until then).

## 8. Save and back up your work

The Save As dialog is unreliable. Use **Window > Script Editor** and run:

```python
import omni.usd
omni.usd.get_context().get_stage().Export("/isaac-sim/drone_project.usd")
```

Then copy the file out of the container and upload it to GitHub:

```
docker cp isim-isaac-sim-1:/isaac-sim/drone_project.usd ~/drone_project.usd
```

Download `drone_project.usd` from the JupyterLab file browser (right-click > **Download**) and upload it to the GitHub repo.

## 9. Shut down

1. Finish the backup in step 8.
2. On the Brev **Compute** page, click **Stop** and confirm the status changes to Stopped. A stopped instance costs about $0.03/hr for the disk.
3. Only click **Delete** when the project is completely finished. Deleting erases the disk.

## 10. Optional: control the scene from Claude Code (MCP)

Lets Claude Code build and change the live scene through a small wrapper (`isaac_mcp.py`) that sends Python to the Isaac Sim Python server. Everything in this section marked "Mac" runs in the Mac Terminal, not the Brev terminal. Paste commands one at a time.

### One-time setup (Mac)

```
brew install brevdev/homebrew-brev/brev
brev login
brev refresh
python3 -m venv ~/isaac-mcp-venv
~/isaac-mcp-venv/bin/pip install "mcp[cli]<2"
```

- The `<2` matters: `isaac_mcp.py` is written for the mcp v1 library.
- Keep `isaac_mcp.py` in `~/aerial-sentinel/`, then register it (run from that folder):

```
claude mcp add --transport stdio isaac-sim -- ~/isaac-mcp-venv/bin/python ~/aerial-sentinel/isaac_mcp.py
```

### Every session

1. Finish steps 1 to 7 above, so Isaac Sim is running and the scene is open.
2. The Python server extension (`isaacsim.code_editor.python_server`) switches on automatically at startup once it has been set to **Autoload**. On a new instance it is not: turn it on in **Window > Extensions** and tick **Autoload** ([HANDOVER.md](HANDOVER.md), step 5). If step 3 shows nothing, check that first.
3. Check it on the Brev terminal (should show a line on `127.0.0.1:8226`):

```
sudo ss -ltnp | grep 8226
```

4. Mac: after a stop and start, run `brev refresh` first. Then open the tunnel in its own Terminal window and leave it open:

```
ssh -F ~/.brev/ssh_config -o ControlMaster=no -N -L 8226:127.0.0.1:8226 <INSTANCE_NAME>
```

   This goes through Brev's gateway (`brev ls` shows the instance name). It prints nothing while it works. The direct `<INSTANCE_NAME>-host` entry in the Brev SSH config tends to time out.

5. Mac: test the tunnel and the wrapper:

```
nc -vz 127.0.0.1 8226
cd ~/aerial-sentinel
~/isaac-mcp-venv/bin/python -c "import isaac_mcp; print(isaac_mcp.list_prims('/World', 5))"
```

6. Mac, in a new Terminal window (leave the tunnel window alone), start Claude Code from the project folder:

```
cd ~/aerial-sentinel
claude
```

   - The server registration is stored on the Mac, so do **not** repeat `claude mcp add`.
   - If you see `401` / `OAuth access token is invalid`, type `/login` and sign in again.

7. Type `/mcp`. `isaac-sim` should show `connected` with 3 tools (`run_python`, `list_prims`, `save_scene`). The claude.ai entries marked "needs authentication" (Gmail, Calendar, Drive) can stay unconnected.
8. Make a first read-only request to prove the link works, for example: "Use the isaac-sim tools to list the prims under /World/iris." Claude Code asks for approval before each tool call. Read the code before you approve it.
9. Before bigger changes, save a backup: ask "Call save_scene", then on the Brev terminal:

```
docker cp isim-isaac-sim-1:/isaac-sim/drone_project.usd ~/drone_project.usd
```

### Closing out

1. Ask Claude Code to "Call save_scene", then copy the file out with the `docker cp` command in step 9 above.
2. Download `drone_project.usd` from JupyterLab and upload it to GitHub.
3. Type `/exit` in Claude Code, and press Ctrl+C in the tunnel window.
4. Stop the Brev instance (step 9 of the main run book).
5. Next time, `brev refresh` first, since the instance IP can change.

### Rules

- **Never** open port 8226 in the Brev firewall. It runs arbitrary Python inside Isaac Sim and has no login. It stays on localhost and is reached only through the tunnel.
- Back up the scene before any big change (step 8), and keep Claude Code's tool approvals on.
- Claude Code sees text only, not the viewport, so describe what you see in terms of prim names.

## 11. Open the dashboard (Mac)

The dashboard (minimap, camera feed, people found, nearest-distance chart) is started by the start script in step 7. It listens only on the instance itself (port 8230, never exposed in the firewall), so reach it through a tunnel like the one in section 10. It needs the Brev CLI from section 10's one-time setup (`brev login`, `brev refresh`), but not the MCP parts.

1. Mac, in its own Terminal window, leave this running:

```
ssh -F ~/.brev/ssh_config -o ControlMaster=no -N -L 8230:127.0.0.1:8230 <INSTANCE_NAME>
```

2. In Chrome, open http://localhost:8230
3. Press **Play** in Isaac Sim and fly over the people. The status in the top right says "live" while detections arrive.

The dashboard log is `/isaac-sim/dashboard.log` inside the container.

## 12. Optional: run the detector on the Jetson Nano

The people detector can run on a Jetson Nano 4 GB (the original Nano, JetPack 4.6.1) acting as the drone's onboard computer. Brev keeps the sim, depth check, SLAM and dashboard. Results and design: `ROADMAP.md` section 4.

### One-time setup (Nano)

1. Copy the setup script from the Mac and run it on the Nano. It enables Docker without sudo, MAXN power with max clocks, a 4 GB swap file and headless boot. Then reboot:

```
scp nano_setup.sh <NANO_USER>@<NANO_IP>:~/
ssh -t <NANO_USER>@<NANO_IP> 'sudo bash ~/nano_setup.sh && sudo reboot'
```

2. On the Nano, pull NVIDIA's container and make the data folder:

```
docker pull dustynv/jetson-inference:r32.7.1
mkdir -p ~/ji/data/yolo
```

3. Export YOLOv8n to ONNX on the Brev instance (in a throwaway container; newer PyTorch needs `onnxscript`, so it is pinned):

```
mkdir -p ~/yolo_export && docker run --rm -v ~/yolo_export:/w -w /w python:3.11-slim bash -c "apt-get update -qq && apt-get install -y -qq libgl1 libglib2.0-0 >/dev/null; pip install -q torch==2.4.1 torchvision==0.19.1 --index-url https://download.pytorch.org/whl/cpu; pip install -q ultralytics==8.3.40 onnx==1.17.0 onnxslim onnxruntime; yolo export model=yolov8n.pt format=onnx opset=12 simplify=True imgsz=832,1280 && mv yolov8n.onnx yolov8n_832x1280.onnx"
```

4. Copy `~/yolo_export/yolov8n_832x1280.onnx` (via the Mac) to the Nano's `~/ji/data/yolo/`, plus `nano_yolo.py`, `nano_detector.py` and `nano_run_detector.sh` to `~/ji/data/`. Then build the TensorRT engine on the Nano. It takes about 10 minutes and runs detached, so a dropped SSH connection does not stop it:

```
docker run -d --name yolo_build --runtime nvidia -v ~/ji/data:/jetson-inference/data dustynv/jetson-inference:r32.7.1 bash -c "cd /jetson-inference/data/yolo && /usr/src/tensorrt/bin/trtexec --onnx=yolov8n_832x1280.onnx --saveEngine=yolov8n_832x1280.fp16.engine --fp16 --workspace=1024 > build.log 2>&1"
```

### Every session

1. Nano: start the detector. It keeps running in the background, restarts after a reboot and reconnects by itself, so this is only needed once:

```
bash ~/ji/data/nano_run_detector.sh
```

2. Mac, in its own Terminal window, leave this running. It needs the Brev CLI logged in, as in section 10:

```
bash nano_tunnel.sh <NANO_USER>@<NANO_IP> <INSTANCE_NAME>
```

3. Isaac Sim: start everything with the Nano backend, or switch a running session:

```
detector_backend = "nano"; exec(open("/isaac-sim/start_people_detection.py").read())
switch_detector("nano")      # or switch_detector("brev") to go back to Faster R-CNN
```

`/isaac-sim/people_detector.log` should say `nano: connected, model yolov8n_832x1280`, then log fps and the round trip (about 250-300 ms). If the Nano is unreachable, the camera feed shows "Nano detector offline" and no people are reported. Nano log: `docker logs -f nano_detector`.

## 13. Kinect v1 people finder on the Jetson Nano

Kinect for Xbox 360 + its USB/12 V adapter (wall power), USB into the Nano. The green LED must be on; without 12 V the Nano logs `error -71` and no Kinect appears in `lsusb`.

### One-time setup (Nano)

```bash
sudo apt-get install -y cython3 python3-dev freeglut3-dev
```

libfreenect v0.7.5 is built from source into `~/.local` (no sudo). The apt cmake (3.10) is too old, so the build uses Kitware's cmake 3.27.9 unpacked in `~/tools`:

```bash
git clone --depth 1 --branch v0.7.5 https://github.com/OpenKinect/libfreenect.git ~/libfreenect
cd ~/libfreenect && mkdir build && cd build
~/tools/cmake-3.27.9-linux-aarch64/bin/cmake .. -DCMAKE_INSTALL_PREFIX=$HOME/.local -DBUILD_PYTHON3=ON \
  -DBUILD_PYTHON2=OFF -DBUILD_FAKENECT=OFF -DCMAKE_BUILD_TYPE=Release -DCYTHON_EXECUTABLE=/usr/bin/cython3
make -j4 && make install
```

The Python module cmake builds with Cython 0.26 is misnamed (`PyInit_cython0`); rebuild it by hand:

```bash
mkdir -p ~/libfreenect/pyfix && cd ~/libfreenect/pyfix
cp ../wrappers/python/freenect.cython0.pyx freenect.pyx
cython3 -3 -o freenect.c freenect.pyx
gcc -shared -fPIC -O2 -o freenect.so freenect.c -I/usr/include/python3.6m -I../wrappers/c_sync -I../include \
  -I$(python3 -c "import numpy;print(numpy.get_include())") -L$HOME/.local/lib -lfreenect_sync -lfreenect \
  -Wl,-rpath,$HOME/.local/lib
cp freenect.so ~/.local/lib/python3.6/site-packages/
```

USB permissions, and keep the webcam driver off the camera (then replug the Kinect):

```bash
sudo cp ~/libfreenect/platform/linux/udev/51-kinect.rules /etc/udev/rules.d/ && echo "blacklist gspca_kinect" | sudo tee /etc/modprobe.d/blacklist-kinect.conf && sudo rmmod gspca_kinect; sudo udevadm control --reload-rules
```

Copy `nano_kinect_people.py`, `nano_yolo.py` and `nano_run_kinect.sh` to `~/ji/data/` (the engine `yolo/yolov8n_416x640.fp16.engine` is already there).

### Every session

```bash
bash ~/ji/data/nano_run_kinect.sh          # on the Nano; restarts by itself, log: docker logs -f nano_kinect
```

Watch from the Mac: `ssh -N -L 8240:127.0.0.1:8240 a@128.235.239.242`, then open http://localhost:8240 (colour with boxes and distances | depth). Options after the engine: `--min-score 0.35`, `--scale 1.026` (depth correction), `--quiet`.

Quick checks without the detector (copy `kinect_measure.py` to the Nano first): `LD_LIBRARY_PATH=~/.local/lib python3 ~/kinect_measure.py LABEL` (depth at the image centre). If the Kinect is stuck (`Failed to fetch const shift`), stop the container, rerun, or replug the Kinect's USB.

### Live room map (Kinect -> Brev SLAM -> map)

Walk a room holding the Kinect + Nano; Brev tracks the camera with cuVSLAM and the map page shows the path and a dot per person sighting. Design: `docs/superpowers/specs/2026-11-24-kinect-room-map-design.md`.

1. **Brev** (map node, inside the Isaac container; Isaac Sim itself can stay stopped). Copy `kinect_link.py kinect_geometry.py kinect_map_state.py kinect_map_node.py kinect_map.html kinect_replay.py` to `/isaac-sim/` once, then:
   ```bash
   docker exec -d isim-isaac-sim-1 bash -c "bash /isaac-sim/run_vslam.sh /isaac-sim/kinect_map_node.py > /tmp/kmap.log 2>&1"
   ```
2. **Mac**, two terminals: the frame relay Nano -> Mac -> Brev, and the map page:
   ```bash
   bash nano_tunnel.sh a@128.235.239.242 zestful-amethyst-pike 8232
   ```
   ```bash
   ssh -F ~/.brev/ssh_config -o ControlMaster=no -N -L 8233:127.0.0.1:8233 zestful-amethyst-pike
   ```
3. **Nano** (copy `kinect_link.py` next to the detector once):
   ```bash
   bash ~/ji/data/nano_run_kinect.sh yolo/yolov8n_416x640.fp16.engine --brev 127.0.0.1:8232 --quiet
   ```
4. Open http://localhost:8233, hold the Kinect up facing into the room, click **New map**, hold still 2 s (levels the map from the Kinect's accelerometer), walk slowly.
   The map has two views (buttons top right, or `?view=simple` / `?view=detailed` in the address): **Radar** (default) = you at the centre facing up, one blip per tracked person with an arrow when they walk and a short trail, hollow ring = last seen (fades over 30 s); **Detailed** = walked path + every sighting dot. People are tracked in `kinect_people_tracks.py` (nearest match within 0.8 m, direction over ~1 s; copy it to `/isaac-sim/` with the other files).

Every walk is recorded to `/isaac-sim/kinect_walks/<date_time>/` (~1 MB/s while the Nano streams: stop the Nano container when done). Replay: `bash /isaac-sim/run_vslam.sh /isaac-sim/kinect_replay.py /isaac-sim/kinect_walks/<walk> --runs 3`.

Kinect USB drops: the whole Kinect sometimes disconnects (cable / plug tugged while walking: tape the cables). The detector reopens it by itself; if it loops on `watchdog: no Kinect frame`, stop the container, run `~/libfreenect/build/bin/freenect-camtest` until it prints frames, and start it again. USB power saving was turned off for the session with `echo on | sudo tee /sys/bus/usb/devices/*/power/control; echo -1 | sudo tee /sys/module/usbcore/parameters/autosuspend` (not permanent; it did not stop the drops).

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Viewer page loads, but the stream never connects after a restart | The instance got a new public IP | Step 4, Case B1 |
| The 24 people are missing from the scene | `people_static/` was not copied next to `drone_project.usd` | Step 4, Case B2 copy commands |
| Dashboard page does not load | The 8230 tunnel is not running | Section 11 step 1 |
| Dashboard says "no connection to the dashboard node" | Dashboard process not started or crashed | Rerun the start script (step 7); check `/isaac-sim/dashboard.log` |
| Dashboard shows nothing moving | Simulation not playing | Press Play and fly up |
| Page does not load at all | Firewall rules locked to an old IP | Redo step 2 from your current network |
| "Sign in request timed out" | Viewer has an old IP baked in, or the 49100 rule is wrong | Step 4 Case B1 (or rebuild with Case B2), and check the three rules |
| "No offer is received from remote" | Isaac Sim was still loading, or a stuck session | Close the tab, run `docker restart isim-isaac-sim-1` **once**, wait for a new "app ready", reconnect |
| "Waiting for stream..." for several minutes | UDP 47998 blocked, or Isaac Sim still loading | Check the log (step 5), then try your phone's hotspot |
| `nc -vz <IP> 49100` times out (Mac) | Network blocks the port | Use a different network or a phone hotspot, then redo step 2 |
| Drone or people missing in the scene | Container was recreated, or `people_static` was not copied | Re-run the `docker cp` commands in step 4, Case B2 |
| `Cannot reach Isaac Sim at 127.0.0.1:8226` | Python server extension is off, the tunnel is closed, or Isaac Sim restarted | Redo steps 2 to 4 of section 10 |
| `No module named 'mcp.server.fastmcp'` | mcp 2.x got installed | Run `pip install "mcp[cli]<2"` in the same Python |
| `Permission denied (publickey)` on SSH | The Mac has no Brev key | Run `brev login`, then `brev refresh` |
| `list_prims` fails with `GetAllDescendants` | Old copy of `isaac_mcp.py` | Replace it with the latest version |
| Camera feed says "Nano detector offline" | `nano_tunnel.sh` not running, or the Nano is off the network | Restart the tunnels (section 12); on the Nano check `docker logs nano_detector` and `ip link show eth0` (`NO-CARRIER` = cable or wall port) |

## Quick facts

- Instance: Brev, 1x L40S 48 GB, Ubuntu 22.04, Isaac Sim 6.0.0 container.
- Ports: 8210 (web viewer), 49100 (signaling), 47998 (video). Ports 8226 (Python server) and 8230 (dashboard) are localhost only, reached through SSH tunnels, and never exposed.
- Saved scene: `/isaac-sim/drone_project.usd` (inside the container) and `~/drone_project.usd` (on the instance disk). It needs `/isaac-sim/people_static/` next to it.
- Start everything: `exec(open("/isaac-sim/start_people_detection.py").read())` in the Script Editor, with the simulation stopped.
- Test the 49100 port from a Mac: `nc -vz <PUBLIC_IP> 49100`.
- Do not put access tokens or keys in this repo.
