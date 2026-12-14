# Handover: start here

Read this page first, then [ARCHITECTURE.md](ARCHITECTURE.md) and [FUTURE_WORK.md](FUTURE_WORK.md).

The project finds people with a camera, measures how far away they are, and puts them on a live map. It exists twice: as a **simulated drone** in Isaac Sim, and as a **handheld unit** (Kinect v1 and Jetson Nano) that you carry through a room.

The older docs ([README](README.md), [RUNBOOK](RUNBOOK.md), [TEAMMATE_GUIDE](TEAMMATE_GUIDE.md), [ROADMAP](ROADMAP.md), [NOTES](NOTES.md)) cover day-to-day use of an instance that is already set up. Where they disagree with this page, use this page.

## What works, and what does not

"Worked" means the project's notes from November 2026 say so. Nothing was re-run for this page.

| Part | State |
|---|---|
| Simulated drone: detection, dashboard, autopilot, visual SLAM | Worked. Finds about 60 to 85% of visible people per frame. SLAM is 25 to 28 cm off on average. |
| Jetson Nano as the simulation's detector | Worked, one measured pass |
| Handheld map, one person | Worked live on 24 November 2026. Two walks ended 11 and 12 cm from their start. On the final hallway walk (December 2026) no frames were lost, SLAM closed the loop seven times, and a seated person stayed in one cluster about 20 to 25 cm across. |
| Replay of recorded walks | Runs, but one walk ends about 1.4 m off. Fix in `aerial-sentinel-v2`, tested on simulated walks. |
| Lasting person numbers and a people count | Built and tested in `aerial-sentinel-v2`: unit tests and a simulated three-person walk that counted 3 people. `main` has a simpler tracker for the map's radar view (`kinect_people_tracks.py`, 8 December 2026). |
| Accuracy of people's positions on the handheld map | **Never measured** |
| Real drone, flight controller, serial link | **Designed, never built or flown.** The design is not included here. |

## Cost warning

**When the credits ran out, the instance was deleted.** This happened in December 2026: the old instance and everything on it, including the recorded walks, were lost, and the project was rebuilt on a new instance with the steps below.

1. Check the credit balance before every session. Running costs about $1.79 an hour.
2. Back up new walks **the same day**: [Back up and shut down](#back-up-and-shut-down).
3. After clicking Stop, wait until the status says **STOPPED**. A stopped instance still costs about $0.03 an hour, or $22 a month.

Prices are from the old notes; the instance's page shows today's.

## Branches

| Branch | What is in it |
|---|---|
| `main` | The project as it was on 8 December 2026, plus these handover pages. Base of all others. |
| `aerial-sentinel-v2` | `main` + a fix for the jump guard (`JUMP_GUARD.md`) + lasting person numbers (`TRACKER.md`) |
| `aerial-sentinel-v2-mono` | v2 + an evaluation of depth from a single camera (`EVAL.md` on that branch) |
| `enhancement-proposals` | The first copy of this handover documentation, with the [tracker](https://github.com/Zulmei/aerial-sentinel/blob/aerial-sentinel-v2/TRACKER.md), [jump guard](https://github.com/Zulmei/aerial-sentinel/blob/aerial-sentinel-v2/JUMP_GUARD.md) and [single-camera](https://github.com/Zulmei/aerial-sentinel/blob/aerial-sentinel-v2-mono/EVAL.md) notes |

## Placeholders

Addresses and logins are left out on purpose. `<PUBLIC_IP>` is what `curl -s ifconfig.me` prints on the instance, and can change at every start. `<INSTANCE_NAME>` is in `brev ls` on your laptop. `<REPO_URL>` is under **Code** on GitHub. `<DATE>` is the date in the backup's name. `<NANO_USER>` and `<NANO_IP>` are the Nano's login name and network address (`whoami` and `hostname -I` on the Nano).

## Ports

Open only **8210, 49100 and 47998** in Brev's firewall, each with **Allow Only My IP**. Everyone who uses the viewer adds their own rule.

**Never open these publicly.** None has a login. Reach them through an SSH tunnel.

- **8226**, Isaac Sim's Python server: **anyone who reaches it can run any code.**
- 8230, drone dashboard: watch and fly the simulated drone.
- 8231 and 8232, frames to and from the Nano: send false data.
- 8233, Kinect map page, and 8240, the Nano's own view: **live video of real people.**

## Rebuild on a fresh Brev instance

These steps match how the project was rebuilt on a new instance on 7 December 2026 (about 25 minutes plus downloads), including the two fixes marked **Fix** below. Plan half a day anyway, and correct this page as you go. If the old instance still exists, back it up first. Run everything in the instance's terminal (**Open Notebook > Terminal**).

### 1. Create the instance

Choose 1x L40S (48 GB), Ubuntu 22.04, VM mode, one that can be **stopped and restarted** and has **flexible ports**. Open the three ports above. Then run `nvidia-smi` and write down the driver version: NVIDIA tested Isaac Sim 6.0.0 with 580.95.05; the instances we used had 565.

**Fix: containers fail with "unresolvable CDI devices".** On the driver-565 instance, `nvidia-ctk cdi generate` crashed and Docker's NVIDIA runtime was set to CDI mode, so no container could start. Switch the runtime to legacy mode, then restart Docker:

```bash
sudo cp /etc/nvidia-container-runtime/config.toml /etc/nvidia-container-runtime/config.toml.bak
sudo sed -i 's/^mode = .*/mode = "legacy"/' /etc/nvidia-container-runtime/config.toml
grep '^mode' /etc/nvidia-container-runtime/config.toml
sudo systemctl restart docker
```

- `grep` must print `mode = "legacy"`. Only do this if `docker compose up` (next step) fails with the CDI error.

### 2. Start Isaac Sim 6.0.0

```bash
cd ~
git clone --depth 1 --branch v6.0.0 https://github.com/isaac-sim/IsaacSim.git ~/IsaacSim
mkdir -p ~/docker/isaac-sim/{cache/main,cache/computecache,config,data,logs,pkg} ~/.cache/ov/hub
sudo chown -R 1234:1234 ~/docker ~/.cache/ov/hub
cd ~/IsaacSim
export ISAACSIM_HOST=$(curl -s ifconfig.me)
export ISAAC_SIM_IMAGE=nvcr.io/nvidia/isaac-sim:6.0.0
echo "$ISAACSIM_HOST $ISAAC_SIM_IMAGE"
docker compose -p isim -f tools/docker/docker-compose.yml up -d --build
docker logs isim-isaac-sim-1 2>&1 | grep -E "app ready|Streaming App is loaded"
```

- `git clone --branch v6.0.0` gets NVIDIA's compose file. **Keep the tag:** the old docs left it out, and the default branch is newer.
- `mkdir` and `chown` make the data folders and give them to user 1234, the user inside the container.
- The `export` lines set the public address and the image. `echo` shows both; if the address is empty, repeat.
- `docker compose` starts Isaac Sim and the viewer. `-p isim` gives the container names the project's scripts expect.
- `docker logs` shows when loading is done. Repeat until a line appears (up to about 4 minutes, longer the first time).

Set both variables every time you run `docker compose up`. Other values recreate the container, and **everything copied into it, including recorded walks, is deleted with it.** "Case B2" in the RUNBOOK does the same: back up first.

### 3. Copy the project in

```bash
cd ~
git clone <REPO_URL> ~/aerial-sentinel
cd ~/aerial-sentinel
for f in drone_project.usd *.py *.sh *.html; do docker cp "$f" isim-isaac-sim-1:/isaac-sim/; done
docker exec isim-isaac-sim-1 ls /isaac-sim/drone_project.usd /isaac-sim/kinect_map.html
```

- `git clone` downloads `main`. For the person numbers, run `git switch aerial-sentinel-v2` before copying.
- The `for` line copies the scene, people, scripts and web pages. **The old docs left out `kinect_map.html`**, and the map page does not load without it.
- `ls` checks that the files arrived. The 24 people load from NVIDIA's public asset server, so the instance needs internet access when the scene opens.

The old docs also copy an Iris model from PegasusSimulator. That is not needed; the drone is in the scene file.

### 4. Install cuVSLAM

Run the block in [RUNBOOK](RUNBOOK.md) section 7. Compare the checksum it prints with the one in its comment. The `cp312` in the file name matters: the container has Python 3.12. After the container is recreated, repeat its last two lines.

### 5. Set the Python server to Autoload

`fix_stream_ip.sh` needs the server on port 8226. **Fix:** on a fresh install it does not start by itself. The setting is saved in `~/docker/isaac-sim/data/Kit/Isaac-Sim Streaming/6.0/user.config.json` (under `persistent.app.exts.enabled`), on the host, so it survives later container rebuilds. Open `http://<PUBLIC_IP>:8210` in Chrome, then **Window > Extensions**. Search for `isaacsim.code_editor.python_server`, switch it on, and tick **Autoload**. Then check it:

```bash
cd ~
docker restart isim-isaac-sim-1
sudo ss -ltnp | grep 8226
```

- `docker restart` restarts Isaac Sim; its files stay. Wait for "app ready" again.
- `ss` must show `127.0.0.1:8226`. If it shows `0.0.0.0` or `*`, switch the extension off.

## Run the simulation

One user at a time. Check first that nobody else is using the instance.

1. On Brev, check the credits, click **Start**, and add the three firewall rules again for your network.
2. Check the address, in the instance's terminal:

```bash
cd ~/aerial-sentinel
docker ps -a
bash fix_stream_ip.sh --check
bash fix_stream_ip.sh
```

- `docker ps -a` should list `isim-isaac-sim-1` and `isim-web-viewer-1`, both `Up`.
- `--check` shows the addresses in use. The last line sets them all to the current one, and is only needed if they differ.

3. Open `http://<PUBLIC_IP>:8210` in **one** Chrome tab (`http`, not `https`).
4. **File > Open**, enter `file:///isaac-sim/drone_project.usd`, and keep the simulation **stopped**.
5. In **Window > Script Editor**, run `exec(open("/isaac-sim/start_people_detection.py").read())`. It starts everything.
6. Press **Play**, click in the 3D view, and hold **I** to climb to about 2.7 m. Arrow keys move, **I/K** up and down, **J/L** turn.
7. For the dashboard, open the tunnel from [RUNBOOK](RUNBOOK.md) section 11 on your laptop, then `http://localhost:8230`. After each restart of the instance, run `brev refresh` first.

Problems: [RUNBOOK](RUNBOOK.md), Troubleshooting.

## Run the handheld Kinect map

**Ask everyone in the room first.** Recording starts with the first frame.

**The Nano must be set up.** The Jetson Nano used for the handheld unit already is. For a new one, follow [RUNBOOK](RUNBOOK.md) sections 12 (setup) and 13, with two corrections: also export and build the engine at `imgsz=416,640`, and **add `kinect_link.py` to the files you copy to the Nano**:

```bash
cd ~/aerial-sentinel
scp nano_kinect_people.py nano_yolo.py kinect_link.py nano_run_kinect.sh <NANO_USER>@<NANO_IP>:ji/data/
```

- `scp` copies the detector and the link code. Without `kinect_link.py` the detector does not start.

**1. Instance:** start the map node (Isaac Sim does not have to play).

```bash
cd ~
docker exec -d isim-isaac-sim-1 bash -c "bash /isaac-sim/run_vslam.sh /isaac-sim/kinect_map_node.py > /tmp/kmap.log 2>&1"
docker exec isim-isaac-sim-1 tail -n 5 /tmp/kmap.log
```

- The first line starts the node in the background. On v2, use `kinect_map_tracks.py` instead for person numbers.
- `tail` should show `waiting for the Nano on 127.0.0.1:8232`.

**2. Laptop:** open two tunnels, each in its own window. The laptop must stay awake and reach both machines with SSH keys.

```bash
cd ~/aerial-sentinel
bash nano_tunnel.sh <NANO_USER>@<NANO_IP> <INSTANCE_NAME> 8232
```

- `nano_tunnel.sh` passes frames from the Nano to the cloud. The Nano and instance are required; the port defaults to 8231.
- In the second window, run `ssh -F ~/.brev/ssh_config -o ControlMaster=no -N -L 8233:127.0.0.1:8233 <INSTANCE_NAME>`. It prints nothing, and brings the map page to `http://localhost:8233`.

**3. Nano:** plug the Kinect into its 12 V adapter (green light on) and the Nano's USB, tape the cables, then:

```bash
cd ~/ji/data
bash nano_run_kinect.sh yolo/yolov8n_416x640.fp16.engine --brev 127.0.0.1:8232 --quiet
```

- `nano_run_kinect.sh` starts the detector. It restarts by itself, even after a reboot, until you remove it.

**4. Walk:** hold the Kinect level, facing into the room. Click **New map**, hold still for 2 seconds, then walk and turn slowly. Stay 0.6 m or more from surfaces. People are measured from about 0.5 to 4.5 m.

## Back up and shut down

**1. Nano:** run `docker rm -f nano_kinect nano_detector`. It stops both detectors; an error that one does not exist is fine. Without it, recording goes on at about 1 MB a second.

**2. Instance:** copy walks and scene out of the container. If you changed the scene, save it first with [RUNBOOK](RUNBOOK.md) section 8.

```bash
cd ~
mkdir -p ~/backup
docker cp isim-isaac-sim-1:/isaac-sim/kinect_walks ~/backup/
docker cp isim-isaac-sim-1:/isaac-sim/drone_project.usd ~/backup/
tar -czf ~/backup_$(date +%F).tgz -C ~ backup
sha256sum ~/backup_$(date +%F).tgz
```

- The `docker cp` lines copy the walks and the scene. The first fails if there are no walks; go on.
- `tar` packs them into one dated file, and `sha256sum` prints its checksum.

**3. Laptop:** download and compare.

```bash
cd ~
scp -F ~/.brev/ssh_config <INSTANCE_NAME>:backup_<DATE>.tgz .
sha256sum backup_<DATE>.tgz
```

- `scp` downloads the file. The checksum must match (on a Mac: `shasum -a 256`). Then put it in private storage, **never in Git**.

**4. Brev:** click **Stop**, never Delete. **Wait until the status says STOPPED.**

## First week for a new user

Two to three hours a day, about six hours of cloud time in total.

| Day | Do | Done when |
|---|---|---|
| 1 | Get access to GitHub and Brev. Read the four handover files. Run the tests (below). Do not start the instance. | You can say what costs money and which port must stay closed |
| 2 | Run the simulation, fly by hand, then **Take off** and **Sweep the room** on the dashboard. Shut down. | The instance's status says STOPPED |
| 3 | Change `SCORE_MIN` in `people_detector_node.py`, copy the file into the container, run `switch_detector("brev")` in the Script Editor, sweep twice per value, compare. Put it back. | You know if the change is larger than the noise |
| 4 | Make a handheld map, or read `MapState.on_frame` in `kinect_map_state.py` next to its tests. | The walk is backed up, or you can explain the jump guard |
| 5 | Fix something small on a branch, for example a wrong code comment. Pick work from [FUTURE_WORK.md](FUTURE_WORK.md). | A pull request is open |

```bash
cd ~/aerial-sentinel
python3 -m venv ~/sentinel-venv
~/sentinel-venv/bin/pip install numpy matplotlib opencv-python-headless
for t in tests/test_*.py; do ~/sentinel-venv/bin/python "$t" || echo "FAILED: $t"; done
```

- `venv` and `pip` make a Python environment outside the repo with what the tests need.
- The `for` line runs all tests. No GPU is needed. Any `FAILED` line means something broke.

## Still to settle

Access to the repo and to Brev, with enough credits. The Nano's login and address, and a new login for it. Which walks exist (the Jetson Nano used for the handheld unit should hold copies). A copy of the real drone's design, which is not included here.
