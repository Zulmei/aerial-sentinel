# Aerial Sentinel: Isaac Sim Setup Notes

Rebuild notes for the ENGR 423 drone project environment. Last updated Oct 12, 2026.

## What this is

A simulated drone (Pegasus Iris model) with a camera and lidar, flying over a crowd in Isaac Sim. Camera output is published to ROS 2, and Isaac ROS will detect and count people. A dashboard shows the count and a proximity radar.

## Environment

- **Cloud machine:** NVIDIA Brev, 1x L40S (48 GB), 8 CPUs, 147 GB RAM, Ubuntu 22.04, driver 565.57.01. Cost is about $1.79/hr running and about $0.03/hr stopped.
- **Isaac Sim:** 6.0.0 container (`nvcr.io/nvidia/isaac-sim:6.0.0`), launched with Docker Compose from the Isaac Sim GitHub repo.
- **Drone model:** Iris from the Pegasus Simulator repo.
- **Isaac ROS:** not set up yet. It needs driver 595+ and CUDA 13.2+ (check the current Getting Started page).

## Brev setup

1. Create an L40S instance in VM mode (pick one that says it can be stopped and restarted, with flexible ports).
2. Add firewall ports under **Access > Cloud Firewall Ports**, each with **Allow Only My IP**:
   - 8210 (web viewer)
   - 49100 (stream signaling)
   - 47998 (video stream)
3. Open the Notebook terminal, then run these checks:

```
nvidia-smi
lsb_release -a
docker run --rm --gpus all ubuntu:24.04 nvidia-smi
```

## Launch Isaac Sim

```
cd ~
git clone https://github.com/isaac-sim/IsaacSim.git   # first time only
cd ~/IsaacSim
PUBLIC_IP=$(curl -s ifconfig.me)
mkdir -p ~/docker/isaac-sim/{cache/main,cache/computecache,config,data,logs,pkg}
sudo chown -R 1234:1234 ~/docker
ISAACSIM_HOST=$PUBLIC_IP ISAAC_SIM_IMAGE=nvcr.io/nvidia/isaac-sim:6.0.0 \
  docker compose -p isim -f tools/docker/docker-compose.yml up -d
```

- Wait about 4 minutes. `docker logs isim-isaac-sim-1 --tail 5` should show "app ready".
- Open `http://<PUBLIC_IP>:8210` in **Chrome**, in a single tab.
- The public IP can change after a stop and start. Re-check it, and make sure the firewall rules still match your current IP.
- If the stream fails ("No offer is received from remote"), close all viewer tabs, run `docker restart isim-isaac-sim-1`, wait for "app ready", and reconnect.

## Drone model

```
cd ~
git clone --depth 1 https://github.com/PegasusSimulator/PegasusSimulator.git
docker cp PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/assets/Robots/Iris isim-isaac-sim-1:/isaac-sim/Iris
```

Re-run the `docker cp` line if the container is ever recreated (`compose down` then `up`).

## Scene

1. **File > Open**: `file:///isaac-sim/drone_project.usd` (the saved scene in this repo).
2. To start from scratch: add a Physics Scene and a Ground Plane, then **File > Add Reference** with `file:///isaac-sim/Iris/iris.usd`.
3. Sensors (from the Content browser, Isaac Sim > Sensors) sit under `iris/body` so they move with the drone: the Hesai XT32 lidar and the RSD455 camera.
4. Test props: Rubik's cube (Props), people (People folder).

## Saving

- The Save As dialog is unreliable. Use a `file:///` path, or run this in **Window > Script Editor**:

```python
import omni.usd
omni.usd.get_context().get_stage().Export("/isaac-sim/drone_project.usd")
```

- Copy the file out of the container after each save:

```
docker cp isim-isaac-sim-1:/isaac-sim/drone_project.usd ~/drone_project.usd
```

- The scene file is small (about 12 KB) because it only references the Iris model and NVIDIA's online assets.

## Known harmless errors

- PhysX "not allowed while simulation is running" messages (IMU and joints).
- `DirectorWindow` / `PlayerController` AttributeErrors from an animation extension.
- GLFW and "No windowing" warnings (headless server).
- Omniverse Cache Server not found.

## Next steps

1. Tools > Robotics > ROS 2 OmniGraphs: create the Clock graph and the Camera graph (point it at the RSD455 camera prim). Optionally add the RTX Lidar graph. Press Play to publish.
2. Check that topics exist. Test whether the Isaac Sim container can share networking with a ROS 2 container.
3. Add people to the scene, then animate the drone along a path over them.
4. Set up Isaac ROS detection on the camera stream.
5. Build the dashboard (people count and proximity radar).

## Housekeeping

- Stop the Brev instance whenever you pause.
- Never share access tokens or keys in this repo.
- Anyone who needs the viewer needs their own IP added to the firewall rules.
