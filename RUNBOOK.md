# Aerial Sentinel: Run Book

How to start the cloud instance, launch Isaac Sim, and open the project. Commands run in the Brev terminal (Instance page > **Open Notebook** > **Terminal**) unless marked "Mac".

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

**Case B: the IP changed (or the containers are not running).** Rebuild with the new IP. The viewer bakes the IP into its code at build time, so `--build` is required:

```
cd ~/IsaacSim
ISAACSIM_HOST=<NEW_IP> ISAAC_SIM_IMAGE=nvcr.io/nvidia/isaac-sim:6.0.0 \
  docker compose -p isim -f tools/docker/docker-compose.yml up -d --build --force-recreate
```

Then copy the project files back in, because a recreated container starts empty:

```
docker cp ~/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/assets/Robots/Iris isim-isaac-sim-1:/isaac-sim/Iris
docker cp ~/drone_project.usd isim-isaac-sim-1:/isaac-sim/drone_project.usd
```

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

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Page does not load at all | Firewall rules locked to an old IP | Redo step 2 from your current network |
| "Sign in request timed out" | Viewer has an old IP baked in, or the 49100 rule is wrong | Rebuild with step 4 Case B, and check the three rules |
| "No offer is received from remote" | Isaac Sim was still loading, or a stuck session | Close the tab, run `docker restart isim-isaac-sim-1` **once**, wait for a new "app ready", reconnect |
| "Waiting for stream..." for several minutes | UDP 47998 blocked, or Isaac Sim still loading | Check the log (step 5), then try your phone's hotspot |
| `nc -vz <IP> 49100` times out (Mac) | Network blocks the port | Use a different network or a phone hotspot, then redo step 2 |
| Iris model missing in the scene | Container was recreated | Re-run the two `docker cp` commands in step 4 |

## Quick facts

- Instance: Brev, 1x L40S 48 GB, Ubuntu 22.04, Isaac Sim 6.0.0 container.
- Ports: 8210 (web viewer), 49100 (signaling), 47998 (video).
- Saved scene: `/isaac-sim/drone_project.usd` (inside the container) and `~/drone_project.usd` (on the instance disk).
- Test the 49100 port from a Mac: `nc -vz <PUBLIC_IP> 49100`.
- Do not put access tokens or keys in this repo.
