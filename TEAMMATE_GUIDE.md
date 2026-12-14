# Aerial Sentinel: Teammate Guide (Working From Home)

> **Note:** This guide was written for the team during the course and is kept for reference. Steps like "tell the group chat" were for coordinating a shared cloud instance. To run the project yourself, start with [HANDOVER.md](HANDOVER.md).

This guide is for teammates who need to open and work on the Aerial Sentinel drone simulation from their own computer. You do **not** install Isaac Sim on your laptop. The simulation runs on a rented cloud GPU machine (a Brev instance), and you watch and control it through a web page in Chrome.

Read the whole guide once before your first session. After that, the **Quick checklist** at the end is enough.

> **New team or new cloud instance? Start with [HANDOVER.md](HANDOVER.md).** It explains what works, the costs, and how to build everything on a fresh Brev instance. This page assumes an instance that is already set up.

---

## 0. How this works (the 30-second version)

- One cloud computer (the Brev instance) runs Isaac Sim inside Docker containers.
- Your laptop only needs **Google Chrome** and an internet connection.
- You reach the simulation at `http://<PUBLIC_IP>:8210` in Chrome.
- The cloud computer has a firewall. You must allow **your own home internet address** through it, or the page will not load.
- The instance **costs about $1.79 per hour while running**, so it must be stopped when nobody is using it.

### Team rules (please follow these)

1. **Tell the group chat before you start or stop the instance.** Only one person should be using the viewer at a time. Two people editing the same scene will overwrite each other's work.
2. **Always stop the instance when you finish** (Section 9), unless a teammate says they are taking over right now.
3. **Never click Delete** on the instance. Deleting erases the disk and all the project files. Only the project owner does this, when the project is completely finished.
4. **Always back up your work** (Section 8) before you stop the instance.
5. **Never put passwords, tokens, or keys** in the GitHub repo, in screenshots, or in the group chat.
6. **Never open port 8226** in the firewall (see the optional Section 10).

---

## 1. What you need before your first session

| Item | Notes |
|---|---|
| Google Chrome | Other browsers may not stream the simulation correctly. |
| A Brev account with access to the project instance | Ask whoever owns the Brev organization to invite you. A new team with no instance yet creates its own Brev account and follows [HANDOVER.md](HANDOVER.md) to build one. |
| The instance name | Shown on the Brev **Compute** page, or with `brev ls` on your laptop. |
| Access to the GitHub repo | https://github.com/Zulmei/aerial-sentinel (ask the repo owner to add you to push). You will download and upload `drone_project.usd` here. |
| A stable internet connection | Home Wi-Fi is fine. A very restrictive network (school, workplace, some public Wi-Fi) may block the ports. A phone hotspot is the fallback. |

Terminal commands in this guide are typed in the **Brev terminal in your browser** (not on your own computer), so it works the same on Windows, Mac, and Linux.

How to open the Brev terminal: Brev **Compute** page > open the instance > **Open Notebook** > **Terminal**.

---

## 2. Start the instance

1. Post in the group chat: "Starting the instance."
2. Go to the Brev **Compute** page and open the instance.
3. Look at the credit balance in the top bar. If it is very low, tell the group before continuing.
4. Click **Start**.
5. Wait until the status says **Running**.

---

## 3. Set the firewall rules for YOUR network

The firewall rules are locked to one internet address (IP). If your home network is different from the last person's, the viewer will not load for you until you redo them. **Every person who needs the viewer must do this from their own network.** Redo it any time you switch networks (home, school, hotspot).

1. On the instance page, open the **Access** tab.
2. Under **Cloud Firewall Ports**, click **Revoke Port** on each of these: **8210**, **47998**, and **49100**.
3. Then, for each of those three ports:
   - Type the port number.
   - Set the dropdown to **Allow Only My IP**.
   - Click **Expose Port**.

What the ports are for:

| Port | Purpose |
|---|---|
| 8210 | The web page (viewer) |
| 49100 | Signaling (starts the stream) |
| 47998 | Video stream |

> Do this from the same computer and network you will use to view the simulation. "My IP" means the network you are on right now.

---

## 4. Get the instance's public IP address

In the Brev terminal:

```
curl -s ifconfig.me; echo
```

- Write the number down. This is your `<PUBLIC_IP>`.
- If the output is blank, wait 30 seconds and run it again.
- **The IP can change every time the instance starts.**

---

## 5. Launch Isaac Sim

In the Brev terminal:

```
cd ~/IsaacSim
docker ps -a
```

### Case A: containers are running AND the IP is the same as last time

Nothing to rebuild. Skip to Section 6. (Ask the group chat what the last IP was if you are not sure.)

### Case B1: the containers are running, but the IP changed (quick fix)

The stream still points at the old IP. This script fixes it in place without restarting anything (the scene stays open, no files need copying back). It needs the project files in `~/aerial-sentinel` on the instance (see Case B2):

```
bash ~/aerial-sentinel/fix_stream_ip.sh --check
bash ~/aerial-sentinel/fix_stream_ip.sh
```

The first line only shows the IPs in use; the second switches to the instance's current IP. Then hard-refresh the viewer tab (Ctrl+Shift+R, or Cmd+Shift+R on a Mac). Go on to Section 6.

### Case B2: the containers are not running (or Case B1 did not help)

The viewer has the IP written into its code when it is built, so it **must be rebuilt** with the new IP. Replace `<NEW_IP>` with the number from Section 4:

```
cd ~/IsaacSim
ISAACSIM_HOST=<NEW_IP> ISAAC_SIM_IMAGE=nvcr.io/nvidia/isaac-sim:6.0.0 \
  docker compose -p isim -f tools/docker/docker-compose.yml up -d --build --force-recreate
```

Rebuilding creates a fresh, empty container, so you must copy the project files back in. First put the latest files from the GitHub repo in `~/aerial-sentinel` on the instance (`git pull` if it is a clone, or upload them through JupyterLab), then:

```
cd ~/aerial-sentinel
for f in drone_project.usd *.py *.sh *.html; do docker cp "$f" isim-isaac-sim-1:/isaac-sim/; done
```

The 24 people load from NVIDIA's public asset server, so the instance needs internet access when the scene opens. The Iris drone is saved inside `drone_project.usd`, so nothing from PegasusSimulator has to be copied.

**Optional check** that the viewer has the right IP. The first command should print a file name. The second should print nothing (replace `<OLD_IP>` with the previous IP):

```
docker exec isim-web-viewer-1 grep -rl "<NEW_IP>" /app/dist
docker exec isim-web-viewer-1 grep -rl "<OLD_IP>" /app/dist
```

---

## 6. Wait for Isaac Sim to finish loading

```
docker logs isim-isaac-sim-1 2>&1 | grep -E "app ready|Streaming App is loaded"
```

- Wait until a **new** "app ready" line appears. This takes about 30 seconds to 4 minutes. The first launch after a rebuild is the slowest.
- Run the command again every so often until you see it.
- "Healthy" in `docker ps` appears **earlier** than "app ready". Do not go by that.
- Repeating **OmniHub warnings are harmless**. Ignore them.

---

## 7. Open the viewer

1. In **Chrome**, go to:

   ```
   http://<PUBLIC_IP>:8210
   ```

2. Use **`http`**, not `https`.
3. Use **only one tab**. Extra tabs can break the stream.
4. Wait up to a minute for the Isaac Sim window to appear.

### Open the project

In Isaac Sim choose **File > Open** and enter:

```
file:///isaac-sim/drone_project.usd
```

### Start flying and detecting people

Make sure the simulation is **stopped** (square Stop button), then open **Window > Script Editor** and run:

```python
exec(open("/isaac-sim/start_people_detection.py").read())
```

This sets up keyboard flight, the people detector, the "Drone People Detection" window and the dashboard (Section 12). Then press **Play**, click once inside the 3D view, and fly:

| Key | Action |
|---|---|
| Arrow keys | forward / back / sideways |
| I / K | up / down |
| J / L | turn left / right |

People show up with green boxes and distances from about 2.5 to 3 m up. The ceiling is at about 3.4 m, so don't go much higher. To restart everything, press Stop and run the line again.

---

## 8. Save and back up your work

The normal **Save As** dialog is unreliable here. Use the script method instead.

### Step 1: Save inside Isaac Sim

Open **Window > Script Editor** and run:

```python
import omni.usd
omni.usd.get_context().get_stage().Export("/isaac-sim/drone_project.usd")
```

### Step 2: Copy the file out of the container

In the Brev terminal:

```
docker cp isim-isaac-sim-1:/isaac-sim/drone_project.usd ~/drone_project.usd
```

### Step 3: Download it and upload it to GitHub

1. In the JupyterLab file browser, find `drone_project.usd`.
2. Right-click it and choose **Download**.
3. Upload that file to the project's GitHub repo.
4. Tell the group chat you pushed a new version, so the next person knows which one is latest.

> Back up **before** any big change and **before** stopping the instance. If you rebuild the container (Section 5, Case B), any unsaved work inside it is lost.

---

## 9. Shut down

1. Finish the backup in Section 8.
2. Close the viewer tab in Chrome.
3. On the Brev **Compute** page, click **Stop** and confirm the status changes to **Stopped**.
4. A stopped instance costs only about $0.03/hr (for the disk).
5. Post in the group chat: "Instance stopped, latest scene is on GitHub."

Do **not** click **Delete**.

---

## 10. Optional: control the scene with Claude Code (advanced)

Most teammates can skip this. It lets Claude Code build or change the live scene by sending Python to Isaac Sim through a small wrapper script (`isaac_mcp.py`). The steps in this section run in a **Mac Terminal**, not the Brev terminal. The run book is written for a Mac; Windows users should ask the project owner before attempting it.

### One-time setup (Mac)

Paste one command at a time:

```
brew install brevdev/homebrew-brev/brev
brev login
brev refresh
python3 -m venv ~/isaac-mcp-venv
~/isaac-mcp-venv/bin/pip install "mcp[cli]<2"
```

- The `<2` matters. The script is written for version 1 of the `mcp` library.
- Keep `isaac_mcp.py` in a folder named `~/aerial-sentinel/`, then register it from that folder:

```
claude mcp add --transport stdio isaac-sim -- ~/isaac-mcp-venv/bin/python ~/aerial-sentinel/isaac_mcp.py
```

### Every session

1. Finish Sections 2 to 7 so Isaac Sim is running and the scene is open.
2. The Python server extension (`isaacsim.code_editor.python_server`) switches on automatically once it has been set to **Autoload**. On a new instance it is not: turn it on in **Window > Extensions** and tick **Autoload** ([HANDOVER.md](HANDOVER.md), step 5).
3. In the Brev terminal, check it is listening (you should see a line on `127.0.0.1:8226`):

   ```
   sudo ss -ltnp | grep 8226
   ```

4. On the Mac, after any stop and start, run `brev refresh` first. Then open the tunnel in its **own Terminal window** and leave it open:

   ```
   ssh -F ~/.brev/ssh_config -o ControlMaster=no -N -L 8226:127.0.0.1:8226 <INSTANCE_NAME>
   ```

   It prints nothing while it works. `brev ls` shows the instance name.

5. On the Mac, test the tunnel and the wrapper:

   ```
   nc -vz 127.0.0.1 8226
   cd ~/aerial-sentinel
   ~/isaac-mcp-venv/bin/python -c "import isaac_mcp; print(isaac_mcp.list_prims('/World', 5))"
   ```

6. In a new Terminal window, start Claude Code from the project folder:

   ```
   cd ~/aerial-sentinel
   claude
   ```

   - Do **not** repeat `claude mcp add`. The registration is already saved.
   - If you see `401` or `OAuth access token is invalid`, type `/login` and sign in again.

7. Type `/mcp`. `isaac-sim` should say `connected` with 3 tools: `run_python`, `list_prims`, `save_scene`. Other entries marked "needs authentication" can stay unconnected.
8. Start with a read-only request, for example: "Use the isaac-sim tools to list the prims under /World/iris." Claude Code asks for approval before each tool call. **Read the code before you approve it.**
9. Before bigger changes, ask Claude Code to "Call save_scene", then back up with:

   ```
   docker cp isim-isaac-sim-1:/isaac-sim/drone_project.usd ~/drone_project.usd
   ```

### Closing out

1. Ask Claude Code to "Call save_scene", then copy the file out with the `docker cp` command above.
2. Download `drone_project.usd` from JupyterLab and upload it to GitHub.
3. Type `/exit` in Claude Code and press Ctrl+C in the tunnel window.
4. Stop the Brev instance (Section 9).

### Safety rules for this section

- **Never** open port 8226 in the Brev firewall. It runs arbitrary Python inside Isaac Sim and has no login. It must stay on localhost and be reached only through the tunnel.
- Back up the scene before any big change, and keep Claude Code's tool approvals turned on.
- Claude Code sees text only, not the 3D view. Describe what you see using prim names.

---

## 11. Optional: the real Tello drone

If you are also testing on the physical Tello drone at home:

- Charge the battery first. A blinking blue light means charging; solid blue means fully charged.
- Always fly with the **propeller guards on**.
- Press the power button. The status light should cycle red, green, and blue. Then join the Wi-Fi network named `TELLO-XXXXX` from your computer. The drone powers off if no connection is made within 20 seconds, or if it sits connected for over 60 seconds without any movement.
- Your computer will have **no internet** while connected to the drone's Wi-Fi. That is normal.
- Do not take off if the Tello app warns that the environment is too dark. The drone holds position using a downward camera, which works poorly over plain single-color floors, shiny or reflective surfaces, very dark rooms, and repeating tile patterns.
- To fly it from Python, use the `LocoDroneT` module: `setup()`, `drone_scan()`, `drone_connect()`, then commands such as `drone_takeoff()`, `drone_move()`, and `drone_land()`.
- If you get a **"No valid imu"** error: remove and reinsert the battery, power on, wait for the LEDs to flash, then hold the power button for 5 seconds until the light turns off and flashes yellow (factory reset). Reconnect to the drone's Wi-Fi. If it persists, run the IMU calibration.
- If the drone turns off a few seconds after powering on, the battery is probably too low. Charge it.

---

## 12. Optional: open the dashboard

The dashboard is a web page with a map of the room (the drone, what its camera sees, the people it has found), the camera feed with boxes, live numbers and a distance chart. The start command in Section 7 runs it on the instance. For safety it is not exposed to the internet, so you reach it through a tunnel from your computer.

You need the Brev CLI on your computer, signed in (Section 10's one-time setup, first three lines: install, `brev login`, `brev refresh`). You do not need the Claude Code parts.

1. In a terminal on your computer, run this and leave it open (it prints nothing while it works):

   ```
   ssh -F ~/.brev/ssh_config -o ControlMaster=no -N -L 8230:127.0.0.1:8230 <INSTANCE_NAME>
   ```

2. In Chrome, open http://localhost:8230
3. Press **Play** in Isaac Sim and fly over the people. The top right says "live" while detections arrive.

---

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Page does not load at all | Firewall rules locked to an old IP (not yours) | Redo Section 3 from your current network |
| "Sign in request timed out" | Viewer has an old IP built in, or the 49100 rule is wrong | Section 5 Case B1 (or rebuild with Case B2), and recheck all three firewall rules |
| "No offer is received from remote" | Isaac Sim was still loading, or a stuck session | Close the tab. Run `docker restart isim-isaac-sim-1` **once**. Wait for a new "app ready" line. Reconnect |
| "Waiting for stream..." for several minutes | Video port 47998 blocked, or Isaac Sim still loading | Check the log (Section 6), then try your phone's hotspot |
| Viewer page loads, but the stream never connects after the instance restarted | The instance got a new IP | Section 5, Case B1 |
| Drone or the 24 people missing in the scene | Container was recreated, or NVIDIA's asset server was unreachable | Re-run the `docker cp` commands in Section 5, Case B2 |
| Dashboard page does not load | The 8230 tunnel is not running | Section 12 step 1 |
| Dashboard says "no connection to the dashboard node" | The dashboard was not started | Run the start command in Section 7 again (with the simulation stopped) |
| Scene is old or missing my changes | Someone else saved over it, or the container was rebuilt | Download the latest `drone_project.usd` from GitHub, upload it to the instance, and `docker cp` it in |
| `Cannot reach Isaac Sim at 127.0.0.1:8226` (Section 10) | Python server extension is off, the tunnel is closed, or Isaac Sim restarted | Redo Section 10 steps 2 to 4 |
| `No module named 'mcp.server.fastmcp'` (Section 10) | Version 2 of `mcp` got installed | Run `pip install "mcp[cli]<2"` in the same Python |
| `Permission denied (publickey)` on SSH (Section 10) | The Mac has no Brev key | Run `brev login`, then `brev refresh` |

If a network keeps blocking the ports, test from a Mac with `nc -vz <PUBLIC_IP> 49100`. A timeout means the network blocks it. Switch to a phone hotspot and redo Section 3.

---

## Quick facts

- Instance: Brev, 1x L40S 48 GB GPU, Ubuntu 22.04, Isaac Sim 6.0.0 container.
- Ports: 8210 (web viewer), 49100 (signaling), 47998 (video). Ports 8226 (Python server) and 8230 (dashboard) are localhost only, reached through tunnels, and never exposed.
- Start flying and detection: `exec(open("/isaac-sim/start_people_detection.py").read())` in the Script Editor, simulation stopped.
- Dashboard: tunnel port 8230 (Section 12), then http://localhost:8230
- Saved scene: `/isaac-sim/drone_project.usd` (inside the container) and `~/drone_project.usd` (on the instance disk).
- Running cost: about $1.79/hr. Stopped cost: about $0.03/hr.
- Viewer address: `http://<PUBLIC_IP>:8210` (http, one Chrome tab).

## Quick checklist (after you have done it once)

1. [ ] Tell the group chat you are starting.
2. [ ] Brev: **Start** the instance, wait for **Running**.
3. [ ] Revoke and re-add ports 8210, 47998, 49100 with **Allow Only My IP**.
4. [ ] Get the IP: `curl -s ifconfig.me; echo`
5. [ ] `cd ~/IsaacSim` then `docker ps -a`. If the IP changed: `bash ~/aerial-sentinel/fix_stream_ip.sh` (Case B1), or rebuild and re-copy the files (Case B2).
6. [ ] Wait for a new "app ready" in the logs.
7. [ ] Chrome, one tab: `http://<PUBLIC_IP>:8210`
8. [ ] File > Open: `file:///isaac-sim/drone_project.usd`, then run the start command (Section 7) and press Play.
9. [ ] Work. Export with the Script Editor every so often.
10. [ ] Back up: `docker cp` out, download from JupyterLab, upload to GitHub.
11. [ ] **Stop** the instance (never Delete). Tell the group chat.
