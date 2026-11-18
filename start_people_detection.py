# start_people_detection.py -- one line to turn on keyboard flight + live people detection after opening the scene:
#   exec(open("/isaac-sim/start_people_detection.py").read())
# 0. drone_keyboard_flight.py: keyboard flight (only installed while the sim is stopped; its install must not run mid-play)
# 1. ros_rgb_publisher.py: replaces the black /rgb from Isaac Sim 6.0's built-in publisher with a working one, and
#    publishes /depth with the same stamps
# 2. run_people_detector.sh: starts the ROS 2 detector in the background (log: /isaac-sim/people_detector.log).
#    Backend: detector_backend = "brev" (Faster R-CNN on this GPU, default) or "nano" (YOLOv8n on the Jetson Nano; needs
#    nano_tunnel.sh on the Mac + nano_detector on the Nano, RUNBOOK.md "Jetson Nano"). Set it before exec'ing this file,
#    or switch later without restarting the rest: switch_detector("nano") / switch_detector("brev")
# 3. people_viewer.py: opens the "Drone People Detection" window
# 4. drone_state_publisher.py: drone/camera pose + true people positions for the dashboard, writes the floor plan
# 5. drone_autopilot.py: take off / land / go to a point / sweep the room, commanded from the dashboard
# 6. run_dashboard.sh: dashboard web page on http://127.0.0.1:8230/ (log: /isaac-sim/dashboard.log); tunnel 8230 to the Mac
# 7. run_vslam.sh: visual SLAM (cuVSLAM) in the background (log: /isaac-sim/vslam.log), if cuVSLAM is installed in
#    /isaac-sim/pylibs (see RUNBOOK.md)
# Run it again at any time; it restarts each part. Stop the detector with people_detector_proc.terminate().
import os, signal, subprocess
import omni.timeline

if omni.timeline.get_timeline_interface().is_stopped():
    exec(open("/isaac-sim/drone_keyboard_flight.py").read())
else:
    print("keyboard flight NOT (re)installed: stop the simulation and run this again to install it")

exec(open("/isaac-sim/ros_rgb_publisher.py").read())



def switch_detector(backend):
    """(Re)start the people detector with backend "brev" or "nano"."""
    global people_detector_proc, detector_backend
    assert backend in ("brev", "nano"), backend
    detector_backend = backend
    if "people_detector_proc" in globals() and people_detector_proc.poll() is None:
        os.killpg(people_detector_proc.pid, signal.SIGINT)
        people_detector_proc.wait(timeout=20)
    people_detector_proc = subprocess.Popen(["bash", "/isaac-sim/run_people_detector.sh"], start_new_session=True,
                                            env=dict(os.environ, DETECTOR=backend),
                                            stdout=open("/isaac-sim/people_detector.log", "w"), stderr=subprocess.STDOUT)
    print(f"people detector started, backend {backend} (log: /isaac-sim/people_detector.log)")


switch_detector(globals().get("detector_backend", "brev"))

exec(open("/isaac-sim/people_viewer.py").read())

exec(open("/isaac-sim/drone_state_publisher.py").read())      # writes the floor plan the dashboard reads at start
exec(open("/isaac-sim/drone_autopilot.py").read())            # needs drone_ctl and the floor plan
if "dashboard_proc" in globals() and dashboard_proc.poll() is None:
    os.killpg(dashboard_proc.pid, signal.SIGINT)
    dashboard_proc.wait(timeout=20)
dashboard_proc = subprocess.Popen(["bash", "/isaac-sim/run_dashboard.sh"], start_new_session=True,
                                  stdout=open("/isaac-sim/dashboard.log", "w"), stderr=subprocess.STDOUT)
print("dashboard started on http://127.0.0.1:8230/ (tunnel port 8230 to open it on the Mac)")

if "vslam_proc" in globals() and vslam_proc.poll() is None:
    os.killpg(vslam_proc.pid, signal.SIGINT)
    vslam_proc.wait(timeout=20)
if os.path.isdir("/isaac-sim/pylibs/cuvslam"):
    vslam_proc = subprocess.Popen(["bash", "/isaac-sim/run_vslam.sh"], start_new_session=True,
                                  stdout=open("/isaac-sim/vslam.log", "w"), stderr=subprocess.STDOUT)
    print("visual SLAM started (log: /isaac-sim/vslam.log)")
else:
    print("visual SLAM NOT started: cuVSLAM is not installed in /isaac-sim/pylibs (see RUNBOOK.md)")
print("people detection started: press Play, click the viewport, and fly up with I (~2.5-3 m) to see people")
print("keys: arrows = move, I/K = up/down, J/L = turn (or use the dashboard's buttons; any key takes back control)")
