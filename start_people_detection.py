# start_people_detection.py -- one line to turn on live people detection after opening the scene:
#   exec(open("/isaac-sim/start_people_detection.py").read())
# 1. ros_rgb_publisher.py: replaces the black /rgb from Isaac Sim 6.0's built-in publisher with a working one
# 2. run_people_detector.sh: starts the ROS 2 detector in the background (log: /isaac-sim/people_detector.log)
# 3. people_viewer.py: opens the "Drone People Detection" window
# Run it again at any time; it restarts each part. Stop the detector with people_detector_proc.terminate().
import os, signal, subprocess

exec(open("/isaac-sim/ros_rgb_publisher.py").read())

if "people_detector_proc" in globals() and people_detector_proc.poll() is None:
    os.killpg(people_detector_proc.pid, signal.SIGINT)
    people_detector_proc.wait(timeout=20)
people_detector_proc = subprocess.Popen(["bash", "/isaac-sim/run_people_detector.sh"], start_new_session=True,
                                        stdout=open("/isaac-sim/people_detector.log", "w"), stderr=subprocess.STDOUT)

exec(open("/isaac-sim/people_viewer.py").read())
print("people detection started: press Play and fly the drone up (~2.5-3 m) to see people")
