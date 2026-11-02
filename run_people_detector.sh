#!/bin/bash
# run_people_detector.sh -- start people_detector_node.py inside the Isaac Sim container, using Isaac Sim's bundled
# ROS 2 (Jazzy) libraries and its PyTorch/OpenCV, so nothing has to be installed.
#   bash /isaac-sim/run_people_detector.sh            (foreground; Ctrl+C stops it)
J=/isaac-sim/exts/isaacsim.ros2.core/jazzy
export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$J/lib
export PYTHONPATH=$J/rclpy:/isaac-sim/extsDeprecated/omni.isaac.ml_archive/pip_prebundle:/isaac-sim/exts/omni.pip.compute/pip_prebundle:$PYTHONPATH
cd /tmp
exec /isaac-sim/python.sh -u /isaac-sim/people_detector_node.py
