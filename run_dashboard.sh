#!/bin/bash
# run_dashboard.sh -- start dashboard_node.py inside the Isaac Sim container, using Isaac Sim's bundled ROS 2 (Jazzy)
# libraries and its OpenCV, so nothing has to be installed. Serves http://127.0.0.1:8230/ (tunnel that port to the Mac).
#   bash /isaac-sim/run_dashboard.sh            (foreground; Ctrl+C stops it)
J=/isaac-sim/exts/isaacsim.ros2.core/jazzy
export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$J/lib
export PYTHONPATH=$J/rclpy:/isaac-sim/exts/omni.pip.compute/pip_prebundle:$PYTHONPATH
cd /tmp
exec /isaac-sim/python.sh -u /isaac-sim/dashboard_node.py
