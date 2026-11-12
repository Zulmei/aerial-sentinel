#!/bin/bash
# run_vslam.sh [SCRIPT [ARGS]] -- run a Python script (default: vslam_node.py) with Isaac Sim's bundled ROS 2 (Jazzy) + cuVSLAM (/isaac-sim/pylibs)
# and the CUDA math libraries cuVSLAM needs (taken from Isaac Sim's bundled PyTorch).
J=/isaac-sim/exts/isaacsim.ros2.core/jazzy
N=/isaac-sim/extsDeprecated/omni.isaac.ml_archive/pip_prebundle/nvidia
export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$J/lib:$N/cusolver/lib:$N/cusparse/lib:$N/cublas/lib:$N/nvjitlink/lib
export PYTHONPATH=/isaac-sim/pylibs:$J/rclpy:/isaac-sim/exts/omni.pip.compute/pip_prebundle:/isaac-sim/extsDeprecated/omni.isaac.ml_archive/pip_prebundle:$PYTHONPATH
cd /tmp
[ $# -eq 0 ] && set -- /isaac-sim/vslam_node.py
exec /isaac-sim/python.sh -u "$@"
