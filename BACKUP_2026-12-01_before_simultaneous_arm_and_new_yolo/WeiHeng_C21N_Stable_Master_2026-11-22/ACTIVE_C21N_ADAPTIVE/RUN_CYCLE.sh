#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
python3 arm_serial_ros_c20k.py --allow-motion --c21-cycle --print-hz 3
