#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
# Prevent C21START from picking up an older report if any command below fails.
rm -f c21_fresh_plan.json
python3 capture_fresh.py
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37
source "$HOME/arm_step37_offline_ws/install/setup.bash"
python3 ensure_moveit_scene.py
python3 plan_fresh_moveit.py
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
python3 test_package.py
