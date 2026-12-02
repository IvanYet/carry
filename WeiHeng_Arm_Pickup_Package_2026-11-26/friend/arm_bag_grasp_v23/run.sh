#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source "$HOME/orbbec_ws/install/setup.bash"
cd "$(dirname "$0")"
python3 grasp_surface_v23.py --run --seconds 0
