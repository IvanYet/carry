#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source "$HOME/orbbec_ws/install/setup.bash"
cd "$(dirname "$0")"
python3 grasp_surface_v23.py --run --seconds 0 --conf 0.15   # 29 Nov (user): was the default 0.40 (bag seen ~3 % of frames from the gripper view). Backup: DETECTOR_CONF_ORIGINAL_BACKUP_20261129
