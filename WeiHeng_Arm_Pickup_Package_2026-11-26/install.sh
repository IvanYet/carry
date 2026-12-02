#!/usr/bin/env bash
# Install the Wei Heng arm pickup package on an Ubuntu 22.04 + ROS 2 Humble PC.
#
#   bash install.sh            # install + build
#   bash install.sh --dry-run  # only show what would happen
#
# The friend's code has hard-coded paths, so each folder goes exactly where it expects.
# An existing folder at a target path is MOVED ASIDE to <name>.bak_<time>, never overwritten.
set -euo pipefail
PKG="$(cd "$(dirname "$0")" && pwd)"
DRY=0; [ "${1:-}" = "--dry-run" ] && DRY=1
TS=$(date +%Y%m%d_%H%M%S)

run() { echo "+ $*"; [ $DRY -eq 1 ] || "$@"; }
place() {   # place SRC DEST
  local src="$1" dest="$2"
  if [ -e "$dest" ]; then run mv "$dest" "$dest.bak_$TS"; fi
  run mkdir -p "$(dirname "$dest")"
  run cp -a "$src" "$dest"
}

echo "== 1. System packages (needs sudo once; skip if already installed)"
MISSING=""
for p in ros-humble-image-publisher libuvc-dev ros-humble-moveit ros-humble-camera-info-manager \
         ros-humble-image-geometry ros-humble-tf2-sensor-msgs libgoogle-glog-dev libgflags-dev; do
  dpkg -s "$p" >/dev/null 2>&1 || MISSING="$MISSING $p"
done
if [ -n "$MISSING" ]; then
  echo "   Missing:$MISSING"
  echo "   Run:  sudo apt install$MISSING"
  echo "   Then run this script again."
  [ $DRY -eq 1 ] || exit 1
fi
python3 -c "import ultralytics" 2>/dev/null || echo "   NOTE: the detector needs ultralytics (pip install --user ultralytics)"

echo "== 2. Friend's arm code to its expected paths"
place "$PKG/friend/ACTIVE_C21N"                  "$HOME/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N"
place "$PKG/friend/arm_bag_grasp_v23"            "$HOME/Downloads/arm_bag_grasp_v23"
place "$PKG/friend/arm_orbbec_integration"       "$HOME/arm_orbbec_integration"
place "$PKG/friend/arm_camera_vision_standalone" "$HOME/arm_camera_vision_standalone"
place "$PKG/friend/arm_step37_offline_ws"        "$HOME/arm_step37_offline_ws"
place "$PKG/friend/orbbec_ws"                    "$HOME/orbbec_ws"
place "$PKG/friend/models/best_task1_yolo26.pt"  "$HOME/Desktop/robocup-v1-main/models/best_task1_yolo26.pt"

echo "== 3. Pickup package in its own workspace"
place "$PKG/wei_heng_bag_pickup_orchestrator"    "$HOME/arm_pickup_ws/src/wei_heng_bag_pickup_orchestrator"

echo "== 4. Build (PYTHONNOUSERSITE=1: ~/.local NumPy breaks system SciPy)"
if [ $DRY -eq 0 ]; then
  set +u; source /opt/ros/humble/setup.bash; set -u
  export PYTHONNOUSERSITE=1
  (cd "$HOME/orbbec_ws" && colcon build --event-handlers console_direct-)
  (cd "$HOME/arm_step37_offline_ws" && colcon build --event-handlers console_direct-)
  (cd "$HOME/arm_pickup_ws" && colcon build --symlink-install --event-handlers console_direct-)
fi

echo "== 5. One-time hardware setup (needs sudo)"
echo "   Orbbec camera permission:"
echo "     sudo cp ~/orbbec_ws/src/ros2_astra_camera/astra_camera/scripts/56-orbbec-usb.rules /etc/udev/rules.d/ && sudo udevadm control --reload && sudo udevadm trigger"
echo "   Arm serial port: your user must be in the 'dialout' group."
echo
echo "== Offline self-checks (no motors)"
echo "   cd ~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N && PYTHONNOUSERSITE=1 python3 test_package.py"
echo "   cd ~/arm_pickup_ws/src/wei_heng_bag_pickup_orchestrator && PYTHONNOUSERSITE=1 python3 -m pytest -q test -p no:cacheprovider"
echo
echo "== Run (arm only; keep the E-stop in reach)"
echo "   source /opt/ros/humble/setup.bash && source ~/arm_pickup_ws/install/setup.bash"
echo "   ros2 run wei_heng_bag_pickup_orchestrator arm_bringup_test --pickup"
