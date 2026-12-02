# All Ubuntu terminal commands — resume C21N after reboot

**Install into `~/Downloads`:** `unzip -o WeiHeng_C21N_Stable_Master_2026-11-22.zip`. These commands reuse user's previously reported directories. Some external camera/TF launch paths are not bundled; verify they still exist on the laptop (`test -f <path>`). **Never launch two serial bridges**. All processes stay in separate terminals, except the integrated `RUN_CYCLE.sh` and `PLAN_FRESH.sh` wrappers which set their own ROS domains.

## Terminal 1 — SINGLE physical serial bridge; ROS domain 0

```bash
cd ~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N
./RUN_CYCLE.sh
```

Wait `[CONNECTED]` + `J 2` homed feedback. The arm may already be READY: `[1.06,-0.35,0.90,-1.50,-0.20,0.040]`. If at HOMED (switch reference) and no bag attached, `C21READY` executes A0→A1→A2→A3→A4 to READY. `H` is homing, **only when no bag is attached and clear homing sweep**; post-H gripper-open sync should occur automatically, with `C21SYNCOPEN` recovery while idle if needed. Keep this terminal running.

## Terminal 2 — Robot TF / state publisher (previously used local URDF)

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
URDF="$HOME/arm_orbbec_integration/model/my_arm_yaw_candidate_step35_rviz.urdf"
test -f "$URDF" || { echo "MISSING URDF: $URDF"; exit 1; }
ros2 run robot_state_publisher robot_state_publisher "$URDF" --ros-args -r /joint_states:=/arm_pose_preview/joint_states
```

## Terminal 3 — Orbbec camera (external workspace)

```bash
source /opt/ros/humble/setup.bash
source "$HOME/orbbec_ws/install/setup.bash"
export ROS_DOMAIN_ID=0
bash "$HOME/arm_camera_vision_standalone/start_camera.sh"
```

## Terminal 4 — offline MoveIt; ROS domain 37

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37
source "$HOME/arm_step37_offline_ws/install/setup.bash"
ros2 launch wei_heng_arm_moveit_config step37_offline.launch.py
```

Offline MoveIt should have `allow_trajectory_execution=False` and `moveit_manage_controllers=False`. `ACTIVE_C21N/ensure_moveit_scene.py` enforces these parameters before restoring missing objects. This scene exists only in the running MoveIt process, so is automatically reseeded during **each fresh plan** after reboot if missing.

## Terminal 5 — live joint feedback (optional)

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
ros2 topic echo /arm_pose_preview/joint_states
```

## Terminal 6 — Orbbec V2.3 bag handle detector (previously used path)

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
cd ~/Downloads/arm_bag_grasp_v23
BAG_RGB_MIRROR_TEST=1 bash run.sh
```

Expect `/task1/arm_camera/bag_grasp_candidates` with `BOTH_CONTACTS_MEASURED`.

## Terminal 7 — base coordinate converter (previously used path)

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
python3 "$HOME/arm_orbbec_integration/v23_to_arm_base.py"
```

Expect `/arm_orbbec/contacts_base_readonly` in `base_link` frame. The converter has reported unverified calibration flags; do not assume a fully calibrated extrinsic.

## Terminal 8 — fresh plan (run anew if bag or robot moves)

```bash
cd ~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N
./PLAN_FRESH.sh
```

Expected: `CAPTURE PASS` → `C21N SCENE PASS` / `SCENE ALREADY PRESENT` / `RESTORED missing objects` → `C21N FORWARD CORRECTION +13.0mm` → `FRESH IK` → `MOVEIT FULL-CYCLE PASS` → `FRESH PLAN SAVED`. Do not move if blocked. `PLAN_FRESH.sh` deletes a stale plan before capture; its MoveIt collision-scene fix does not issue motor commands.

## Terminal 1 — full supervised cycle

```
C21MOVE
```

Approaches and stops with open jaws. Confirm bag handle is between the inner pads and not being pushed.

```
C21GRIP
```

Closes to 0.005 m and performs test lift. After confirming securely held:

```
C21GRIP OK
```

Automatically lifts and lowers. After bag clearly rests on the floor:

```
C21SUPPORTED
```

Opens and returns READY. If successful, do **not** run `C21READY` before the next fresh plan. No need to home or restart the ROS stack between successful cycles. `C21STOP`/`X` abort axes; physical E-stop during a real hazard. `X` does not stop gripper servo.

## Extra read-only checks

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
ros2 topic list | grep -E 'bag_grasp_candidates|contacts_base_readonly|arm_pose_preview/joint_states'
```

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37
source ~/arm_step37_offline_ws/install/setup.bash
ros2 service list | grep -E 'check_state_validity|apply_planning_scene|get_planning_scene'
```

**Do not keep repeating these if the system is operating correctly.**
