# PROJECT MEMORY — Wei Heng C21N stable baseline, updated 22 November 2026

**Instructions for any future assistant:** Read this entire file and inspect `ACTIVE_C21N/` source before advising changes. The user requests concise, pasteable Ubuntu terminal commands and dislikes re-running solved audits. The baseline code has already achieved repeated **user-reported** successful supervised pickups. Do not reset to C20J +48 mm, the C21M +33 mm target, or the old wrist-last approach. Do not assume the robot remains in a past joint state; request/inspect *current* J feedback before hazardous actions. Never open a second serial port owner.

## 1. Project goal and hardware

A 5-DOF robotic arm (axes A0..A4) with servo gripper, controlled by an ESP32/CAN stepper firmware and a **single** ROS 2 Humble serial bridge, picks two-handle paper bags using Orbbec V2.3 RGB/depth/point-cloud sensing and MoveIt offline collision checks. User is using Ubuntu on `chiew-Modern-15-B7M`, ROS_DOMAIN_ID 0 for hardware/camera/TF, ROS_DOMAIN_ID 37 for **offline** MoveIt. Relevant camera topics: `/task1/arm_camera/bag_grasp_candidates` and `/arm_orbbec/contacts_base_readonly`; bridge feedback `/arm_pose_preview/joint_states`. Firmware `?` confirmed controller 'Serial', CAN online, ROS `N`, manual `P`; `J 2` is homed READY-type state. `E` showed encoder/step agreement at stationary posture (~0.0005–0.0017 rad).

ESP32 firmware and the original bridge are archived in historical ZIPs; those archives do not prove exact currently flashed firmware after a later flash. **Only `ACTIVE_C21N/arm_serial_ros_c20k.py` should own serial at runtime.** Arduino IDE Serial Monitor must not connect concurrently.

## 2. Working calibration — DO NOT ALTER casually

- Latest stable controller is **C21N**.
- Fresh bag detection is mandatory **for each changed bag position**, both left/right handle contacts must be `BOTH_CONTACTS_MEASURED` / `DIRECT_MEASUREMENT`.
- `rim_confidence` threshold **0.88**; do not interpret lowered confidence as improved geometric accuracy.
- Empirical camera-to-grasp correction: **+13 mm forward** (20 mm backward from C21M +33 mm; 35 mm behind C20J +48 mm), plus **15 mm toward the detected left handle**, projected into base XY. These adjust a newly measured midpoint, **not** fixed joint angles.
- **A4 rotates before descent**: pickup axis order A0 → A2 → A4 → A3 → A1. Previous A4-last sequence pushed the paper handle with the lower gripping pad.
- Start gripper open at **0.040 m**; closed target **0.005 m**; do not assume 0.000 m is required or actual force is measured.
- Motor speed scale **1.00**, joint feedback and state-guarded commands.
- Homed-to-READY (exact user-requested) order **A0 → A1 → A2 → A3 → A4** with targets `[1.06, -0.35, 0.90, -1.50, -0.20]` rad; the bridge includes a tiny **0.002 rad homing-encoder readback tolerance**; it does not authorize hardware commands beyond firmware limits.
- After bag floor release, controller's **return-to-READY** sequence is **A1 → A3 → A4 → A2 → A0**; do not conflate this with homed-to-READY.

## 3. Actual workflow and commands

The **one active motor bridge** runs `ACTIVE_C21N/RUN_CYCLE.sh` from its own folder in Terminal 1. `H` homes with gripper empty, `C21SYNCOPEN` is the guarded gripper-open reconcile, and `C21READY` returns from a verified HOMED posture to standard READY. Rehoming is unnecessary after a completed `C21SUPPORTED` cycle.

At READY with open gripper, from another terminal: `ACTIVE_C21N/PLAN_FRESH.sh`. It captures both contacts in domain 0, clears old plan, sources domain 37, **automatically ensures required bag & floor collision objects exist**, then runs fresh IK and MoveIt full-cycle checks, and returns to domain 0 for local software tests. Wait for `MOVEIT FULL-CYCLE PASS` and `FRESH PLAN SAVED`. Planning never sends motor commands. Plan freshness ~5 min and invalidated by homing/manual movements or stale measurements.

In Terminal 1, after fresh successful plan: `C21MOVE` approaches sequentially and **stops with fingers open**. Visually confirm the handle lies inside both pads and bag did not shift; if correct `C21GRIP` closes to .005 and does short test lift. After secure grip: `C21GRIP OK` raises then lowers toward original floor. Only when weight rests on floor and bridge is awaiting support confirmation: `C21SUPPORTED` opens the gripper and **automatically returns READY**. If it reports `BLOCKED: not awaiting floor-support confirmation`, first verify current state; do **not** force it or home holding the bag. `C21STOP`/`X` abort arm-axis motion, while the gripper servo is not physically stopped by `X`; physical E-stop for real hazards.

## 4. Scene auto-restoration fix — 22 Nov 2026 handover version

After a laptop reboot, `PLAN_FRESH.sh` captured fresh data but failed `[C21B MODEL BLOCKED] bag/floor collision objects missing`. Created `ensure_moveit_scene.py`, run after `capture_fresh.py` and before `plan_fresh_moveit.py` in domain37. The file verifies MoveIt `/move_group` offline settings `allow_trajectory_execution=False`, `moveit_manage_controllers=False`, fetches scene, validates existing object dimensions, and **adds only missing** collision objects:
- `step37b9_current_measured_bag_envelope`: 0.15 × 0.10 × 0.20 m at fresh measured midpoint XY, center z=-0.26 m, yaw from the two contacts;
- `step37b_ground_floor`: 2.0 × 2.0 × 0.02 m, center (0,0,-0.37) m.
It preserves unrelated objects and the original planner subsequently updates bag pose with fresh measurement. Requires directly measured contacts and rim confidence >=0.88. It uses ROS domain 37 only, **never opens the ESP32 serial port**. This was the **only active code fix** since the C21N successful baseline; calibration and motor algorithm remain unchanged. The user reported success after installing this fix.

## 5. Trial history and lessons — do not overclaim

- Prior physical base-plate collision during C20C2: MoveIt model did not fully represent front shield/base plate. Earlier modeled joint combo A1 about -1.41677 and A3 about -1.47398 caused contact; E-stop was used. Offline PASS alone never proves physical collision clearance.
- C20J +48 mm was good for an earlier bag location. Earlier C21F reached but pushed bag; A4 wrist-last swept lower pad into handle. C21K shifted target camera-left 15 mm, C21L changed A4 to rotate **before** descent. C21M +33 mm still overshot, C21N +13 mm was reported successful.
- C21N grasp feedback from a successful run: `[1.0742, -1.2013, 1.0595, -0.7427, 1.6029, 0.0050]` for A0..A4/gripper. This is **historic**, not current LIVE pose or a universal waypoint.
- After laptop restart on Nov 22, camera detection succeeded but MoveIt bag/floor disappeared; the scene restoration patch fixed that without changing +13/15 mm offsets.
- User reported multiple successful supervised fresh trials after the fix, including trial(s) with horizontally repositioned bag, and reported further two successes without changing calibration. Count is user-reported, not captured by an independent run log. Therefore keep C21N frozen for identical hardware placement.
- There was also a **failed right-shifted bag attempt**. That plan did respond to the moved object (midpoint `[0.317802184, 0.458963466, -0.138937074]`, goal joints `[0.997699, -1.2, 1.028581, -0.854891, 1.6013]`, IK error 0 mm), yet gripper missed. Hence fresh IK success does NOT prove real pad alignment; baseline is not universally robust.
- Following that failure, the first 'motor endpoint check' was mistakenly taken after returning READY: actual `[1.0598, -0.35, 0.9, -1.5, -0.2001]` vs pickup target; the large gap was **not** evidence of a tracking fault.
- A subsequent supervised, apparently unchanged-bag successful aligned approach had target `[1.05443, -1.2, 0.97948, -0.75948, 1.6013]`; actual `[1.0598, -1.2, 0.9795, -0.7595, 1.6012]`. Maximum joint error **0.00537 rad** (A0). This supports good joint tracking in that trial but not extrinsic calibration.

## 6. Important unverified aspects

The base-coordinate converter has repeatedly emitted `camera_mount_calibrated: false` and `arm_position_live: false`. Also the actual gripper pad surfaces, front shield/base plate, bag deformability and physical clearance are not fully captured in URDF/MoveIt. +13/15 mm are empirical corrections; they do not calibrate camera extrinsics. Do not bypass collision or state checks, do not turn failed detection into false certainty, and do not auto-close the gripper on arrival without checking handle alignment. Changes to robot-camera mounting require new calibration.

## 7. Recovery, startup and files

Detailed commands for every terminal and controls: `COMMANDS_ALL_TERMINALS.md`, `COMMAND_CHEATSHEET.md`, `STATE_AND_TROUBLESHOOTING.md` and original active `README_START_HERE.md`. Historical changes: `SOURCE_HISTORY.md` and `HISTORICAL_SOURCE_ARCHIVES/`; scene patch: `PATCH_HISTORY/` and `ACTIVE_C21N/ensure_moveit_scene.py`. Working source only under `ACTIVE_C21N/`.

**If a new ChatGPT session lacks background:** Upload this ZIP, state your *current* live J feedback and where you are in the controller workflow, and ask assistant to inspect `PROJECT_MEMORY.md` and `ACTIVE_C21N` rather than reconstructing C20K/C21F from memory. This archive preserves documents, not ChatGPT's internal persistent memory.
