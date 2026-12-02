# WEI HENG C21N / V7 — PORTABLE PROJECT MEMORY & CONTROLLER HANDOVER

**Snapshot date:** 2026-11-23 (Malaysia, UTC+08)  
**Read this FIRST in every new ChatGPT chat.** This is a record of the currently available evidence and source files. It is not a substitute for observing the robot's **current live J2 feedback**.  
**Goal:** preserve everything that worked in the Arm ROS2 Integration Plan and its branches, particularly the Nov 21 stable C21N grasp and Nov 22–23 01:00–02:00 V5 grip fix, while achieving **V7 A2=+0.400 rad in the loaded LIFTED HOLD posture**.

> **CRITICAL SOURCE PROVENANCE:** `SOURCE_FULL_ACTIVE_REFERENCE/` in this ZIP is an **assistant-reconstructed source tree**, assembled from the Nov 22 stable master, the seven files actually uploaded by the user on Nov 23 (`WeiHeng_CURRENT_CONTROLLER_FOR_V7.zip`), the full V7 controller patch, and the last V7 operator-trial patch. We verified the byte-level patch lineage and ran software-only tests. **The user has NOT yet sent a log proving that the last operator-trial patch installed or that V7 physically reached its folded hold.** Do not claim this ZIP is an observed on-laptop filesystem snapshot, nor that V7 has been physically demonstrated. The historical original ZIPs are preserved separately for comparison.

## A. User's explicit requirements — do not misunderstand again

1. The user wants the *existing* successful C21N calibration, wrist-first approach, V5 automatic four-step gripping, V6 one-command pickup/test-lift, and fixed V6 release/READY return **preserved**. Do not reset to old C20J or C21M approaches. No second serial bridge.
2. **V7 target is the LIFTED / BAG-CARRYING HOLD, immediately after automatic gripping/test-lift and intermediate lift.** NOT the normal READY position; NOT merely a different offline visualization; NOT after bag release.
3. Exact desired V7 hold (`A0,A1,A2,A3,A4,gripper`): **`[1.060000, +0.200000, +0.400000, -1.500000, -0.200000, 0.005000]`**. Emphasis: **A2 must be +0.4000**. A1 = **+0.2000**, not -0.200, not +0.300 home.
4. Normal *empty-arm READY* stays `[1.060,-0.350,+0.900,-1.500,-0.200,0.040]`.
5. Desired V7 sequence: `C21MOVE` -> direct-measured C21N wrist-first approach -> V5 anchored four-step automatic gripper close -> short test lift -> V6 intermediate A1=-0.700 lift -> **V7 simultaneous/encoder-gated five-joint folded hold to A2=+0.400** -> pause carrying bag -> `C21GRIP OK` to unfold back along reverse fold and lower -> `C21SUPPORTED` **only after bag on floor** to open to 0.040 and return normal READY.
6. User repeatedly asked not to require manual JSON editing in nano for routine tests, and wants paste-ready terminal commands, complete ZIPs, precise code changes and persistent Markdown memories. Do not repeat long obsolete diagnostic audits once completed. Do not falsely claim a package performed physical validation.

## B. Equipment and software

- Ubuntu host `chiew-Modern-15-B7M`, login `chiew`, Linux home `/home/chiew`. ROS 2 Humble.
- 5-DOF arm A0..A4 with ESP32-S3 single USB native CDC serial controller, 5 NEMA17 stepper axes with TB6600 drivers, AS5600 encoders through TCA9548A mux, homing switches, MG996R servo gripper. Original firmware source is a **historical candidate** in `HISTORY/SOURCE_ZIPS/C20K_Firmware_Review.zip`; flashing status must be checked on current board with `?`, not guessed from ZIP.
- Firmware joint limits from posted ESP32 output and corresponding posted firmware source (radians): A0 `[0.02,2.65]`, A1 `[-1.60,0.30]`, A2 `[-1.23,1.60]`, A3 `[-1.54,1.26]`, A4 `[-1.55,3.14]`; gripper modeled range `0.000..0.040 m`.
- Only `ACTIVE_C21N/arm_serial_ros_c20k.py` may own the ESP32. Arduino Serial Monitor, another `RUN_CYCLE.sh`, or a second ros2_control bridge must be closed. ROS domain **0** for serial/camera/TF; domain **37** for offline MoveIt (with `allow_trajectory_execution=False`, `moveit_manage_controllers=False`).
- State publisher uses `$HOME/arm_orbbec_integration/model/my_arm_yaw_candidate_step35_rviz.urdf`; camera `~/arm_camera_vision_standalone/start_camera.sh`; detector `~/Downloads/arm_bag_grasp_v23` with `BAG_RGB_MIRROR_TEST=1 bash run.sh`; converter `~/arm_orbbec_integration/v23_to_arm_base.py`; MoveIt `~/arm_step37_offline_ws`. **Those external local programs were not fully uploaded; this archive cannot truthfully include their latest local versions.** Supplement using `CAPTURE_LIVE_MACHINE_SOURCES.sh` if wanting an exact laptop copy.
- ROS topics: `/arm_pose_preview/joint_states`, `/task1/arm_camera/bag_grasp_candidates`, `/arm_orbbec/contacts_base_readonly`, `/arm_hardware/raw_serial`. `J 2` means firmware homed/ready state but NOT necessarily the configured `READY` pose. `?` shows control mode/driver state; `E` is encoder diagnostics.

## C. Immutable C21N calibration — confirmed working baseline

- Detection must have **two DIRECT_MEASUREMENT/BOTH_CONTACTS_MEASURED** handle contacts. Rim confidence threshold `0.88`; maintain real confidence rather than fabricating validity.
- Empirical camera-to-grasp translation: **+13 mm forward** from the C21N reference frame, **+15 mm toward camera-labeled LEFT contact** in base XY. This is 20 mm back from C21M +33 mm and 35 mm back from C20J +48 mm. In earlier history, C21F A4-last pushed the bag; **A4 before descent** is required.
- Fresh wrist-first approach axis order **A0 -> A2 -> A4 -> A3 -> A1**. Plan must be fresh, use latest directly measured handle pair, and pass MoveIt full-cycle checks.
- Gripper open **0.040 m**, close **0.005 m**, via four servo P stages **0.030 -> 0.020 -> 0.010 -> 0.005**. **V5 grip fix**: `P` commands hold all five arm joints at frozen *approved grasp* pose rather than shifting them using noisy live encoder readbacks. Physical close was confirmed by user Nov 23 ~01:57 MYT (UTC-adjusted historical chat timestamp). Retain.
- HOMED -> READY order `A0 -> A1 -> A2 -> A3 -> A4` to `[1.06,-.35,.90,-1.50,-.20]` with tiny 0.002 rad homing readback epsilon (not new motor soft limits).
- After bag release, RETURN order **A1 -> A3 -> A4 -> A2 -> A0**. Later A0 release fix handles observed ~0.9275–0.9304 rad underflow relative to old C20J `.94` pickup corridor in a bounded way; return motor arrival tolerance `.012` rad, stable arm anchor for all four RELEASE `P` messages. It did pass offline replay; no claim of final physical re-test after patch.
- Prior physical **base-plate/front-shield collision** occurred around A1 `-1.41677`, A3 `-1.47398` (C20C2). The guard `A1<-1.10 AND A3<-1.15` remains forbidden. Model lacks verified all front-shield geometry; a MoveIt pass does not certify physical clearance. Never make it vanish from the historical record.

## D. What V5, V6 and V7 actually mean (important)

| Revision | Distinguishing behavior | Evidence status |
|---|---|---|
| C21N stable Nov 21–22 | +13mm / +15mm, wrist-first; `C21MOVE` stops OPEN -> `C21GRIP` closes/test-lifts -> `C21GRIP OK` lift/lower -> `C21SUPPORTED` release/READY | User reported repeated **physical** pickup successes. Was also physically imperfect in a right-shifted-bag test. |
| V5 Nov 23 ~01:50–02:00 MYT | Fix gripper `P` commands moving arm accidentally during close; anchor A0..A4 to approved grasp | **User reported physical gripper close success**. |
| V6 Nov 23 | `C21MOVE` automatically does approach + 4-stage gripper close + test lift + A1=-0.700 high lift and waits; `C21GRIP OK` lowers; `C21SUPPORTED` releases/READY | Offline tests passed; physical V6 trial logs include aborts, not verified all the way through from start to finish. |
| V6 A0 return patch Nov 23 | `C21SUPPORTED` post-grip release avoids old A0 software threshold abort at 0.9304/0.9275; frozen arm target for P release and `.012` arrival tolerances | Regression simulation PASS; user physical execution after patch **not established**. |
| V7 full Nov 23 | V6 auto pickup, then 151 synchronized small-step `P` commands (302 forward/reverse) to folded carry target `[1.06,+.2,+.4,-1.5,-.2]`, closed gripper, then reverses fold on `C21GRIP OK` | **OFFLINE-only** 302-waypoint state-machine simulation passed; loaded trajectory not physically validated. |
| V7 operator patch Nov 23 | Keeps default certificate check, adds explicit `C21_V7_OPERATOR_TRIAL=1` switch to run V7 without separate `c21_v7_attached_audit.json` receipt. Retains firmware limits and known collision combination; no camera/IK changes. | Source patch, installer + offline tests passed. User has **not supplied post-install or physical V7 result**. |

**Important nuance:** V7 is not achieved simply by changing `A2=.9` to `.4` in normal READY or the V6 lowering sequence. Its target is a new loaded carry pose and requires an entire reversibly coordinated post-lift path, which is implemented in `cycle_gate_c21v7.py` + `v7_path.py`. The first proposed A1-first staging geometry caused a modeled high gripper rise, so the final V7 code uses *synchronized five-axis `P` waypoints* (step <=0.012 rad) instead.

## E. Source file lineage and integrity

1. `HISTORY/SOURCE_ZIPS/WeiHeng_C21N_Stable_Master_2026-11-22(1).zip` = frozen complete Nov 22 C21N baseline with history and tests. Not latest V7.
2. `HISTORY/SOURCE_ZIPS/WeiHeng_CURRENT_CONTROLLER_FOR_V7.zip` = **seven actual files uploaded by user Nov 23** (grip, return, bridge, planner, guards, FK, URDF); source hashes recorded by V7 installer. This snapshot is the best proof of preserved working V5/V6 files.
3. `HISTORY/SOURCE_ZIPS/WeiHeng_C21N_V7_LIFTED_A2_040_2026-11-23.zip` = V7 target, `v7_path.py`, `cycle_gate_c21v7.py`, audit, installer and simulation. By default blocks when `c21_v7_attached_audit.json` missing; user observed exactly this block on live bridge while at normal READY J2.
4. `HISTORY/SOURCE_ZIPS/WeiHeng_C21N_V7_A2_040_OPERATOR_TRIAL_2026-11-23.zip` = most recently issued **two-file** V7 operator-trial override patch. `install.py` strict SHA expected base V7 bridge+gate, backup and rollback. **Whether it was installed on user's Ubuntu is unknown**. This is the latest code proposal, not proof of physical operation.
5. `SOURCE_FULL_ACTIVE_REFERENCE/` = merged complete tree reconstructed in this handover, **not a copy of the machine's current ACTIVE_C21N**: Nov22 full baseline + Nov23 seven-file user upload + V7 full source + V7 operator trial two-file patch. All SHA checks between layers passed. Contains `RUN_CYCLE.sh`, `PLAN_FRESH.sh`, `ensure_moveit_scene.py`, tests, and all local imported modules available in baseline.
6. `HISTORY/SOURCE_ZIPS/` also contains user-provided C20K-era and original ROS workspace ZIPs as historical references only. Do not launch old C20K bridges or flash old `.ino` blindly.
7. `INTEGRITY_SHA256.json` records all files and hashes. Run `python3 verify_handover.py` within the extracted archive to validate source and run **software-only** tests. No USB serial access.

**Current laptop status at last user-visible log:** V7 installed enough to print `C21START BLOCKED: V7 needs offline attached-bag/shield audit: c21_v7_attached_audit.json`; `J 2 1.0509 -0.3497 0.9001 ...` near READY. User attempted the default V7 audit and received `Measured physical front-shield/base-plate geometry required`; later received the operator-trial patch ZIP but has not shown successful installation/execution. Do not tell a future assistant that `C21_V7_OPERATOR_TRIAL=1` is already installed without checking hashes and live console. `c21_fresh_plan.json` existed in a prior log, but freshness is NOT guaranteed after a restart/change.

## F. ROS startup commands (paste into separate terminals; not one block)

These are known external paths from prior successful Ubuntu runs and the baseline master. Each first-party terminal should use the active source on the laptop, **not** `SOURCE_FULL_ACTIVE_REFERENCE` simply because it's in a ZIP.

**Terminal 1, sole serial owner, normal certified V7:**
```bash
cd ~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N
export ROS_DOMAIN_ID=0
C21_POSTLIFT_MODE=V7 ./RUN_CYCLE.sh
```

**Terminal 1, latest operator-trial PATCH only if installed, and only after real unloaded clearance and human-supervised setup:**
```bash
cd ~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N
export ROS_DOMAIN_ID=0
C21_POSTLIFT_MODE=V7 C21_V7_OPERATOR_TRIAL=1 ./RUN_CYCLE.sh
```
This skips the *extra V7 attached-bag/shield audit certificate*, **not** the C21N fresh IK/MoveIt full-cycle planning. It does not make the physical shield clearance verified. The active controller's V7 `P` waypoints use actual firmware `P` multi-axis commands and feedback; test first unloaded, never unattended. If an unknown patch/version is running, stop and compare hashes rather than force `C21MOVE`.

**Terminal 1 alternative V6 mode:** `C21_POSTLIFT_MODE=V6 ./RUN_CYCLE.sh` (holds at A1 -0.700; NOT user's requested V7 hold).

**Terminal 2 TF:**
```bash
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=0
URDF="$HOME/arm_orbbec_integration/model/my_arm_yaw_candidate_step35_rviz.urdf"
ros2 run robot_state_publisher robot_state_publisher "$URDF" --ros-args -r /joint_states:=/arm_pose_preview/joint_states
```

**Terminal 3 Orbbec camera:**
```bash
source /opt/ros/humble/setup.bash; source ~/orbbec_ws/install/setup.bash; export ROS_DOMAIN_ID=0
bash ~/arm_camera_vision_standalone/start_camera.sh
```

**Terminal 4 OFFLINE MoveIt:**
```bash
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=37
source ~/arm_step37_offline_ws/install/setup.bash
ros2 launch wei_heng_arm_moveit_config step37_offline.launch.py
```

**Terminal 5 detector:**
```bash
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=0
cd ~/Downloads/arm_bag_grasp_v23
BAG_RGB_MIRROR_TEST=1 bash run.sh
```

**Terminal 6 camera->base converter:**
```bash
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=0
python3 ~/arm_orbbec_integration/v23_to_arm_base.py
```

**Terminal 7 fresh offline plan (when stationary at normal READY with gripper 0.040, empty):**
```bash
cd ~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N
./PLAN_FRESH.sh
```
Must see `MOVEIT FULL-CYCLE PASS` and `FRESH PLAN SAVED`. `PLAN_FRESH.sh` clears stale `c21_fresh_plan.json` and recreates it; it can fail if IK error >6mm or detection stale. The V7 dedicated audit, when running in certificate mode, is separate.

**Command sequence in Terminal 1 when appropriate**: fresh `J 2` at empty READY; if arm truly freshly homed, `H` only with clear empty arm then `C21READY`; after successful fresh plan, `C21MOVE` (also recognized as `C21START` in some logs) starts V7 full auto. At V7 HOLD, `C21GRIP OK` reverses fold and lowers; only **after floor support**, `C21SUPPORTED` opens/releases and returns normal READY. `?` control info; `E` encoder comparison; `C21STATUS` stage; `C21STOP` / `X` abort axes (does NOT stop the gripper servo). Do not assume that an old `J 2` log proves today's robot pose.

## G. Error signatures, diagnosis, and lessons

- `[C21B MODEL BLOCKED] ... no reachable grasp within 6 mm` e.g. **original 35.893 mm, extended 32.259 mm** from Nov23 bag position/detection: a real IK reachability fail at empirical target; do **not** fabricate c21_fresh_plan.json or increase tolerance to pass without physically examining geometry. A later `c21_fresh_plan.json` appeared, but the earlier failure still matters.
- `No such file ... c21_fresh_plan.json` from V7 offline checker: latest fresh plan absent because previous `PLAN_FRESH.sh` failed. A `PASS: ... zero motion commands` regression test is not a physical plan pass.
- `C21 ABORT: A0 outside conservative C20J limits` at real `J 2 0.9304 -1.2006 1.0339 -0.7976 1.6008 0.0130`, later A0 `0.9275`, gripper opening toward `.020`: **old V6 release/return guard** rejected slightly low A0; patched by bounded release/return tolerance and frozen release arm `P` target. E-stop firmware `X` stops axes, servo may keep moving. Patch simulation passed; physical full-cycle retest is not recorded.
- `V7 AUDIT BLOCKED: Measured physical front-shield/base-plate geometry required`: deliberate default V7 audit gate refuses the unmeasured template `v7_shield_geometry_TEMPLATE.json`. Latest operator-trial patch changes default behavior **only with explicit environment variable**; do not claim certificate has passed.
- Prior stuck initial READY after moving A0 only: HOMED A1 encoder ~`0.3003`, old bridge falsely blocked due firmware upper-bound rounding; updated home readback tolerance and group stage arrival. Do not substitute homing pose for folded hold.
- Stage can display old `[C21C]` log prefix despite C21N/V7 backend; verify configuration using source hashes, env flags, `C21N +13mm / LEFT15` banner and V7 hold logs.
- C21N right-shifted-bag plan can have 0mm IK error yet miss handle; freshness and MoveIt geometry pass are not guaranteed physical pad alignment.
- Camera converter repeatedly emits `camera_mount_calibrated:false`, `arm_position_live:false`. Its world position and proxy are empirical; include front shield/base plate and carried bag to validate any new motion.
- User reported successful C21N test grasp feedback `[1.0742,-1.2013,1.0595,-0.7427,1.6029,0.005]` on Nov21, and good later approach target `[1.05443,-1.2,.97948,-.75948,1.6013]`, actual `[1.0598,-1.2,.9795,-.7595,1.6012]`; max A0 deviation .00537rad. These are **historical examples** and not live encoder readings.

## H. Essential next-session checklist

1. **First ask the assistant to read this MD fully**, inspect `SOURCE_FULL_ACTIVE_REFERENCE/`, the original user seven-file ZIP, V7 ZIP, latest operator trial ZIP, and `SOURCE_HISTORY_2026-11-23.md` before recommending code.
2. Verify what is **actually installed** on Ubuntu: run `sha256sum arm_serial_ros_c20k.py cycle_gate_c21v7.py cycle_gate_c21.py cycle_gate_c21g.py`, compare against `INTEGRITY_SHA256.json` and operator patch `hashes.json`. If different, **do not overwrite unknown user edits**; inspect current source first.
3. Preserve original pickup code and calibration when fixing errors. V7 A2 target is already `.400`. If new V7 `C21MOVE` is blocked, determine whether patch install/env/plan/certificate is the actual reason.
4. Before a hardware trial, obtain **current** `J 2` feedback and `?` status, confirmation of gripper/bag/READY and supporting camera/MoveIt plan validity. An archive or time-stamped screenshot cannot prove robot is ready now.
5. Distinguish `PASS` from offline unit tests vs physical trial. Record actual command, model revisions, stage transitions, ESP32 J2 feedback, unexpected gripper movement, collision margin, whether `C21GRIP OK` and `C21SUPPORTED` completed.
6. `CAPTURE_LIVE_MACHINE_SOURCES.sh` can optionally collect extra **current** Ubuntu-only dependencies that were not available in this chat, preserving them for a future truly complete on-machine archive. Do not copy credential files or enormous build caches.

## I. Source access limitations (be candid)

History was cross-checked against **the conversation turns available in this session**, stored project summaries and previous chat context, previous `WeiHeng_C21N_PROJECT_MEMORY_2026-11-22(1).md`, stable-master `PROJECT_MEMORY.md`, `SOURCE_HISTORY.md` and `STATE_AND_TROUBLESHOOTING.md`, user-uploaded controller ZIP, V7 and operator patches, and retained Nov17–22 pasted code/log excerpts. This does **not** amount to a verbatim export of every message of all three named branching chats. Some old branch versions and the user's latest active filesystem are not directly available. Where physical confirmation is absent, it is explicitly marked. User may provide a chat export or a fresh laptop archive for an even more exact reconstruction.

**AVOID FOREVER:** Treating `A2=0.400` as ordinary READY; replacing the working C21N calibration, moving A4 last at approach, opening the gripper while carrying the bag, claiming offline tests mean a physical pass, pretending an unverified operator-trial patch is installed, or asking the user to re-explain the entire project without reading this memory.
