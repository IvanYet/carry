# HANDOVER: arm + nav bag pickup, 26 Nov 2026

Read [HANDOVER_2026-11-26.md](HANDOVER_2026-11-26.md) first; it covers the user's rules and the follow-me state. This file covers only the bag-pickup integration.

**Status:** code written and tested offline only. Nothing has run on the robot. Nothing is committed.

---

## 1. What was received and where it is

| Item | Location |
|---|---|
| Friend's live laptop sources (ZIP of 26 Nov 01:00) | `help me carry/arm_c21n/live_sources_2026-11-26/WeiHeng_ARM_LIVE_SOURCES/` (unmodified) |
| Earlier handover (23 Nov) | `help me carry/arm_c21n/WeiHeng_C21N_FULL_HANDOVER_2026-11-23/` (unmodified) |
| Bag YOLO model (`best_task1_yolo26.pt`) | Not in the new ZIP; it is in the old `HISTORY/SOURCE_ZIPS/arm_ws.zip` |

All of the previously missing pieces are now present: converter `v23_to_arm_base.py`, V2.3 detector, `start_camera.sh`, Orbbec driver source, Step37 MoveIt config with the `robot_arm` URDF, and the full `ACTIVE_C21N`.

**Arm meshes:** still missing. The TF URDF points at `/home/chiew/Downloads/step35_rviz_mesh_support/mesh/*.stl`. This only affects how RViz draws the arm. TF and planning don't use the meshes.

## 2. Which controller is actually on the laptop

`ACTIVE_C21N/arm_serial_ros_c20k.py` has sha256 `f030cb60…`. That is byte-identical to `SOURCE_FULL_ACTIVE_REFERENCE`, so the **V7 operator-trial patch IS installed**. Its pre-patch backup is in `V7_A2_040_OPERATOR_TRIAL_BACKUP/` (`7cbff307…`).

**Danger:** the bridge's default mode is V7 (`C21_POSTLIFT_MODE` defaults to `"V7"`), and `RUN_CYCLE.sh` doesn't set it. The orchestrator always starts the bridge with `C21_POSTLIFT_MODE=V6` and removes `C21_V7_OPERATOR_TRIAL`.

| Version | What it does | Physically proven? |
|---|---|---|
| C21N (21–22 Nov) | +13 mm / left 15 mm, wrist-first A0→A2→A4→A3→A1 approach | **Yes**, repeated grasps (one miss when the bag was shifted right) |
| V5 | Gripper `P` steps hold the arm frozen at the grasp pose | **Yes**, the user confirmed the close |
| V6 | `C21MOVE` does approach → auto 4-stage close → test lift → hold at A1 = −0.700 | Partly. It is the V5 close plus auto-start; physical logs include aborts, and no complete start-to-finish run is recorded |
| V6 A0 return patch | Release/return guard fix | Simulation only |
| V7 (+ operator trial) | Folded carry hold A2 = +0.400 | **Offline only. Not used.** |

The old manual `C21GRIP` path no longer exists in this code: `confirm_alignment` blocks it, and V6 grips automatically. So **V6 is the most-proven mode that can still run**, and the orchestrator uses it.

The friend's offline suite, run on a copy of the live `ACTIVE_C21N` with `PYTHONNOUSERSITE=1`:
- `test_package.py` and 10 other tests **PASS**.
- 4 older tests fail (`test_plan_move_grip`, `test_c21g`, `test_home_ready_c21h`, `test_5joint_ik_offline`). They expect the pre-V6 manual flow, an older home rule, or domain 37. They are stale tests, not new breakage.

## 3. Arm facts the integration relies on (taken from his code)

- **Bridge:** only reads commands when stdin is a TTY, so the orchestrator types into a pseudo-terminal. It publishes on domain 0:
  - `/arm_pose_preview/joint_states` (real encoders)
  - `/arm_hardware/status`
  - `/arm_hardware/raw_serial`
- **Firmware states:** 0 UNHOMED, 1 HOMING, 2 "READY" (= homed), 3 FAULT.
- **READY pose:** `[1.060, -0.350, 0.900, -1.500, -0.200]`. Gripper open 0.040, closed 0.005.
- **`capture_fresh.py` requires:**
  - both contacts `DIRECT_MEASUREMENT`
  - confidence ≥ 0.88
  - separation 0.060–0.095 m
  - RGB/depth gap ≤ 100 ms
  - data < 3 s old, camera timestamp ≤ 10 s
  - arm stationary at READY with gripper open
- **`plan_fresh_moveit.py` refuses** when:
  - the handle yaw differs by more than 8° from the reference (−31.8° in arm base_link)
  - the IK error is above 6 mm
  - the capture is older than 3 min
- **Success lines:** `C21N FORWARD CORRECTION: +13.0mm`, `FRESH IK`, `MOVEIT FULL-CYCLE PASS`, `FRESH PLAN SAVED`.
- **V6 lines:** `V6 APPROACH COMPLETE` → `V6 AUTO ALIGNMENT PASS` → `V6 AUTO LIFT HOLD`. Any failure prints `C21 ABORT:`.
- **Hard-coded paths** in his code: `~/Downloads/...`, `~/arm_orbbec_integration`, `~/orbbec_ws`, `~/arm_step37_offline_ws`, `~/Desktop/robocup-v1-main/models/`. The install script copies them there unchanged.

## 4. What was built

New package `navigation_ws/src/wei_heng_bag_pickup_orchestrator/`. No existing file was changed: not the follower, Nav2 config, nav URDF or any arm file.

| File | Role |
|---|---|
| `mission.py` | The state machine (pure Python) |
| `processes.py` | Starts, stops and watches the arm programs; the bridge pseudo-terminal; event parsing; command whitelist |
| `arm_checks.py` | Copies of his freshness, pose and plan checks, used to fail early with a clear reason |
| `geometry.py` | Approach goal and arm-camera fine correction |
| `orchestrator_node.py` | ROS wiring: nav domain 42 and arm domain 0 in one process (two contexts) |
| `config/bag_pickup.yaml`, `launch/bag_pickup.launch.py` | Settings and launch |
| `install_arm_sources.sh` | Copies his files into place and builds his two workspaces. **Not run yet.** |
| `test/` | Offline tests and a fake bridge |

### State machine

1. TASK_INITIALIZATION
2. ARM_HOMED: `H` at most once, and refused if the gripper isn't reported open
3. NAVIGATE_TO_BAG: D455 + YOLO `paper_bag` → Nav2 to a staging pose 1.0 m from the bag
4. ALIGN_WITH_BAG: slow closed-loop drive on odom with a LiDAR stop
5. CONFIRM_BASE_STATIONARY
6. ARM_READY: `C21READY` if needed
7. START_OR_VERIFY_ARM_NODES
8. WAIT_FOR_FRESH_BAG_DETECTION: Orbbec contacts; the fine base correction to his validated reference happens here (up to 2 tries, ≤ 15 cm / 15°)
9. CONVERT_BAG_COORDINATES
10. RUN_PLAN_FRESH
11. VALIDATE_PLAN
12. EXECUTE_PICKUP: `C21MOVE` (V6)
13. VERIFY_GRIP_AND_LIFT: encoders at hold, then **operator confirms grip**
14. CARRY_READY
15. CONTINUE_NAVIGATION: publishes `/bag_pickup/carry_ready = true`
16. DONE

The run ends at **FAULT** on any problem, or at **STOPPED_BEFORE_MOTION** when arm motion is off.

Why the final approach is not done with Nav2: Nav2 has `yaw_goal_tolerance: 3.14` and xy tolerance 0.15–0.25 m, and the bag sits inside the costmap inflation. Nav2 can't stop precisely enough, which probably explains the "stopped ~0.6 m off" result from the earlier bag test. Nav2 settings were not changed because they belong to follow-me.

### Safety built in

- **Motion is off by default:**
  - `allow_base_motion:=false` means no Nav2 goals and no `/cmd_vel`.
  - `allow_arm_motion:=false` means the arm only plans; no H, C21READY or C21MOVE is sent.
- **One bridge only:** it refuses to start if any process holds the arm serial port.
- **V6 only:** it refuses V7 and removes the operator-trial variable.
- **Never lowers or releases a bag:** C21GRIP OK and C21SUPPORTED are operator-only, through `/bag_pickup/operator_command`.
- **Base moves during arm motion** → `C21STOP` (stops axes, never opens the gripper).
- **No automatic retry of motion.** Only `PLAN_FRESH` (no motion) can be retried.
- **Stale data:** stale or inconsistent detection is refused, and a plan older than the current run is refused.
- **Refuses to start while the follower is running.** It checks for publishers on `/task2/follow_status`.

### Grip verification

There isn't any automatic grip check. The firmware gripper position is not force sensing, as the friend's own code says. The robot therefore waits at the V6 hold until someone calls `/bag_pickup/confirm_grip`.

A fully autonomous pickup would need one of these:
- the Orbbec checking that the handle sits between the jaws at the hold
- a current or force reading from the gripper servo

## 5. Tested vs not tested

| Tested here (no hardware) | Status |
|---|---|
| 29 offline tests: geometry, his real detection payload, rejections, plan parsing, fake bridge over a real pseudo-terminal, full mission, faults (abort, base moved, failed plan, stale data, blocked C21MOVE, stop request, no grip confirmation, no homing with possible bag) | PASS, 12 runs in a row |
| `colcon build --packages-select wei_heng_bag_pickup_orchestrator` | PASS |
| Real ROS node on a spare domain with the fake bridge: services, state topic, start → FAULT as expected (no joint feedback), stop, clean shutdown | PASS |

| **Needs supervised hardware tests** (in this order) |
|---|
| `install_arm_sources.sh`, Orbbec udev rule, his `test_package.py` on the robot PC |
| Arm programs start under the orchestrator; converter publishes base contacts (see TF gap below) |
| Dry run: arm at READY, bag placed by hand, both motion flags false → expect STOPPED_BEFORE_MOTION with a fresh plan |
| Measure the arm mount on the robot (`arm_mount_*`) and update `bag_in_base_*` |
| D455 bag detection and the approach with `allow_base_motion:=true`, arm NOT moving |
| Full pickup with `allow_arm_motion:=true`, E-stop in hand, unloaded run first |
| Driving with the bag at the V6 hold: does the bag block the LiDAR? (Austin Villa saw exactly this) |

## 5b. Install run on this PC (26 Nov, evening)

- `install_arm_sources.sh` copied all of the friend's folders to their expected `~` paths and extracted the YOLO model. The stale 23 Nov plan, detection and ready files were renamed to `*.from_snapshot_20261123`.
- **Step37 MoveIt workspace: built OK.** The launch file loads.
- His `test_package.py` on the installed `ACTIVE_C21N`: **PASS**.
- **Orbbec driver (`~/orbbec_ws`): build FAILED.** Two system packages are missing (needs sudo, user to run):

  ```bash
  sudo apt install ros-humble-image-publisher libuvc-dev
  ```

  ```bash
  cd ~/orbbec_ws && source /opt/ros/humble/setup.bash && colcon build
  ```

  Then add the udev rule (printed by the install script).
- **Detector environment fix:** the V2.3 detector needs `ultralytics`, which is only in `~/.local`. It is now started WITHOUT `PYTHONNOUSERSITE`; it doesn't import SciPy. Everything else keeps `PYTHONNOUSERSITE=1`. The detector started and waited for frames without crashing.

## 5c. First run against the real arm ESP32 (26 Nov, 19:00, motion off)

- Only the arm ESP32 was plugged in. The bridge connected, but the **firmware reported FAULT (J3) immediately**, at the home pose `0.05 0.30 -1.20 1.26 -1.52`, gripper `0.000`, before any command was sent. The mission stopped at TASK_INITIALIZATION as designed.
- To clear it: someone inspects the arm, then sends `R`, which then requires homing. `R` was not sent.
- The firmware sometimes prints `F unknown command '-'` on connect even when nothing has been sent. It is connect noise, not the orchestrator.
- **Bug found and fixed:** stopping the launch left the camera, detector, converter and MoveIt running.
  1. First fix: stop them all in parallel.
  2. Second problem: rclpy's own Ctrl+C handler never let cleanup run. The node now handles SIGINT/SIGTERM itself.
  3. Re-tested: Ctrl+C now gives "finished cleanly" with nothing left running. The only command the bridge sent was the shutdown `X` (stop).
- Note: if the node is SIGKILLed, its child programs can still be left running. Check with `ps` before restarting. The single-serial-owner check still protects the arm port.
- **Udev problem on this PC:** a catch-all rule in `/etc/udev/rules.d/` maps ANY ESP32 to `/dev/esp_wheels`, so right now `esp_wheels` points to the ARM board. Remove the last `SYMLINK+="esp_wheels"` catch-all line before running follow-me.

## 5d. User rule + arm-only bring-up test (26 Nov, 19:16)

- **User rule (given in chat, not in the friend's docs, which say "R after investigating"):**
  - At initialization, J3 FAULT → send `R` once → `H`.
  - Still J3 after that one `R` → stop and report a physical issue.
  - Homing at init happens whatever the gripper reads.

  This is implemented in `processes.init_arm`, used by both the mission and the test, and covered by 3 new tests (32 total, all passing).
- **New command: `ros2 run wei_heng_bag_pickup_orchestrator arm_bringup_test`.** It is arm-only, with no nav or wheels.
  - Runs: bridge → J3/R/H → C21READY → arm TF, camera, detector, converter, MoveIt → detection check → PLAN_FRESH.
  - Never sends C21MOVE.
  - `preview_joint_states.py` is deliberately NOT run: it publishes simulated joints on the real joint topic.
- **First real run:**

  | Step | Result |
  |---|---|
  | Bridge | PASS |
  | J3 → R | PASS (fault cleared, UNHOMED) |
  | H | PASS (homing + gripper sync complete) |
  | READY pose | PASS (`1.060 -0.350 0.900 -1.500 -0.200`, gripper 0.040). The arm was already at READY after homing, so C21READY was not sent |
  | arm_tf, detector, converter, MoveIt | All up |
  | Camera | FAIL: `astra_camera` not built (apt packages missing) |
  | Detection, PLAN_FRESH | FAIL as a result ("CAPTURE BLOCKED") |

  Commands sent (bridge log): `R`, `H`, `?` (the bridge's own gripper-sync probe), then `X` on shutdown. Nothing was left running.

## 5e. User rules, 26 Nov 19:25 (permanent)

- **Arm work uses ONLY the friend's independent arm URDF.** The arm TF now loads his Step37 URDF, `~/arm_step37_offline_ws/src/robot_arm/urdf/my_arm.urdf`. It has the same arm geometry as his `step35_rviz` TF copy (they differ only in mesh paths and a `ros2_control` block that `robot_state_publisher` ignores), so no coordinates change.
- **The nav URDF is never used for anything arm-related, and never edited.** The earlier mount defaults (x 0.10, yaw −1.01 from `chassis_to_arm_joint`) are removed from code, config and tests.
- **Follow-me is FROZEN.** Verify with `git diff | cmp - HANDOVER_uncommitted_changes_2026-11-26.patch`.
- **Orbbec at 19:20:** `2bc5:050b` (colour, `/dev/video2`, `/dev/video3`) and `2bc5:060b` (depth) are both connected. The driver is still unbuilt (apt packages missing) and the udev rule is not installed (the depth node is root-only).

## 5f. Camera fixed, full arm pipeline live (26 Nov, 19:40)

- The user installed `ros-humble-image-publisher libuvc-dev` and the Orbbec udev rule (with their password).
- The friend's ZIP lacked the Orbbec binaries. They were downloaded from github.com/orbbec/ros2_astra_camera (master, version 1.1.0, the same version as his; the three `.ini` files are byte-identical to his):
  - `libOpenNI2.so`
  - `OpenNI2/Drivers/liborbbec.so`
  - `OpenNI2/Drivers/libOniFile.so`

  They were copied into `~/orbbec_ws/src/.../openni2_redist/x64/` and `astra_camera` was clean-rebuilt. The first build had linked Ubuntu's generic `libOpenNI2.so.0`, which gave "Found 0 devices".
- **Camera OK:** Astra, serial AQCH542001J. Depth 30 Hz, colour 24 Hz, points 29.5 Hz.
- **TF gap RESOLVED:** the driver publishes its frames under `camera_link`, which is the end frame of the friend's arm URDF. The converter's base_link transform works.
- **Middleware:** all arm programs (and `arm_bringup_test` itself) run on ROS's default FastDDS, as on the friend's laptop. Under the nav CycloneDDS loopback config, the detector received 0 point clouds (big best-effort messages). The nav DDS config is untouched. A Cyclone process can still read the arm's small topics (tested: candidates at 16 Hz).
- **Full run, all 8 programs up:** bridge, homing/READY, arm TF (Step37 URDF), camera, detector, converter, MoveIt.
- **Detection rejected by the friend's own checks:**
  - handle gap 0.100 m (allowed 0.060–0.095)
  - confidence < 0.88
  - status `AUTO_RIM_UNCERTAIN`

  So PLAN_FRESH stopped with `CAPTURE BLOCKED: unexpected handle separation 0.100m`. That's the bag or its placement, not the software. The thresholds were not changed.

## 5g. Bag-size limit removed (user decision, 26 Nov 19:48)

- The user wants the pickup to adapt to any competition bag size; the rest of the algorithm stays unchanged.
- **Removed only the fixed 0.060–0.095 m handle-gap limit:**
  - in the friend's `capture_fresh.py` (line 46)
  - in the friend's `plan_fresh_moveit.py` (line 46)
  - in our `arm_checks.py`

  Each is replaced by "gap must be > 0". Originals plus sha256 are in `~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N/BAG_SIZE_LIMIT_ORIGINAL_BACKUP_20261126/`. To undo, copy the two files back.
- The detector's own shape checks are already proportional to the bag's size in the image, so they were not changed.
- **Unchanged:** confidence ≥ 0.88, yaw ±8°, +13 mm / left 15 mm, wrist-first order, V6 grip, MoveIt checks, and the fixed MoveIt bag box 0.15×0.10×0.20 m, which may be smaller than a big bag; review this before a real grasp.
- Friend's `test_package.py`: PASS. Our tests: 34 PASS.
- **Real run with the bigger bag:** gap 0.097–0.101 m is now accepted. It is blocked only by **confidence 0.69–0.76 (< 0.88)**. The confidence comes from `auto_rim_v23.py`: rim-line fit ratio 55 %, colour contrast 25 %, edge strength 20 %. So it's about appearance (bag colour, lighting), not size.

## 5h. Confidence limit lowered 0.88 → 0.65 (user decision, 26 Nov 19:51)

- Changed in the friend's `capture_fresh.py` (line 48), `ensure_moveit_scene.py` (line 34) and his `test_confidence088.py`, plus our `arm_checks.MIN_CONFIDENCE`.
- Originals plus sha256: `ACTIVE_C21N/CONFIDENCE_LIMIT_ORIGINAL_BACKUP_20261126/`.
- 0.65 is above the detector's own 0.60 floor; the bigger bag scored 0.69–0.76.
- Tests: friend `test_package.py` exit 0, `test_confidence088.py` PASS, ours 34 PASS.
- **Real run:** detection PASS, capture PASS, MoveIt scene PASS. **PLAN_FRESH: `MODEL BLOCKED: NO REACHABLE GRASP WITHIN 6.0mm`**, best 8.9 mm (extended A3) and 12.6 mm (original).
  - The bag handles are **113 mm farther, 50 mm sideways and 63 mm higher** than the friend's reference: about 0.65 m from the arm base instead of 0.55 m.
  - This is a real reach limit. The 6 mm IK tolerance was NOT changed; the friend's notes say never loosen it.
  - Fix: put the bag about 10 cm closer to the arm.

## 5i. Reach for bigger/farther bags (user request, 26 Nov 19:55)

- **Analysis:**
  - The friend's IK (`fresh_ik_c21f.py`) varies only A0, A2 and A3. A1 is fixed at −1.20 and A4 at 1.6013.
  - Freeing A1 does not help: its optimum sits at the C20J limit (−1.205) anyway.
  - The post-grip lift/lower uses absolute A1 angles (−1.185 … −0.70 … −1.20), so changing the grasp A1 would be dangerous. **A1/A4 and the lift path were NOT changed.**
- **Change:** a last-resort 10 mm fallback (`RELAXED_LIMIT_M`).
  - It is used only when both original 6 mm searches fail, so anything that passed before is solved exactly as before.
  - The mode name gets a `_RELAXED_10MM` suffix.
  - Backup: `ACTIVE_C21N/IK_TOLERANCE_ORIGINAL_BACKUP_20261126/`.
  - A first attempt that simply raised the limit to 10 mm broke the friend's tests (normal bags got sloppier solutions) and was reverted.
- **Friend tests:** same results as before the change (`test_package.py` PASS; the same 4 stale tests fail as on the untouched copy).
- **Real run:** detection PASS. The new capture needed 10.33 mm, just over 10 mm, so the plan was still blocked.
- **Model study on that target:**

  | Change | Best error |
  |---|---|
  | A3 to −0.175 (firmware margin) | 10.22 mm |
  | A3 to −0.15 (firmware limit) | 9.70 mm |
  | **Bag 1 cm closer** | **1.2 mm** |
  | Bag 2 cm closer | 0.0 mm |

  The bag sits right at the edge of the arm's reach. Distance is the lever, not tolerance or joint limits. In the full task, the base approach should put the bag about 2+ cm inside reach.

## 5j. FIRST FULL ARM-ONLY PASS (26 Nov 19:57)

- The bigger bag was moved more than 2 cm closer. **All 10 arm_bringup_test steps PASS.**
- Detected midpoint `[0.347, 0.499, -0.083]` (85/13/55 mm from the reference).
- **FRESH IK 0.0 mm in the ORIGINAL A3 envelope** (neither extended nor relaxed was needed): `[0.993, -1.2, 1.109, -0.711, 1.6013]`.
- **MOVEIT FULL-CYCLE PASS** (2135 states; approach 938). **FRESH PLAN SAVED.**
- Not yet done: C21MOVE (real pickup). The plan goes stale within about 3–5 minutes or on any arm move; rerun PLAN_FRESH before C21MOVE. The MoveIt bag box (0.15×0.10×0.20 m) is smaller than this bag.

## 5k. FIRST REAL V6 PICKUP RUN (26 Nov ~19:59, user at E-stop)

- Ran `ros2 run wei_heng_bag_pickup_orchestrator arm_bringup_test --pickup` in Terminal tab "arm pickup".
- Steps 1–6 PASS, then the V6 sequence: C21MOVE accepted → **V6 APPROACH COMPLETE** → **V6 AUTO ALIGNMENT PASS** (4-stage close) → test lift → **V6 AUTO LIFT HOLD**.
- Hold joints `[0.995, -0.700, 1.105, -0.707, 1.601]`, gripper 0.005 (closed).
- The controller reported no abort. Whether the bag is physically held must be confirmed by eye (no force sensing).
- The runner then waits for the operator: `C21GRIP OK` (lower), then `C21SUPPORTED` (release + READY) once the bag rests on the floor. These can be typed in the tab or written to `~/.ros/bag_pickup_logs/arm_cmd`.

## 5l. First real pickup MISSED; recovered to READY (26 Nov ~20:06)

- **User report:** the gripper landed "a bit to the right", hit the handle, and the handle did not go between the pads. The V6 software flow ran without an abort; the gripper closed on nothing.
- **Recovery** (new `arm_bringup_test --recover`):
  1. `C21STOP` ends the cycle.
  2. `C21SYNCOPEN` opens the empty gripper at the hold height.
  3. Manual `A` moves in the friend's return order A1 → A3 → A4 → A2 → A0 bring it to READY.

  This avoids `C21GRIP OK`, which would lower the closed gripper back into the handle. The first try stopped at A2 because the wrist was still settling after the big A4 turn; a retry on "wait for stationary" was added and the second run reached READY with the gripper open.
- **Why it missed (analysis):** the friend's target is *reference grasp point + (rim midpoint shift) − 35 mm forward + 15 mm toward the camera-left contact*. It assumes the handle top sits at the same offset from the rim as on his bag. Three things differ here:
  - this bag's handles are wider (100 vs 76 mm) and taller (+54 mm);
  - it is rotated 5.6°;
  - it is 85 mm farther than the reference.

  The camera mount is uncalibrated (`camera_mount_calibrated: False`), so errors grow with distance from the reference. His notes record the same thing: a right-shifted bag missed despite 0 mm IK error.

## 5m. Adaptive left correction + second real pickup (26 Nov ~20:10)

- The user reported the first try missed 2–3 cm to the robot's RIGHT (user facing the same way as the robot = the camera-left direction, so no nav URDF is needed).
- **Changed (backup in `ACTIVE_C21N/LEFT_CORRECTION_ORIGINAL_BACKUP_20261126/`):**
  - `lateral_c21k.py`: `adaptive_left_m()` = 15 mm + (horizontal handle gap − 75.1 mm), with a 3 mm deadband and a 50 mm cap. The bound was widened from 10–20 to 10–50 mm.
  - `plan_fresh_moveit.py`: uses it and prints the real value.
- The friend's bag still gets exactly 15.0 mm. Friend tests: same results as before (`test_package.py` and `test_left_15mm_c21k.py` PASS; the same 4 stale tests fail).
- The bridge banner still prints "LEFT 15mm": that is hard-coded text in the friend's bridge (cosmetic, not changed).
- **Second try:** plan used a left correction of **37.9 mm**. Bag midpoint delta from the reference was (35, 24, 55) mm, so the bag had been pushed closer by the first try. IK 0.0 mm.
  - V6: approach → alignment pass → 4-stage close → **AUTO LIFT HOLD**.
  - Hold joints `[1.105, -0.700, 1.161, -0.832, 1.601]`, gripper 0.005.
  - Whether the bag is held must be confirmed by eye.

## 5n. Adaptive forward pull-back + third real pickup (26 Nov ~20:15)

- The second try was aligned left/right but went 2–3 cm PAST the handle (too far forward).
- **Added `adaptive_forward_pullback_m()`** in `lateral_c21k.py`: 1.1 × (horizontal handle gap − 75.1 mm), with the 3 mm deadband and a 40 mm cap. It is applied in `plan_fresh_moveit.py` AFTER the unchanged +13 mm C21N target, along his `FORWARD_UNIT_BASE`.
  - The plan JSON still records `c21n_forward_offset_m` 0.013 and retreat 0.035, so the bridge's strict version lock accepts it.
  - New fields: `adaptive_forward_pullback_m` and `adaptive_left_m`.
  - Backup: `ACTIVE_C21N/FORWARD_PULLBACK_ORIGINAL_BACKUP_20261126/`.
  - Friend's bag: 0 mm. Friend tests: same results as before.
- Recovery to READY was a clean single run (the retry fix works).
- **Third try:** pull-back 22.1 mm, left 35.1 mm, IK 0.0 mm, then the V6 sequence through AUTO LIFT HOLD. Hold joints `[1.114, -0.700, 1.245, -0.979, 1.601]`, gripper 0.005. Waiting for the user's visual check.
- **User confirmed the bag WAS HELD**: the first successful big-bag pickup. `C21GRIP OK` was sent and the bridge reported `LOWERING DONE at original pickup floor pose`. `C21SUPPORTED` is pending the user's floor check.
- **`C21SUPPORTED` sent after the user confirmed floor support: `C21 COMPLETE: bag released; gripper OPEN; arm at READY`.** This is the FIRST recorded physical start-to-finish V6 cycle, including the V6 A0 release/return patch that had only been simulated before.
- **Note:** both adaptive gains (left +1 mm/mm, pull-back 1.1 mm/mm) are fitted from ONE bag. Verify them with a second bag size.

## 5o. Fourth real pickup, bag moved by user (26 Nov ~20:19)

- Midpoint delta from the reference: (87, 25, 61) mm, yaw −37.8° (farther than the 3rd try).
- Pull-back 25.2 mm, left 37.9 mm, IK 0.0 mm (original envelope).
- V6 sequence through AUTO LIFT HOLD. Hold `[1.037, -0.700, 1.181, -0.846, 1.601]`, gripper 0.005. **User confirmed the bag was HELD (2nd successful big-bag grasp, at the farther spot where try 1 had missed).** `C21GRIP OK` → `LOWERING DONE`; `C21SUPPORTED` → `C21 COMPLETE: bag released; gripper OPEN; arm at READY`. **Second full physical V6 cycle, two in a row.**

## 5p. Firmware limits, crash guard REMOVED, A3 scan (user decisions, 26 Nov ~20:30)

**User decisions:**
- Use the firmware joint limits instead of the friend's package limits.
- Remove the C20C2 A1/A3 crash guard as well (the user was told it came from a real front-plate crash).
- Scan with A3.
- "Rotate base to face bag" for grabs at new angles.

**Changes in ACTIVE_C21N** (backup in `FIRMWARE_LIMITS_ORIGINAL_BACKUP_20261126/`):
- `sequential_gate_c20k.guard()`: uses firmware `LIMITS` instead of `SAFETY_LIMITS`; the incident-combination check is removed.
- `cycle_preflight_c21c.permit_manual_axis`: the incident check is removed.
- `home_ready_gate_c21g`: the incident check is disabled.
- `cycle_gate_c21.RELEASE_A0_FLOOR`: 0.900 → 0.045.
- `fresh_ik_c21f`: a third IK search over the firmware range (0.025 inside), tried after the two original envelopes and before the 10 mm fallback.

**Friend tests:** 3 more fail, all because they assert the removed protections:
- `test_actual_home_c21j`
- `test_home_ready_rollback`
- `test_package` line 21

With only line 21 skipped (on a scratch copy), the rest of `test_package.py` passes.

**A3 scan** (`arm_bringup_test --pickup`, or `--force-scan` to scan even when the bag is visible):
- From READY, tilt A3 up in 0.08 rad steps to −0.90 (the camera looks from about 0.49 m out to about 1.0 m), waiting for the arm to be still and for a fresh valid detection at each step.
- **It stops at the first detection**, reports distance and azimuth, tilts back to READY, re-measures there, then plans and picks up.
- If the bag is visible only when tilted: beyond 0.68 m → "move robot/bag closer"; otherwise → "move the bag into the READY view".
- Fake-arm tests: PASS.

**Geometry note:** the READY view (about 0.49 m) already covers the arm's reach (successful grasps at 0.59–0.66 m). The scan mainly finds bags too far for the arm alone, which the robot base must then approach.

**NOT implemented yet:** "rotate base A0 to face the bag". An A3 scan barely changes the viewing azimuth (about 55°), so it is rarely needed. The scan reports the azimuth offset. Capture and planning still need the arm at the standard READY pose.

## 5q. Real A3 scan + wrist-follows-handle (26 Nov ~20:36)

- **Real `--force-scan`:** A3 tilted to −1.42, the bag was detected, and the **scan stopped immediately** (0.63 m from the arm base, −5° azimuth). It then returned to READY and re-measured: OK.
- **First plan blocked** by the friend's ±8° handle-yaw check: the bag had landed turned **−18.4°** after the previous release.
- **Fix:** wrist A4 (`joint_4`, roll about the gripper axis, which does not move the fingertip) now follows the handle.
  - `lateral_c21k.align_wrist_to_handle()` turns the jaw line by the handle's deviation from the reference.
  - Handle at the reference angle → A4 = 1.6013 exactly.
  - The yaw limit is now 60°. The search takes the solution nearest 1.6013 and refuses a turn of more than 1.3 rad. A first version picked the 180°-flipped wrist (−1.30); `test_package` stopped that plan before any motion, and it was fixed.
  - The friend's `test_package.py` line 21 was updated to match the removed guard; it passes again.
  - Backups: `ACTIVE_C21N/WRIST_YAW_ORIGINAL_BACKUP_20261126/`.
- **Real run:** wrist A4 1.8353 for handle −50.5°, pull-back 26.6 mm, left 39.2 mm, IK 0.0 mm, MoveIt full-cycle PASS (2229 states). V6 sequence through AUTO LIFT HOLD; hold `[1.047, -0.700, 1.137, -0.730, 1.835]`, gripper 0.005. **User confirmed a FLAWLESS pickup of the bag sitting slanted (−18.5°) relative to the robot**: the first grasp using the wrist-follows-handle rule. Lowered and released: `C21 COMPLETE ... arm at READY` (third full physical cycle).

## 5r. A0 + A3 search and base-face rotation (26 Nov ~20:50)

- **Trigger:** the restore-point trial bag was slanted to the LEFT, and the A3-only scan saw no bag in any frame (1173 × NO_BAG_RGB).
- **Search** (`arm_bringup_test --pickup`; `--force-scan` scans even when the bag is visible from READY):
  - A0 offsets 0, ±0.25, ±0.50, ±0.75 rad (up to ±43°) around READY 1.06.
  - At each A0: A3 −1.50 / −1.38 / −1.26 / −1.14. A3 is tucked back to −1.50 before every base turn.
  - **It stops at the first detection.** It then turns the base to face the bag (A0 = 1.06 + bag direction − reference direction; no turn within 8°), re-measures there, plans and picks up.
- **Base-face in the friend's code** (backup `ACTIVE_C21N/BASE_FACE_ORIGINAL_BACKUP_20261126/`):
  - `capture_fresh.py`: READY means A1..A4 at READY; A0 may be anywhere in the firmware range.
  - `cycle_gate_c21.py` start check: the same, and the start must still match the plan's own start (all 5 joints).
  - `plan_fresh_moveit.py`: the contacts are turned back by rot = q0[A0] − 1.06; the UNCHANGED planner runs in that straight-ahead frame (base_joint axis = base_link z through the origin, so this is exact); goal A0 += rot. MoveIt validates the real return (A0 → 1.06 − rot in that frame). The plan records `base_face_rotation_rad`.
- **Offline:** turned bags of ±25° and +40° give the straight-ahead plan with only A0 shifted, and the fingertip exactly on the turned target (0.00 mm). Friend tests: the same results as before (`test_package` PASS). Fake-arm search found a +20° bag at A0 1.31 and faced it at A0 1.4091.

## 5s. First real A0 search + base-face pickup (26 Nov ~20:50)

- Bag slanted to the left. Straight-ahead pass (A0 1.06, A3 −1.50 … −1.14): no bag. A0 turned to 1.31: **found at A3 −1.50, 0.61 m, 10.0° left; search stopped**.
- **Faced the bag at A0 1.2344 (+10.0°)**, re-measured, planned.
- **Plan:**
  - base-face rot +10.0°, wrist A4 1.3853 (handle −16.3°)
  - pull-back 32.8 mm, left 44.8 mm
  - IK **5.86 mm**: at the edge of the ORIGINAL envelope, with straight-ahead A0 at its 1.17 upper bound. The facing angle came from the rim midpoint, while the larger left correction pushes the grasp point further left.
  - MoveIt full-cycle PASS (2015 states); real goal A0 1.3446
- V6 through AUTO LIFT HOLD; hold `[1.345, -0.700, 1.228, -0.982, 1.385]`, gripper 0.005. **User confirmed the bag was HELD**: the first pickup using the A0 search + base-face rotation. `C21GRIP OK` → LOWERING DONE.
- **Release incident:** after LOWERING DONE the runner exited by itself (its own shutdown `C21STOP`; the bridge never got `C21SUPPORTED`). There was no traceback because the output was piped through grep. It did not reproduce on the fake arm with the same 45 s pause; the most likely cause is an interrupt reaching the Terminal tab. The arm stayed at the floor pose with the gripper closed on the handle.
  - Recovered with `--recover` (open the gripper at the floor pose, then A1 up → A3 → A4 → A2 → A0 → READY), which is equivalent to the friend's release + return. READY reached, gripper 0.040.
  - The runner now prints any stop signal (SIGINT/SIGTERM/SIGHUP) and any traceback as `[arm_test]` lines, and saves `arm_test_error_*.log`.
- **Possible improvement:** face the *grasp target* rather than the rim midpoint, so the straight-ahead A0 lands near 1.07 (the centre of the tested envelope) instead of its edge.

## 5t. Restart, homing fixes, full trial (26 Nov ~23:30–23:47)

- **Homing problems, in order:**
  1. A bridge started with `!` ran headless: no TTY, so the `H` typed by the user was never read. It was stopped by the user.
  2. The next trial started in J3; `R` cleared it, then `H` hit a firmware fault: `joint_1: encoder on mux channel 1 stopped answering`. The user restarted the arm power.
  3. `H` was then lost while the ESP32 was booting (`F unknown command ' '`; opening the port resets it). **Fix:** `init_arm` waits 2 s after connect and re-sends `H` once if homing has not started within 8 s. Homing timeout raised to 240 s.
  4. Homing then worked, but the friend's AUTO GSYNC refused: A4 drifted 0.0054 rad (> 0.005) while the gripper opened. **Fix:** before `C21READY`, the runner sends `C21SYNCOPEN`. With the gripper already open it completes without motion (`HOMING + GSYNC COMPLETE: gripper already reports OPEN; READY unlocked`).
- New `arm_bringup_test --home` mode (J3 → R once → H), tested on the fake arm.
- **Full trial:**
  - homed → sync → READY → search (A0 1.06: not seen at A3 −1.50, **found at A3 −1.38**, 0.57 m, −2.7°, no base turn needed) → plan:
    - wrist A4 1.757 (handle −42.3°)
    - pull-back 36.6 mm, left 48.3 mm (gap ≈ 108 mm)
    - IK 2.2 mm, MoveIt PASS
  - V6 through AUTO LIFT HOLD: hold `[1.096, -0.701, 1.178, -1.081, 1.756]`, gripper 0.005. **User confirmed the bag was held.** `C21GRIP OK` → LOWERING DONE → `C21SUPPORTED` (the user authorised release in advance) → `C21 COMPLETE: bag released; gripper OPEN; arm at READY`. The release worked through the operator pipe this time.

## 6. Open problems (ask the friend)

1. ~~**TF gap**~~ RESOLVED 26 Nov 19:35 (driver parent frame is `camera_link`). Old note: the Orbbec driver publishes `arm_camera_link → arm_camera_color_optical_frame`, but the arm URDF ends at `camera_link`. Nothing in the ZIP connects `camera_link` to `arm_camera_link`, yet the converter worked on his laptop. Ask him what linked them, for example a `static_transform_publisher` in another terminal. Until then the converter will print `TF unavailable` and the mission will fault at WAIT_FOR_FRESH_BAG_DETECTION.
2. **Arm meshes:** missing (`step35_rviz_mesh_support`). They only affect RViz.
3. **Arm mount on the robot is NOT SET.** `arm_mount_*` and `bag_in_base_*` default to `.nan`. They must be measured on the real robot. They must **never** be taken from the nav URDF, whose arm dimensions are wrong (user rule, 26 Nov). While they're unset, the base approach and the base fine correction refuse; arm-only steps run normally.
4. **No release step at the destination.** The bag is put down through operator commands (`C21GRIP OK`, then `C21SUPPORTED`) after V6 lowers. V6's release-return patch has no physical full-cycle run on record.
5. **Pointing at a bag** is not implemented. The robot picks the most confident `paper_bag`.
6. **RViz:** Step37 MoveIt starts RViz. That's fine with a display; headless needs the launch changed, which belongs to him.

## 7. Commands

Install, once, after reading the script:

```bash
bash "/home/hao/Desktop/help me carry/task2_with_nav/task2_with_nav/navigation_ws/src/wei_heng_bag_pickup_orchestrator/install_arm_sources.sh" "/home/hao/Desktop/help me carry/arm_c21n"
```

Build only this package:

```bash
cd "/home/hao/Desktop/help me carry/task2_with_nav/task2_with_nav" && source ros_env.sh && cd navigation_ws && colcon build --symlink-install --packages-select wei_heng_bag_pickup_orchestrator
```

Offline tests:

```bash
cd "/home/hao/Desktop/help me carry/task2_with_nav/task2_with_nav/navigation_ws/src/wei_heng_bag_pickup_orchestrator" && PYTHONNOUSERSITE=1 python3 -m pytest -q test -p no:cacheprovider
```

Run, terminal 1 (robot stack, as usual):

```bash
source "/home/hao/Desktop/help me carry/task2_with_nav/task2_with_nav/ros_env.sh" && ros2 launch task2_follow online_slam_nav.launch.py
```

Run, terminal 2 (orchestrator; starts all arm programs itself; safe defaults, no motion):

```bash
source "/home/hao/Desktop/help me carry/task2_with_nav/task2_with_nav/ros_env.sh" && ros2 launch wei_heng_bag_pickup_orchestrator bag_pickup.launch.py
```

Add `allow_base_motion:=true` and/or `allow_arm_motion:=true` only for supervised tests.

Control, terminal 3:

```bash
source "/home/hao/Desktop/help me carry/task2_with_nav/task2_with_nav/ros_env.sh" && ros2 topic echo /bag_pickup/state
```

```bash
ros2 service call /bag_pickup/start std_srvs/srv/Trigger
```

```bash
ros2 service call /bag_pickup/stop std_srvs/srv/Trigger
```

```bash
ros2 service call /bag_pickup/confirm_grip std_srvs/srv/Trigger
```

```bash
ros2 topic pub --once /bag_pickup/operator_command std_msgs/msg/String "{data: 'C21STATUS'}"
```

Logs (bridge, camera, detector, converter, MoveIt, every PLAN_FRESH run): `~/.ros/bag_pickup_logs/`.

## 8. Rollback

- The follow-me code is untouched. The emergency tag `known-good-2026-11-25` and `HANDOVER_uncommitted_changes_2026-11-26.patch` still work as before.
- To remove the integration, delete `navigation_ws/src/wei_heng_bag_pickup_orchestrator/` and `navigation_ws/{build,install}/wei_heng_bag_pickup_orchestrator/`.
- `install_arm_sources.sh` only adds folders under `~`. Remove them to undo; it never overwrites existing ones.
- Never run the orchestrator and a manual `RUN_CYCLE.sh` at the same time. The orchestrator refuses if the port is busy.
