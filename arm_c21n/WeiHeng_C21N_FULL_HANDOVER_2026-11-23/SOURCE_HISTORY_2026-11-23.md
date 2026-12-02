# Source revision ledger — Wei Heng C21N, through 23 Nov 2026

**Priority for future work:** user-uploaded seven-file V5/V6 controller snapshot > C21N stable master > historical C20K/C20J. For latest V7 experiments, overlay the full V7 patch and then the operator-trial patch, **but confirm current laptop hashes before any installation**. The packaged `SOURCE_FULL_ACTIVE_REFERENCE/` already includes these layers and passed software-only tests. Do not treat that reference as confirmed installed state.

## Code layout (authoritative within this handover)

- `SOURCE_FULL_ACTIVE_REFERENCE/`: merged complete Python source and launchers from actual available source evidence. `cycle_gate_c21.py` is user's grip+release fix, `cycle_gate_c21g.py` is V6 one-command pickup, `cycle_gate_c21v7.py` adds V7 folded hold, `v7_path.py` sets exact A2=.4 target, `v7_audit.py` is default physical geometry audit, `arm_serial_ros_c20k.py` is latest operator-patch bridge. `RUN_CYCLE.sh` sets ROS_DOMAIN_ID=0; does not itself add a second owner. `PLAN_FRESH.sh` sets domain 0 then domain 37 with restored scene.
- `HISTORY/SOURCE_ZIPS/WeiHeng_CURRENT_CONTROLLER_FOR_V7.zip`: **actual user-uploaded** controller seven files, not recreated from memory.
- `HISTORY/SOURCE_ZIPS/WeiHeng_C21N_Stable_Master_2026-11-22(1).zip`: exact Nov22 full baseline with historical archives, docs, tests.
- `HISTORY/SOURCE_ZIPS/WeiHeng_C21N_V7_LIFTED_A2_040_2026-11-23.zip`: initial V7 integration, certificate-gated by default.
- `HISTORY/SOURCE_ZIPS/WeiHeng_C21N_V7_A2_040_OPERATOR_TRIAL_2026-11-23.zip`: most recent *issued* two-file V7 patch with explicit operator-trial opt-in.
- `HISTORY/REFERENCE_CODE/*`: older C20J/C20K source, posted firmware (not necessarily flashed), and user's earlier Ubuntu/ROS workspace ZIPs.
- `TESTS/`: copy of V7 dedicated tests. Baseline tests live in `SOURCE_FULL_ACTIVE_REFERENCE`.

## Chronological engineering and incident decisions

**17–19 Nov:** ESP32-S3 firmware + ROS2 Humble bridge; single serial port owner; ROS feedback `J 2`, `?`, encoder diagnostic `E`; ROS domain 0 camera & bridge, domain37 offline MoveIt. Orbbec V2.3 depth camera direct-measured bag handle candidates and MoveIt box/floor obstacles. Early test uses `Step37C19` manual physical carry: archived joint estimate `[1.0836,-0.6451,.9315,-1.2501,1.5892]` from historical chat (not active reference). C20C2 deep A1+negative A3 generated a real front-plate collision, E-stop used; preserve this incident record and physical exclusion.

**20–21 Nov:** C20J +48mm first worked in a prior bag configuration but overshot later. C21K left correction 15mm; C21L A4-before-down approach corrected wrist-pad push; C21M +33mm remained forward; C21N +13mm physical grasp success, 0.88 confidence threshold, proper LEFT/RIGHT direct contacts. Actual C21N pickup order A0,A2,A4,A3,A1; `C21MOVE` reached with jaws open; separate `C21GRIP`/`C21GRIP OK` stages. Subsequent repeated physical C21N successes were user-reported after laptop reboot scene repair. A shifted-right bag physically missed despite IK error 0mm. Keep empirical calibration frozen when only modifying lift.

**22 Nov:** Stable master assembled with complete `ACTIVE_C21N/`, environment commands and project memory. `ensure_moveit_scene.py` fixed bag/floor disappearance after reboot; requires offline execution disabled. Homed→READY order A0,A1,A2,A3,A4; post-release return A1,A3,A4,A2,A0. Homing feedback upper limit readback epsilon 0.002 rad; A0 motor endpoint around 1.051 accepted with .012rad tolerance. No guaranteed automatic restart after E-stop/abort while bag hanging.

**23 Nov, ~01:00–02:00 MYT:** V5 fixed servo close `P` unexpectedly moving arm axes by freezing all five joint targets at the previously approved grasp pose during each gripper step. User explicitly confirmed it closed the bag successfully. This is the key physical success to preserve. V6 built as `C21MOVE` one-command approach, automatic 4-stage close, short test-lift, full A1=-0.700 intermediate lift and HOLD. Only `C21GRIP OK` lowers and `C21SUPPORTED` releases/returns READY. V6 source now in user-uploaded seven-file Nov23 snapshot.

**23 Nov return incident:** user submitted real feedback `[.9304,-1.2006,1.0339,-.7976,1.6008,.013]`, `C21 ABORT: A0 outside conservative C20J limits; X sent`; soon `[.9275,-1.2006,1.0339,-.7976,1.6008,.020]`; release opened partly and never reached normal READY. Root cause old pickup workspace low A0 threshold being applied during RELEASE. Return patch in user's later uploaded `cycle_gate_c21.py` changes post-grip release/return A0 check within .030rad fresh approved grasp and A0 floor .900, freezes arm target through four release `P` steps and `.012` arrival tolerances. It passed simulated floor-release + READY regression; **no proven postpatch physical full-cycle success** documented.

**23 Nov V7 target change:** user insists V7 *lifted hold* is `[1.060,+.200,+.400,-1.500,-.200,.005]`. Original A1-first path would raise gripper proxy ~0.71m from ~0.28m, not desired. Revised V7 full source uses synchronized `P` waypoints with <=0.012rad per-axis step from the V6 A1=-0.7 intermediate hold; reverse fold before V6 lowering. Software simulation: 302 coordinated fold+unfold `P` waypoints, V7 hold achieved, release/return to READY, no ROS/motor access. Do not substitute A2 .4 into normal READY or move it first while A1 remains -0.7.

**23 Nov audit issue and operator patch:** V7 default bridge installed and started enough to show `C21START BLOCKED: V7 needs offline attached-bag/shield audit: c21_v7_attached_audit.json` with J2 ~`[1.0509,-.3497,.9001,...]`; default `v7_audit.py` itself blocked because `v7_shield_geometry_TEMPLATE.json` lacks actual front-shield measurements. User objected to editing JSON. The last issued patch (`WeiHeng_C21N_V7_A2_040_OPERATOR_TRIAL_2026-11-23.zip`) changes **only** `arm_serial_ros_c20k.py` and `cycle_gate_c21v7.py` and requires explicit `C21_POSTLIFT_MODE=V7 C21_V7_OPERATOR_TRIAL=1`. It skips the *separate* certificate requirement in trial mode; old incident combo, firmware limits, fresh C21N plan, encoder watchdogs and release sequence remain. Strict source hash install/rollback tests passed in assistant environment. **User did not yet provide proof the patch ran or that V7 moved physically.**

## Tested source reconstruction

We built `SOURCE_FULL_ACTIVE_REFERENCE/` by copying all active files from `Stable_Master`, overlaying the exact 7 uploaded files (each sha256 checked against the original V7 installer fingerprint), overlaying full-V7 source, validating those two hashes against the operator patch's required `original` hashes, then overlaying the operator-patch two target files. Hashes match expected `target` fingerprints. Offline tests: `test_operator_trial.py`, `test_v7_state_machine.py`, `test_package.py` (all PASS). These tests issue NO serial/ROS/motor commands; they cannot assert collision-free loaded carry.

## Important expected logs

- Correct grasp plan: `C21N FORWARD CORRECTION: +13.0mm`, `C21K CAMERA-LEFT ... 15.0mm`, `MOVEIT FULL-CYCLE PASS`, `FRESH PLAN SAVED`.
- V7 terminal startup: mode V7 and `C21_V7_OPERATOR_TRIAL=1` **only if last patch installed and explicitly intended**. `C21MOVE` alias `C21START` initiates; will block for missing fresh plan or wrong controller mode.
- V7 successful software state: `V7 LIFTED HOLD COMPLETE: A0=1.060 A1=+0.200 A2=0.400 A3=-1.500 A4=-0.200 GRIP=0.005`.
- After hold: `C21GRIP OK` inverse synchronized fold/return to original grasp; V6 A1 lowering; floor-supported `C21SUPPORTED` opens .010/.020/.030/.040 and returns to normal READY (A2=.900), not V7 carry A2=.400.

## Non-current code and not-known facts

- Archives with C20K motor code or old firmware are historical, not current. Do not flash them without first diffing with the actual flashed board source. Board's latest flashed changes may not be present in a file archive.
- Some previous conversation branches may have earlier candidate names/code not included in these ZIPs. This is a **reconstructed history**, not a verbatim export of each of the three chat branches.
- External `~/arm_orbbec_integration`, `~/orbbec_ws`, `~/arm_step37_offline_ws` and camera detection program current files have **not** been directly copied from the user's laptop in this session. The bundled `arm_ws.zip` and `robot_base_arm_ws-main.zip` are older user-uploaded snapshots, not proof of current live source trees.
- The exact current installed code and current physical pose cannot be inferred from a historical `J 2` line. Verify first with source hash + live feedback.
