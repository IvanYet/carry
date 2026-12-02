# Wei Heng C21N V7 — exact A2 = 0.400 rad **lifted** posture

This is a **real serial-controller integration**, built against the exact seven working source files provided on 23 November 2026. It does **not** overwrite the working `cycle_gate_c21.py` four-step gripper, `cycle_gate_c21g.py` automatic pickup, return-to-READY fix, `sequential_gate_c20k.py` or MoveIt camera calibration.

## The V7 motion behavior (when validated and enabled)

- On a fresh collision-approved plan, `C21MOVE` starts your working wrist-first fresh approach, four-stage automatic gripper closing and short test-lift; then raises A1 to −0.700 as before.
- **New**: the post-lift arm moves in short simultaneous multi-joint `P` waypoints, each with encoder-settled confirmation, into **A0 +1.060, A1 +0.200, A2 +0.400, A3 −1.500, A4 −0.200 rad**, gripper **0.005 m** (nominal servo closing command). Prints `V7 LIFTED HOLD COMPLETE` and stops axes.
- `C21GRIP OK` verifies the held posture, then **reverses the coordinated fold** and follows the original V6 lowering steps.
- `C21SUPPORTED` after the bag is physically supported on the floor opens the gripper in four stages and returns to standard READY (including the installed A0 return correction).

**V7 is not V6**. A2=0.400 is **during loaded lifted HOLD**, not after release and not in the READY configuration. No ESP32 reflash required.

## Hardware movement interlock

The attached robot URDF does not contain fully verified front-shield/base-plate collision geometry, and the gripper has no force sensor. The new V7 fold crosses the previous C20J grasp-only envelope for A1/A2. Therefore V7 only accepts `C21MOVE` if a fresh, exact-plan **MoveIt domain-37 attached-bag and measured-shield collision audit** passes; this is separate from the original C21N `MOVEIT FULL-CYCLE PASS` which only validated the original V6 lift/lower sequence. The existing C20C2 physical incident A1/A3 restriction and ESP32 limits remain in force. A model pass alone is not proof of physical safety: carry out supervised unloaded validation before any loaded trial.

**DO NOT** turn template booleans to true without physically measuring the shield and base plate. The template deliberately has no made-up dimensions. Do not enable this trajectory using a fabricated JSON receipt or stale bag coordinates.

## Install (no robot movement)

Ensure empty gripper and stop the only serial bridge (`Ctrl+C` in Terminal 1). Then:

```bash
cd ~/Downloads
unzip -o WeiHeng_C21N_V7_LIFTED_A2_040_2026-11-23.zip
python3 WeiHeng_C21N_V7_LIFTED_A2_040_2026-11-23/install.py --install
```

The installer accepts only the exact provided source fingerprint, backs up the original files, changes the `arm_serial_ros_c20k.py` bridge and adds `cycle_gate_c21v7.py`, `v7_path.py`, `v7_audit.py`. Offline regression simulates grip → full V7 hold → inverse fold → lower → release → READY. **No ROS/USB/serial is opened by installation**.

If you have no measurements yet, you can still run previous working V6 safely using:

```bash
cd ~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N
C21_POSTLIFT_MODE=V6 ./RUN_CYCLE.sh
```

## Required V7 trajectory audit

1. Record **real dimensions and base-frame centers** of every front-shield and base-plate bounding box in `v7_shield_geometry.json`, using the packaged `v7_shield_geometry_TEMPLATE.json` as a starting point. Do not invent positions. Boxes may overapproximate real surfaces to conservatively cover uncertainty.
2. Start your standard ROS/Orbbec/MoveIt offline services, home/READY with empty gripper, and run `./PLAN_FRESH.sh`. Require the usual success and directly measured two contacts.
3. Place your measured geometry JSON into `ACTIVE_C21N/v7_shield_geometry.json` and run the following **in ROS_DOMAIN_ID=37 only**:

```bash
cd ~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N
source /opt/ros/humble/setup.bash
source ~/arm_step37_offline_ws/install/setup.bash
export ROS_DOMAIN_ID=37
python3 v7_audit.py --geometry ./v7_shield_geometry.json
```

If the audit passes, it saves `c21_v7_attached_audit.json` beside the **exact fresh plan**. It temporarily removes the stationary bag box, attaches it rigidly to `gripper_base`, adds measured shield boxes, checks each <=0.012-rad joint waypoint and all 32 corners of the +/-0.026-rad joint-feedback corridor, then restores the offline world scene. Any invalid state leaves no approval receipt. If scene restoration fails, restart offline MoveIt before planning again. The audit cannot establish actual force or bag deformation; verify unloaded movement first.

4. Start the serial bridge in another Terminal (domain0):

```bash
cd ~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N
C21_POSTLIFT_MODE=V7 ./RUN_CYCLE.sh
```

5. **Only when fresh plan and V7 audit refer to exactly the same bag scan**, use `C21MOVE`. The controller refuses mismatched/stale audit files and never falls back silently to V6. It prints `V7 LIFTED HOLD COMPLETE` only after all five positions have settled at the target. `C21GRIP OK` then reverses the fold before lowering, and `C21SUPPORTED` releases/returns READY.

If `PLAN_FRESH.sh` is run again, rerun `v7_audit.py` because the previous certificate no longer matches the latest plan hash. When finished, `C21_POSTLIFT_MODE=V6` remains available without changing files.

## Undo V7 source patch

With serial bridge stopped and gripper empty:

```bash
python3 ~/Downloads/WeiHeng_C21N_V7_LIFTED_A2_040_2026-11-23/install.py --rollback
```

This restores the exact uploaded V6 bridge and removes the V7 additions without touching firmware, camera calibration, or original V5 grip/return fixes.

## Evidence

- End-to-end pure-Python simulated controller regression passed: 151 forward + 151 reverse full-pose commands; A2=0.400 at lifted HOLD; lower/release only after `C21GRIP OK`/`C21SUPPORTED`.
- Offline installation/rollback code checked against uploaded source fingerprints.
- **Not physically tested:** actual V7 loaded fold, shield collision margins, bag rigidity, holding force, exact synchronization of all five motors.
