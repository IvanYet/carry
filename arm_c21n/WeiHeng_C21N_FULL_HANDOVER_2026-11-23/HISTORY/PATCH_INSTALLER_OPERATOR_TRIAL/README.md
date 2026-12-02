# C21N V7 — supervised operator-trial mode, A2=0.400 lifted holding posture

The user-uploaded V7 controller already has TARGET = (1.06, +0.20, +0.40, -1.50, -0.20), gripper = .005. The prior refusal on `C21MOVE` is **only** the missing `c21_v7_attached_audit.json` gate.

This minimal patch updates ONLY `arm_serial_ros_c20k.py` and `cycle_gate_c21v7.py`. It keeps all working C21N approach, automatic four-stage close, A1 short/full lift, coordinated five-joint fold, reverse fold, floor-lowering, release, and automatic READY return. Firmware hardware limits, previous C20C2 incident guard, fresh plan, watchdogs, positional monitoring, feedback timeout and X-on-abort stay active. No changes to ESP32 firmware or MoveIt planner.

The default V7 remains certificate-gated. To opt into the **supervised unverified mode**, launch **Terminal 1** with `C21_POSTLIFT_MODE=V7 C21_V7_OPERATOR_TRIAL=1 ./RUN_CYCLE.sh`. This is not a claim of validated collision clearance; the carried bag and real front shield are not fully modeled. Do not leave operating area unattended; keep a physical E-stop accessible; physical clearance should be checked unloaded first. `X` does not guarantee stopping the gripper servo.

### Install (existing serial bridge must be STOPPED; arm not moving)

```
cd ~/Downloads
unzip -o WeiHeng_C21N_V7_A2_040_OPERATOR_TRIAL_2026-11-23.zip
python3 WeiHeng_C21N_V7_A2_040_OPERATOR_TRIAL_2026-11-23/install.py --install
```

Strictly checks uploaded V7 source hash, backs up both files, and runs original V7 full-cycle simulation plus a dedicated operator-mode regression test. Refuses unknown source. No motor command issued during install. If a test fails, both files are restored.

### Start V7

```
cd ~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
C21_POSTLIFT_MODE=V7 C21_V7_OPERATOR_TRIAL=1 ./RUN_CYCLE.sh
```

Keep supporting Orbbec/TF/MoveIt and `PLAN_FRESH.sh` workflow unchanged. Wait for a new `MOVEIT FULL-CYCLE PASS` and `FRESH PLAN SAVED` prior to the next trial. After confirming the exact real positions, use `C21MOVE` only for a supervised run.

After `C21MOVE`: auto approach → auto grip → A1 −.7 lift → coordinated fold to [1.06,+.2,+.4,−1.5,−.2] closed; `C21GRIP OK` reverses fold/lowers; `C21SUPPORTED` after floor support opens/releases/READY.

### Rollback (serial bridge must be stopped)

```
python3 ~/Downloads/WeiHeng_C21N_V7_A2_040_OPERATOR_TRIAL_2026-11-23/install.py --rollback
```
