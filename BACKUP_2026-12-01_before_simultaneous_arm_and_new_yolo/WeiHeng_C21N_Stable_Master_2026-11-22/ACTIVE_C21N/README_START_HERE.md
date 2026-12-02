# C21N — +13 mm forward calibration (20 mm backward from C21M)

This is an empirical retargeting experiment for the photographed bag-handle overshoot, NOT a camera calibration and NOT confirmation of safe gripper-pad clearance.

- Legacy C20J +48 mm forward offset; C21M +33 mm; **C21N +13 mm**.
- Change from C21M: **20 mm backwards**, vector `[-0.010547, -0.016993, 0]` m in base_link.
- Unchanged: camera-left 15 mm, 0.88 confidence, BOTH_CONTACTS_MEASURED, wrist-first MOVE A0 -> A2 -> A4 -> A3 -> A1; gripper open until separate GRIP confirmation.
- Fresh IK (<6 mm), sampled MoveIt full-cycle checks, collision incident guards, gripper .005 m and supervised confirmation gates retained.
- STRICT VERSION LOCK: a C21M +33 mm plan is rejected by the C21N motor bridge. The new console prints `[C21N] ACTIVE +13mm FORWARD / LEFT 15mm` on load.

## Install (Terminal 1)

Once the arm is stationary, no bag attached and safely clear, Ctrl+C the old terminal-1 bridge. Use exactly ONE serial bridge.

```bash
cd ~/Downloads
unzip -o C21N_Forward13mm_Wrist_First_Plan_Move_Grip.zip
cd C21N_Forward13mm_Wrist_First_Plan_Move_Grip
python3 test_package.py
./RUN_CYCLE.sh
```

If homed (not READY), type `C21READY`, which follows A0 -> A1 -> A2 -> A3 -> A4; if already READY do not rehome.

## Fresh plan (Terminal 2)

```bash
cd ~/Downloads/C21N_Forward13mm_Wrist_First_Plan_Move_Grip
./PLAN_FRESH.sh
```

Proceed only if the fresh plan reports `C21N FORWARD CORRECTION: +13.0mm`, `FRESH IK`, `MOVEIT FULL-CYCLE PASS` and `FRESH PLAN SAVED`. If not, do not move. Note that the camera-mount calibration and arm-position flags have previously been false.

## MOVE and GRIP (Terminal 1)

- `C21MOVE`: Wrist-first approach, STOPS with gripper OPEN. Confirm the terminal prints **`[C21N] ACTIVE +13mm FORWARD / LEFT 15mm`** and the freshly computed IK goal.
- Check actual pad vs. bag handle. **If jaws still sweep into the bag, stop and do not grip.** Repeated apparent overshoot may indicate extrinsic calibration/rotation/tool geometry error rather than only forward offset.
- `C21GRIP`: Only if the handle is visibly between both inner surfaces; closes to .005 m and short test lift.
- `C21GRIP OK`: Only when grip secure; full lift then reverse lower.
- `C21SUPPORTED`: Only after bag is visibly supported by floor; release and return READY.

**Risk:** The exact gripper pads, front shield and handle are not fully modeled, so MoveIt PASS does not prove pad clearance. The new correction has not been physically tested. Supervise with access to physical e-stop. Do not override a failed gate.
