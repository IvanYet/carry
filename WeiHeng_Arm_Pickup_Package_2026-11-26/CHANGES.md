# Changes to the friend's ACTIVE_C21N (26 Nov 2026)

Each original file is kept in `reference/friend_originals_20261126/<CHANGE>_ORIGINAL_BACKUP_20261126/` with a sha256. Everything not listed here is byte-identical to the friend's laptop copy of 26 Nov 01:00.

| # | Change | Files | Effect on the friend's own bag |
|---|---|---|---|
| 1 | Bag-size limit (handle gap 0.060–0.095 m) removed; only "gap > 0" | `capture_fresh.py`, `plan_fresh_moveit.py` | none |
| 2 | Confidence limit 0.88 → 0.65 (detector's own floor is 0.60) | `capture_fresh.py`, `ensure_moveit_scene.py`, `test_confidence088.py` | accepts lower-contrast detections |
| 3 | IK: 10 mm last-resort fallback after both 6 mm searches fail | `fresh_ik_c21f.py` | none (6 mm searches first) |
| 4 | Adaptive left aim: 15 mm + (gap − 75.1 mm), capped at 50 mm | `lateral_c21k.py`, `plan_fresh_moveit.py` | none (15 mm) |
| 5 | Adaptive forward pull-back: 1.1 × (gap − 75.1 mm), capped at 40 mm, after the unchanged +13 mm | `lateral_c21k.py`, `plan_fresh_moveit.py` | none (0 mm) |
| 6 | Firmware joint limits replace the C20J limits; **C20C2 A1/A3 crash guard removed** (owner's decision); release A0 floor 0.90 → 0.045; IK third search over the firmware range | `sequential_gate_c20k.py`, `cycle_preflight_c21c.py`, `home_ready_gate_c21g.py`, `cycle_gate_c21.py`, `fresh_ik_c21f.py`, `test_package.py` | none for planning (original envelopes first) |
| 7 | Wrist follows handle: A4 turns by (handle yaw − reference yaw), nearest to 1.6013, ±60° (was a hard ±8°) | `lateral_c21k.py`, `plan_fresh_moveit.py` | none (A4 1.6013) |
| 8 | Base-face: capture and cycle start accept READY at any A0 (A1..A4 still READY; the start must match the plan); the planner runs in the straight-ahead frame and adds A0 back | `capture_fresh.py`, `cycle_gate_c21.py`, `plan_fresh_moveit.py` | none (A0 1.06) |

**Unchanged:** firmware, the bridge (`arm_serial_ros_c20k.py`), V5 gripper stages, V6 auto close / test lift / HOLD, the +13 mm forward and wrist-first order, lift / lower / release / return sequences, the MoveIt config, the arm URDF, the detector and the converter.

**Friend's tests** (`test_package.py`) pass. Four older tests (`test_5joint_ik_offline`, `test_c21g`, `test_home_ready_c21h`, `test_plan_move_grip`) already failed before any change. Two more (`test_actual_home_c21j`, `test_home_ready_rollback`) fail only because they assert the removed crash guard / C20J limits.
