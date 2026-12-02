# Command Cheatsheet — C21N only

**Serial commands entered in Terminal 1 with ACTIVE_C21N/RUN_CYCLE.sh:**

| Command | Preconditions | Result |
|---|---|---|
| `?` | Bridge connected | Read-only firmware control and motor info |
| `E` | Bridge connected | Read-only homing encoder diagnostics |
| `C21STOP` / `X` | Any motion, when safe to stop | Abort active C21 arm movement; sends axis `X` (not servo stop) |
| `C21SYNCOPEN` | EMPTY gripper, homed J2, stable arm, Serial authority, not active cycle | Checked servo OPEN to 0.040; keeps live five joints |
| `H` | Bag removed; gripper OPEN; fresh J0 or stationary J2; idle | Home firmware; auto-GSYNCOPEN after I HOMED |
| `C21READY` | After H, gripper open, no active cycle | A0 1.06 -> A1 -0.35 -> A2 0.90 -> A3 -1.50 -> A4 -0.20 |
| `C21MOVE` | READY+fresh full-cycle MoveIt pass, bag unchanged | Wrist-first sequential approach with jaws OPEN; STOP for alignment |
| `C21GRIP` | Only `AWAIT_ALIGNMENT`; handle between jaws | Gradual close to 0.005 then short test-lift |
| `C21GRIP OK` | Only `AWAIT_GRIP` (`TEST LIFT DONE`); secure grip | Full lift then return toward floor; enters `AWAIT_SUPPORT` |
| `C21SUPPORTED` | Only `AWAIT_SUPPORT` (`LOWERING DONE`); floor physically supports bag | Open, release, automatic return to READY |

**Terminal 2 fresh plan:** `cd ~/Downloads/WeiHeng_C21N_Complete_Handover/ACTIVE_C21N && ./PLAN_FRESH.sh`.

**Firmware manual commands, use only with a known clear path and idle bridge:** `A <joint_id> <absolute_radians>`; `V <scale>` 0.05..1.00; `H`; `R` J3 fault only, after investigating. No direct `P` manual bypass needed. Manual `A` invalidates prior plan.

**Crucial discrepancy:** The `C21READY` order from *HOMED* is A0,A1,A2,A3,A4, while the automatic RETURN after release is A1,A3,A4,A2,A0. They solve different start conditions. Do not swap or copy five raw commands into an active cycle.

**Example current recovery, ONLY when bag physically supported/empty jaws:** `C21STOP` → wait stable → `C21SYNCOPEN` → remove bag → `H` → wait auto sync → `C21READY` → `./PLAN_FRESH.sh` → `C21MOVE` → inspect → `C21GRIP` → `C21GRIP OK` → `C21SUPPORTED`.
