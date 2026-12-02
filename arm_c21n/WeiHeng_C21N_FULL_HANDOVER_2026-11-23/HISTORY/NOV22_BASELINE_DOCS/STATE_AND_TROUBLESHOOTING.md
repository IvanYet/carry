# State machine and recovery

## Why `C21SUPPORTED` was rejected on 2026-11-21

Observed repeated `J 2 [1.0742,-1.2013,1.0595,-0.7427,1.6029,0.0050]`, then `[C21C] BLOCKED: not awaiting floor-support confirmation`. The source (`cycle_gate_c21.py`) requires phase `AWAIT_SUPPORT`. After `C21GRIP` the controller first closes jaws, performs a two-step test lift toward A1 -1.170, and pauses at `AWAIT_GRIP`. The operator must first provide `C21GRIP OK`, which finishes full lift and lowering; only then controller announces `LOWERING DONE` and enters `AWAIT_SUPPORT`. Because observed A1 is near the *grasp* target (-1.2), it may still have been closing or had not started/finished test lift. The log does not prove actual phase. Avoid assuming that C21SUPPORTED can release now.

## Stage table (current source)

- `IDLE`: ready for new move from READY only.
- `WAIT_SOURCE`/`WAIT_SPEED`: verifies Serial authority and speed 1.00.
- `APPROACH`: A0 -> A2 -> A4 -> A3 -> A1.
- `AWAIT_ALIGNMENT`: jaw OPEN, target pose reached; `C21GRIP` only if physical handle aligned.
- `CLOSE`: servo P in small increments to 0.005.
- `TEST_LIFT`: A1 -1.185 then -1.170; await `TEST LIFT DONE`.
- `AWAIT_GRIP`: `C21GRIP OK` after visual secure grip.
- `LIFT_AND_LOWER`: A1 -1.05 -> -0.70 -> -1.05 -> -1.17 -> -1.185 -> -1.20.
- `AWAIT_SUPPORT`: after `LOWERING DONE`; `C21SUPPORTED` only after bag rests on receiving surface.
- `RELEASE`: servo back to OPEN.
- `RETURN`: A1 -> A3 -> A4 -> A2 -> A0; ends at READY.
- `ABORTED`: `C21STOP`/`X` or tracking fault, no autonomous resume.

The stage output sometimes starts with an old `[C21C]` prefix, even while the active package is C21N. Revision lock and `[C21N] ACTIVE +13mm FORWARD / LEFT 15mm` in logs determine the running calibration.

## If abort or wrong stage

Use `C21STOP` to stop axis movement; do not repeatedly send `C21SUPPORTED` while not in AWAIT_SUPPORT. If bag held, support it before opening; after release and stable J2, `C21SYNCOPEN` can reconcile the gripper to 0.040 and `H` can be requested with empty jaws. **H moves the entire arm through a homing sweep; check clearances.** If the bag is suspended, there is no automatic drop-safe recovery sequence and the arm should remain stationary pending controlled placement.

## If `C21READY` is blocked

Do not bypass mechanical limits. Earlier packages incorrectly treated homing readbacks e.g. A1 0.3001/A3 1.2604 as out-of-bounds by fractions of milliradians; C21J/C21N included 0.002-rad homing-feedback tolerance while leaving true movement limits intact. Verify that C21N is running, servo J position OPEN, no active cycle, and feedback J2 is fresh. Only use current package's `C21READY` from the homed posture.

## If fresh planning fails

- Confidence <0.88: reposition/illuminate bag for genuine measured contacts; do not label estimates as measured.
- Not BOTH_CONTACTS_MEASURED: improve view; do not bypass direct measurement.
- IK >6mm or MoveIt path fails: do not force motor move. Current dynamic +13mm offset is empirical, and separate physical pad geometry still matters.
- Fresh plan older than 5 minutes/after H or manual A: run `./PLAN_FRESH.sh` from READY again.
- Old C21M or C21L plan rejected: expected. C21N demands revision `C21N_FORWARD13_WRIST_FIRST_FULL_CYCLE_V1`.

## Firmware diagnostics

- `J 2` = firmware homed, not necessarily workspace READY.
- `?` = control authority diagnostics; must show `I control Serial` for serial-guided cycle.
- `E` = encoder/stepper diagnostics, different switch-relative coordinate convention from J topic.
- `X` = axis stop, not gripper servo stop.
- `H` = homing all axes; must be clear and empty.
