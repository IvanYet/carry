# Wei Heng arm: adaptive bag pickup package (26 Nov 2026)

A standalone package for the C21N arm (ESP32 controller, Orbbec Astra arm camera, V2.3 bag detector, Step37 offline MoveIt). It **finds** a paper bag, **turns to face it**, **matches the wrist to the handle angle**, then **plans and picks it up**. It is built on Wei Heng's tested C21N controller.

Validated on the real arm on 26 Nov 2026. Six complete cycles (grip → lift → lower → release → READY), with a bigger bag than the friend's:
- at two distances;
- slanted 18° (wrist-follow);
- 10° off to the side, invisible from READY (base search + face);
- after a cold restart (homing → search → pickup).

## What is inside

| Folder | Contents |
|---|---|
| `wei_heng_bag_pickup_orchestrator/` | **Our code.** `arm_bringup_test` runner (start-up, search, plan, pickup, recover, home) and the mission node/state machine for the future nav + arm task. 34 offline tests. |
| `friend/ACTIVE_C21N/` | Friend's controller, bridge, planner and gates, **with our changes** (see `CHANGES.md`) |
| `friend/arm_bag_grasp_v23/` | V2.3 bag-handle detector (unchanged) |
| `friend/arm_orbbec_integration/` | Camera-to-arm-base converter and arm models (unchanged) |
| `friend/arm_camera_vision_standalone/` | Orbbec camera launcher (unchanged) |
| `friend/arm_step37_offline_ws/src/` | Step37 offline MoveIt config + independent arm URDF (unchanged) |
| `friend/orbbec_ws/src/` | Orbbec `ros2_astra_camera` driver plus the OpenNI2 `.so` files missing from the friend's ZIP (from github.com/orbbec/ros2_astra_camera v1.1.0) |
| `friend/models/best_task1_yolo26.pt` | The detector's YOLO model |
| `reference/friend_originals_20261126/` | The friend's files **before** each of our changes, with sha256 |
| `docs/HANDOVER_ARM_INTEGRATION_2026-11-26.md` | Full engineering log: every test, failure and fix |

## Install

```bash
bash install.sh --dry-run     # see what it will do
bash install.sh               # copy everything into place + build
```

It needs Ubuntu 22.04, ROS 2 Humble, and the packages it lists (one `sudo apt install` if any are missing). Existing folders at the target paths are moved aside to `*.bak_<time>`, never overwritten.

Once per PC (sudo), set the Orbbec camera permission (the exact command is printed at the end of `install.sh`), and add your user to `dialout` for the arm serial port.

## Run (arm only; keep the E-stop in reach)

```bash
source /opt/ros/humble/setup.bash && source ~/arm_pickup_ws/install/setup.bash
```

```bash
ros2 run wei_heng_bag_pickup_orchestrator arm_bringup_test --pickup
```

| Option | What it does |
|---|---|
| *(none)* | Start-up checks + plan only, **no pickup motion** |
| `--pickup` | Full run: J3 → R once → H; gripper sync; READY; search if the bag is not seen; face; plan; V6 pickup to the lift HOLD, then wait for the operator |
| `--pickup --force-scan` | Same, but always searches |
| `--home` | Home only (J3 → R once → H) |
| `--recover` | After a failed or interrupted pickup: open the empty gripper where it is, then A1 → A3 → A4 → A2 → A0 to READY |

At the HOLD, type in the same terminal, or write to `~/.ros/bag_pickup_logs/arm_cmd`:
- `C21GRIP OK`: lower the bag to the floor.
- `C21SUPPORTED`: **only when the bag rests on the floor**; opens the gripper and returns to READY.
- `C21STOP`: stop the axes (does not open the gripper).
- `QUIT`

The gripper position is **not** force sensing: always look before lowering or releasing.

Logs for every program and every plan: `~/.ros/bag_pickup_logs/`.

## How it works (one pass)

1. **Start-up.** Bridge (single serial owner, forced V6), then camera, detector, converter, arm TF (Step37 URDF on the real joint states), and offline MoveIt (domain 37). The arm programs run on ROS's default FastDDS; the Orbbec point clouds are too big for a loopback-only CycloneDDS setup.
2. **Fault / homing.** J3 → `R` once → `H`; still J3 → stop (physical issue). It waits for the ESP32 boot before sending, and sends `H` once more if homing does not start. Then `C21SYNCOPEN` → `C21READY`.
3. **Search** (only if the bag is not seen from READY). Base A0 at 1.06, ±0.25, ±0.50, ±0.75 rad; at each, A3 at −1.50 / −1.38 / −1.26 / −1.14. A3 is tucked before every base turn. It **stops at the first detection**.
4. **Face.** Turn A0 toward the bag (no turn within 8°), then re-measure at that READY.
5. **Plan** (friend's `PLAN_FRESH.sh`, adapted):
   - the measurement is turned back to "straight ahead" and the friend's planner runs unchanged;
   - left aim 15 mm + (handle gap − 75 mm);
   - forward pull-back 1.1 × (handle gap − 75 mm);
   - wrist A4 turns by the handle's angle offset (fingertip unchanged);
   - IK, then a full MoveIt cycle check;
   - the base angle is added back onto A0.
6. **Pick up.** V6: approach (wrist first) → 4-stage auto close → test lift → HOLD at A1 −0.70.

The friend's own bag (75 mm handle gap, tested angle) still gets exactly his tested settings: left 15 mm, pull-back 0, A4 1.6013, no base turn.

## Known limits

- The left / pull-back gains were fitted on one bag size (≈ 100 mm gap): verify with other sizes.
- Reach is about 0.45–0.68 m from the arm base. Bags farther away need the robot base to drive closer (not part of this package).
- The C20C2 A1/A3 crash guard was removed at the owner's request; joint limits are now the firmware ones.
- The MoveIt bag box is a fixed 0.15 × 0.10 × 0.20 m.
- The joint_1 encoder (mux channel 1) once stopped answering during homing; it was fixed by a power restart. Check its cable if it recurs.
