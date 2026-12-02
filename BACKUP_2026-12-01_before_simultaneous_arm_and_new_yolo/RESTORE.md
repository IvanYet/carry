# Backup 1 Dec 2026: before simultaneous arm motion + new YOLO

The working state saved before changing how the arm moves (one joint at a time) and before swapping the bag detector for one retrained on Orbbec frames.

| Folder here | Live location | What it is |
|---|---|---|
| `WeiHeng_C21N_Stable_Master_2026-11-22/` | `~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/` | Friend's arm cycle (ACTIVE_C21N: one-joint-at-a-time order A0→A2→A4→A3→A1, all tolerance edits) |
| `arm_bag_grasp_v23/` | `~/Downloads/arm_bag_grasp_v23/` | Orbbec bag detector (run.sh, conf 0.15) |
| `robocup-v1-main/` | `~/Desktop/robocup-v1-main/` | YOLO weights `models/best_task1_yolo26.pt` (sha256 16f9e8bf…5868356), trained on phone pictures |
| `arm_orbbec_integration/` | `~/arm_orbbec_integration/` | Camera→arm converter (20 Hz), ESP32 bridge |
| `arm_step37_offline_ws/` | `~/arm_step37_offline_ws/` | Friend's arm URDF / MoveIt |
| `firmware/Arm_v3`, `firmware/Master_v2` | `~/Downloads/` | ESP32 firmware sources |
| `task2_with_nav/` | `~/Desktop/help me carry/task2_with_nav/` | Mission code, branch integration-follow-arm @ a45aaff with 48 uncommitted files (see git_state.txt) |

## Restore one part (example: the arm code)

    rsync -a --delete "BACKUP_.../WeiHeng_C21N_Stable_Master_2026-11-22/" ~/Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/

Same pattern for any row. For the YOLO only, copying the one `.pt` file back is enough.
For `task2_with_nav`, rebuild afterwards (`PYTHONNOUSERSITE=1 colcon build --symlink-install` in navigation_ws).
