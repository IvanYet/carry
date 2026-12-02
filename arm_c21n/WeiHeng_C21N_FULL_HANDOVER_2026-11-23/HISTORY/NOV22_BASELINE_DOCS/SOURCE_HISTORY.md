# Source lineage and evidence

`ACTIVE_C21N/` contains *complete runnable current Python source* and launchers. The current source was NOT altered by this handover bundling step. It was run with `python3 test_package.py` in this environment, exit 0, purely simulated/no hardware.

`HISTORICAL_SOURCE_ARCHIVES/` contains the original predecessor ZIP packages saved during the project, not necessarily all installed or flashed. These are archived for analysis only. Only launch current ACTIVE_C21N.

- C20I/C20J: Orbbec/MoveIt bag analysis; initial +48 mm empirical correction.
- C20K: bridge, serial, offline trajectory samples/MoveIt, sequential movement.
- C20L: gripper control, progressively expanded closed range.
- C20M/N/O: release, reverse-lift lowering, and READY return.
- C21/B/C/D: integrated cycle, fresh detection, homing, automatic gripper synchronization.
- C21E/F: dynamic targeting and extended IK search within software guards.
- C21G/H/I/J: separate PLAN/MOVE/GRIP, homed-to-READY fix, exact A0-first READY order, small homing encoder tolerance.
- C21K: camera-left 15 mm and 0.88 rim confidence.
- C21L: wrist-first A4 rotation before downward approach; previous late wrist rotation physically pushed bag handle.
- C21M: forward reduced to +33 mm (still too far in user's test).
- **C21N: forward reduced again to +13 mm; operator reported SUCCESSFUL.**

`RECORDED_EVIDENCE/C21_fresh_detection.json` is a historical measurement, **not** a fresh plan for future control. Last grasp J values are in `SUCCESS_BASELINE_2026-11-21.json`.

`HISTORICAL_SOURCE_ARCHIVES/C20K_Firmware_Review.zip` stores candidate .ino firmware files. Contents alone do not identify exactly which version is flashed; the user later queried `?` and verified the live firmware supports N/P/H commands. Do not flash an archived firmware just because it is present.

Environment (user's Ubuntu/ROS2): `/opt/ros/humble/setup.bash`, `~/arm_step37_offline_ws/install/setup.bash`, domain0 camera/bridge, domain37 offline MoveIt. `RUN_CYCLE.sh` is the only ESP32 serial owner. No ROS/device simulation in this artifact.

Historical and successful settings were obtained in real user trials but do not establish reliable transfer to different bag/robot-camera geometry. Keep physical stops and support confirmations.
