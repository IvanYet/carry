# Yellow face → Help Me Carry: instructions for the Help Me Carry chat (1 Dec 2026)

Give this whole file to the Help Me Carry chat. It describes what was already done for the **Restaurant** task and exactly how to do the same for **Help Me Carry**. Nothing in Help Me Carry has been changed yet.

## 1. Read first
- **Face handoff (the rules):** `~/Downloads/CLAUDE_HANDOFF_V7_ONBOARD_CALIBRATED_STRICT_V3_2.md`. It's **strictly add-only**: add publisher lines and one face start, nothing else. Don't change navigation, follow-me, arm, detection, speech wording, timings or task flow. If a change would need more than that, **stop and ask**.
- **Face package:** `~/Downloads/WeiHeng_ROS2_Yellow_Face_Integration_v3_2_FAST_SHUTDOWN.zip` (V3.2; use V3.2, not V3.3).
- **Project rules that still apply:**
  - Follow-me is **frozen**: `task2_follow`, its launch files, Nav2/SLAM settings, the LiDAR filter, the nav URDF.
  - **No git commit / tag** without the user's OK.
  - Make a **backup** of every file before editing.

## 2. What was done for Restaurant (working reference)
Folder `~/Desktop/restaurant_v2`. Backup: `~/Desktop/restaurant_v2_BACKUP_2026-12-01_before_face`. Diff: `restaurant_v2/FACE_INTEGRATION_2026-12-01.diff` (0 existing lines removed).
- `restaurant_v2/face/`: **unchanged** copy of the V3.2 package. All 37 files were checked sha256-identical to the ZIP.
- `restaurant_v2/face_on_mini.py`: **new** start script. It puts the face on the mini screen every launch, with no clicking.
  - It runs `xrandr --listmonitors` and picks the screen named in `FACE_MONITOR` if set, else the **1024x600** screen (the Mediatrix mini display), else the only non-primary screen.
  - It writes that screen's centre into a **private** settings folder (`~/.cache/restaurant_face/weiheng_yellow_face/screen_position.json`), sets `XDG_CONFIG_HOME` to it **for the face process only**, then `exec`s the unchanged `face/scripts/start_face.sh`.
  - Why it's needed: the user's own `~/.config/weiheng_yellow_face/screen_position.json` says x=100, y=120, which is on the **main** screen, so the face kept opening there. **Never edit that file.**
  - Screens on 1 Dec: main `DP-1` 1920x1080 at 0,0; mini `HDMI-1-0` 1024x600 at +1920+0. X11 session, `DISPLAY=:0`.
- `ros_io.py` (the mission's existing ROS node):
  - 2 publishers: `/robot/face/expression` and `/robot/face/task_event` (`std_msgs/String`, depth 10).
  - A fire-and-forget helper `face(expression=None, event=None)`.
  - In `shutdown()`: after Nav2 cancel + base stop, it sends `face_final_event` if set, then sleeps 0.2 s so the message leaves before the node closes.
- `go_to_caller.py`:
  - `start:restaurant` where the mission already says its "start" line.
  - Ctrl+C sets `cancel:restaurant`; wheel fault or crash sets `fail:restaurant`. Both are sent **after** the robot is stopped, and only in `--go` mode.
- `order_dialogue.Speech.ask`: `normal` (loading) right before `recorder.record`, then `smile` after the transcript (or when nothing was heard). Help Me Carry does **not** need this: it smiles the whole time.
- Launch: `restaurant_v2/launch/restaurant_nav.launch.py` got one `ExecuteProcess` running `face_on_mini.py` (arg `start_face`, default true).
- **Result (checked live 1 Dec):**
  - The face opened fullscreen on the mini screen through the real launch (window at x=1920, 1024x600, `_NET_WM_STATE_FULLSCREEN`), with exactly 1 subscriber per topic.
  - The events arrived (start → smile, normal, smile, cancel → sleep), and Ctrl+C closed the face in 0.06–0.12 s.
- **Restaurant `complete:restaurant` is not sent yet** (user's choice): the restaurant loop never ends by itself.

## 3. What to do for Help Me Carry
Files in `~/Desktop/help me carry/task2_with_nav/task2_with_nav/navigation_ws/src/wei_heng_bag_pickup_orchestrator/wei_heng_bag_pickup_orchestrator/`.

**Topic contract** (exact, from the handoff): `/robot/face/task_event` gets `start:help_me_carry`, `complete:help_me_carry`, `cancel:help_me_carry` or `fail:help_me_carry`. Help Me Carry = **smile the whole time**, so no `normal` / loading face.

1. **Copy the face into the Help Me Carry folder** (the user agreed each task keeps its own copy). Copy the unchanged V3.2 package plus a copy of `face_on_mini.py`.
   - In the copy, adjust only the `START` path, and use a different private settings folder, e.g. `~/.cache/hmc_face`.
   - Check the sha256 of the face files against the ZIP.
2. **Start the face from the mission, not from a launch file.** The robot stack is started by the frozen follow-me launch `task2_follow/online_slam_nav.launch.py`; do not edit it.
   - `help_me_carry_task.py` already starts child programs with `ManagedProcess` (the arm server near line 144, the follower near line 171). Add **one** `ManagedProcess` for the face (`python3 <face_on_mini.py>`).
   - Give it the mission's environment, so it gets ROS domain **42** + CycloneDDS from `ros_env.sh`, and `DISPLAY` from the desktop terminal.
   - Stop it in the existing `finally` of `main()` (near line 1333), **after** the existing cleanup.
3. **Publishers:** in `CoordinatorIO.__init__` (near line 110, next to the existing `say_pub` / `status_pub`), add the 2 face publishers and a fire-and-forget `face()` helper. Exceptions must never reach the task.
4. **Events in `task_flow.py`.** It's tested with fake IO, so add a **no-op** `face(...)` to the `TaskIO` base or fakes so the existing tests keep passing.
   - **Start → smile:** at the start of `TaskFlow.run()` (near line 279), before ARM_START. The user's default: smile from the very start, including enrollment and "ready to follow".
   - **Finished → sleep:** after `self._enter('DONE', ...)` in `run()`, send `complete:help_me_carry` **only after** the final "Here is your bag. Thank you!" has really been spoken (see step 5).
   - **Fault → sleep:** in `_fail()` (near line 302), after the existing follower stop / cancel Nav2 / stop base and `self._say('fault')`, send `fail:help_me_carry`.
   - **Ctrl+C / stop signal → sleep:** in `main()`'s stop handling (`say('stop signal ...')`), after the existing safe stop, send `cancel:help_me_carry`.
5. **"Only after the speech has really played":** `Voice` (near line 540 in `help_me_carry_task.py`) queues lines and speaks them on a background thread. Add a small `wait_quiet(timeout)` (queue empty and nothing speaking) and call it before sending `complete`. The handoff asks for the user's OK on this one, so mention it. It must not delay the task's own steps.
6. **Exactly one face:** don't also run the restaurant stack (which starts its own face) at the same time. Both use channel 42.

## 4. Checks to do and report
- Backup + a unified diff of every touched file, showing **0 existing lines removed**. Clearly separate new files from modified ones.
- The existing offline tests still pass (handover: `cd navigation_ws/src/wei_heng_bag_pickup_orchestrator && PYTHONNOUSERSITE=1 python3 -m pytest -q test -p no:cacheprovider`), plus a small new test of the event order with fake publishers.
- **Live:**
  - The face opens fullscreen on the mini screen when the mission starts: check with `xwininfo` that it's at x=1920, 1024x600, and `xprop` shows `_NET_WM_STATE_FULLSCREEN`. Exactly 1 face subscriber.
  - The events arrive: start → smile; DONE → sleep only after the last line; fault and Ctrl+C → sleep after the stop.
  - Ctrl+C closes the face quickly.
- Say clearly what was tested and what wasn't.

## 5. Gotchas learned on 1 Dec
- **Receptionist** runs on ROS domain 0 / FastDDS (`.bashrc`); **Help Me Carry and Restaurant** on domain 42 / CycloneDDS (`ros_env.sh`). That's why each task starts its own face on its own domain.
- `start_face.sh` re-sources `/opt/ros/humble/setup.bash`; that **keeps** `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION` and `CYCLONEDDS_URI` from the parent, which is good.
- The face uses `/usr/bin/python3` (tkinter + PIL), not the receptionist venv.
- An orphan `realsense2_camera_node` (its launcher gone) can hold the D455. Check `ps` before starting a stack, and ask the user before killing it.
- The user sometimes presses **Ctrl+Z**. That **freezes** a mission instead of stopping it. To fix it: send a zero `/cmd_vel`, cancel all goals on `/navigate_to_pose/_action/cancel_goal`, then `kill -CONT <pid>` followed by `kill -INT <pid>` so its own cleanup runs.
- Keep explanations short and plain; the user prefers short turns.
