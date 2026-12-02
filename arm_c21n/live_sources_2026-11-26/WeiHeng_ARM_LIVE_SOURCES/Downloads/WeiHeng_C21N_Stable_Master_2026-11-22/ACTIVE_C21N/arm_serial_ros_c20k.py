#!/usr/bin/env python3
"""Wei Heng: single-owner ESP32 serial monitor + ROS 2 feedback + direct firmware A commands.

ROS 2 Humble, pyserial. Syntax/logic tested, NOT tested against a physical arm.
Firmware input: J <state> <base> <j1> <j2> <j3> <j4> <gripper>
States: 0 unhomed, 1 homing, 2 homed, 3 fault.

Owns the arm's USB serial port; DO NOT open Arduino Serial Monitor,
miniterm, old ESP32 bridge, or ros2_control hardware interface at same time.

Default is feedback-only. --allow-motion enables explicitly typed H (home)
and A n radians (full absolute joint targets), plus V 1.0 for firmware speed. Commands
are NOT substitutes for a physical E-stop.
"""
import argparse
import math
import os
import select
import sys
import time
from pathlib import Path

JOINT_NAMES = ["base_joint", "joint_1", "joint_2", "joint_3", "joint_4", "left_finger_joint"]
JOINT_LIMITS = [(0.02, 2.65), (-1.60, 0.30), (-1.23, 1.60), (-1.54, 1.26), (-1.55, 3.14), (0.0, 0.04)]
STATES = {0: "UNHOMED", 1: "HOMING", 2: "READY", 3: "FAULT"}
KNOWN_PORT = ("/dev/serial/by-id/"
              "usb-Espressif_USB_JTAG_serial_debug_unit_50:78:7D:17:3B:84-if00")


def parse_j(line):
    """Return (state, six floats) or None. Strict: never publish partial lines."""
    fields = line.strip().split()
    if len(fields) != 8 or fields[0] != "J":
        return None
    try:
        st = int(fields[1])
        q = [float(s) for s in fields[2:]]
    except ValueError:
        return None
    if st not in STATES or not all(math.isfinite(v) for v in q):
        return None
    return st, q


def make_parser():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default=KNOWN_PORT if Path(KNOWN_PORT).exists() else "/dev/ttyACM0",
                    help="The ARM ESP32 port, preferably /dev/serial/by-id/...")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--print-hz", type=float, default=10.0,
                    help="Number of J lines displayed per second; ROS gets every valid homed J line")
    ap.add_argument("--allow-motion", action="store_true",
                    help="Allow H, direct absolute A and V speed commands; disabled by default")
    ap.add_argument("--allow-gripper-calibration", action="store_true",
                    help="Enable manually typed G <500..2500> microseconds when fresh J2 feedback exists; no automatic PWM")
    ap.add_argument("--enable-gripper-state-sync", action="store_true",
                    help="Explicit GSYNCOPEN CHECK/CONFIRM; P holds live axes and sets modeled gripper open")
    ap.add_argument("--c8-enable", action="store_true",
                    help="Opt-in C8 t=0.5..1.5s continuation; validated offline receipt required")
    ap.add_argument("--c7-microtest-file", default=None,
                    help="Optional guarded 0.5s trajectory; disabled unless explicitly supplied")
    ap.add_argument("--c20k-sequential", action="store_true",
                    help="Opt-in C20J validated-order autonomous sequential A command gate")
    ap.add_argument("--c21-cycle", action="store_true",
                    help="Opt-in C21 integrated sequential pick, grip, lift, place, release and READY cycle")
    ap.add_argument("--publish-joint-states", action="store_true",
                    help="Also publish /joint_states (DO NOT use alongside joint_state_broadcaster or another publisher)")
    return ap


def main():
    args = make_parser().parse_args()
    c7_plan = None
    if args.c21_cycle:
        if not args.allow_motion or args.c20k_sequential or args.c7_microtest_file or args.c8_enable:
            raise SystemExit('[C21C BLOCKED] use --allow-motion --c21-cycle ONLY; do not combine with other motion gates')
        from sequential_gate_c20k import load_plan
        from cycle_gate_c21v7 import MoveGripCycle as MoveGripCycleV7
        from cycle_gate_c21g import MoveGripCycle as MoveGripCycleV6
        from v7_path import validate_audit_receipt
        v7_operator_trial=(os.getenv("C21_V7_OPERATOR_TRIAL", "0")=="1")
        postlift_mode=os.getenv("C21_POSTLIFT_MODE", "V7").upper()
        if postlift_mode not in ("V6", "V7"):
            raise SystemExit("C21_POSTLIFT_MODE must be V6 or V7")
        from home_ready_gate_c21g import HomeReadyGate
        from cycle_preflight_c21c import load_recent_plan, permit_h, permit_manual_axis
        from posthome_gsync_c21d import AutoPostHomeOpen
        c21_file=Path(__file__).with_name('c21_fresh_plan.json')
        print('[C21C] LIVE bridge mode: H/manual READY available BEFORE planning; C21START loads fresh plan on demand',flush=True)
        print('[C21C] No old C20J coordinates will be replayed; every new cycle needs PLAN_FRESH.sh',flush=True)
    if args.c20k_sequential:
        if not args.allow_motion:
            raise SystemExit('[C20K BLOCKED] --c20k-sequential requires --allow-motion')
        if args.c7_microtest_file is not None or args.c8_enable:
            raise SystemExit('[C20K BLOCKED] cannot combine C20K with C7/C8 motion gates')
        from sequential_gate_c20k import SequentialGate, load_plan
        c20k_plan = load_plan(Path(__file__).with_name('c20j_offline_results.json'))
        print('[C20K] Loaded C20J sampled sequential order: '+str(c20k_plan['order']),flush=True)
    if args.c7_microtest_file is not None:
        if not args.allow_motion:
            raise SystemExit('[C7 BLOCKED] --c7-microtest-file requires --allow-motion')
        folder = Path(__file__).resolve().parent / 'Step37C7_First_Coordinated_Microtest'
        if not (folder / 'microtest_core.py').is_file():
            raise SystemExit('[C7 BLOCKED] missing microtest_core.py in ' + str(folder))
        sys.path.insert(0, str(folder))
        from microtest_core import load as c7_load, MicroGate
        c7_plan = c7_load(args.c7_microtest_file)
        print('[C7] Offline trajectory accepted: first 0.5s ONLY; no hardware movement until TARM + TRUN', flush=True)
    try:
        import serial
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
    except ImportError as exc:
        raise SystemExit("Missing Python dependency: " + str(exc)
                         + "\nROS 2 Humble must be sourced; install python3-serial if necessary.")

    class ArmMonitor(Node):
        # Do NOT name a method "handle": rclpy.Node.handle is an internal handle.

        def __init__(self):
            super().__init__("arm_serial_ros_monitor")
            self.pub_joints = self.create_publisher(JointState, "/arm_pose_preview/joint_states", 10)
            self.pub_joint_states = (self.create_publisher(JointState, "/joint_states", 10)
                                     if args.publish_joint_states else None)
            self.pub_raw = self.create_publisher(String, "/arm_hardware/raw_serial", 50)
            self.pub_status = self.create_publisher(String, "/arm_hardware/status", 10)
            self.pub_activity = self.create_publisher(String, "/arm_hardware/feedback_activity", 10)
            self.state = None
            self.q = None
            self.last_j = None
            self.last_print = 0.0
            self.last_status = 0.0
            self.last_activity_sample = None
            self.last_activity_time = 0.0
            self.last_stale_report = False
            self.good_j_count = 0
            self.invalid_j_count = 0
            self.gripper_sync_control = None
            self.gripper_sync_control_at = None
            self.gsync_pose_window = []
            self.gsync_preview = None

        def publish_text(self, pub, s):
            m = String()
            m.data = s
            pub.publish(m)

        def process_serial_line(self, raw_line):
            line = raw_line.strip()
            if not line:
                return
            now = time.monotonic()
            if line.startswith('I control '):
                source_name = line[len('I control '):].split(';', 1)[0].strip()
                if source_name in ('Serial', 'RC', 'ROS'):
                    self.gripper_sync_control = source_name
                    self.gripper_sync_control_at = now
            self.publish_text(self.pub_raw, line)
            parsed = parse_j(line)
            if parsed is None:
                if line.startswith("J "):
                    self.invalid_j_count += 1
                    print("[INVALID J] " + line, flush=True)
                else:
                    print("[ESP32] " + line, flush=True)
                return
            state, positions = parsed
            self.good_j_count += 1
            self.last_j = now
            self.last_stale_report = False
            if self.state != state:
                print(f"[ESP32 STATE] {STATES.get(self.state, 'UNKNOWN')} -> {STATES[state]}", flush=True)
                self.publish_text(self.pub_status, f"state={state}; {STATES[state]}; source=ESP32")
                self.state = state
                self.last_activity_sample = None
            if args.print_hz > 0 and now - self.last_print >= 1.0 / args.print_hz:
                print("[J] " + line, flush=True)
                self.last_print = now
            if now - self.last_status >= 1.0:
                self.publish_text(self.pub_status,
                                  f"state={state}; {STATES[state]}; source=ESP32; valid_J={self.good_j_count}")
                self.last_status = now
            # An UNHOMED J message is firmware's provisional switch-reference
            # pose, NOT a calibrated current joint measurement.
            # A FAULT/HOMING J is likewise unsuitable as ready-to-plan feedback.
            if state != 2:
                self.q = None
                self.gsync_pose_window.clear()
                self.gsync_preview = None
                return
            # Never publish an impossible position into the planning/TF pipeline.
            if any(v < lo - (0.002 if i == 5 else 0.03) or
                   v > hi + (0.002 if i == 5 else 0.03)
                   for i, (v, (lo, hi)) in enumerate(zip(positions, JOINT_LIMITS))):
                print("[REJECTED] Homed J data outside joint limits: " + str(positions), flush=True)
                self.q = None
                self.gsync_pose_window.clear()
                self.gsync_preview = None
                return
            self.q = positions
            self.gsync_pose_window.append((now, tuple(positions[:5])))
            self.gsync_pose_window = [p for p in self.gsync_pose_window if now - p[0] <= 1.2]
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(JOINT_NAMES)
            msg.position = list(positions)
            self.pub_joints.publish(msg)
            if self.pub_joint_states:
                self.pub_joint_states.publish(msg)
            # Feedback activity is not a target-reached or encoder-validity proof.
            if self.last_activity_sample is None:
                self.last_activity_sample = positions
                self.last_activity_time = now
            elif now - self.last_activity_time >= 0.25:
                differences = [abs(a - b) for a, b in zip(positions[:5], self.last_activity_sample[:5])]
                idx = max(range(5), key=lambda i: differences[i])
                flag = "JOINT_FEEDBACK_CHANGED" if differences[idx] >= 0.005 else "JOINT_FEEDBACK_STABLE"
                self.publish_text(self.pub_activity,
                                  f"{flag}; joint={JOINT_NAMES[idx]}; max_delta_rad={differences[idx]:.4f}; "
                                  "verify_encoders_with_E_before_treating_as_physical_motion")
                self.last_activity_sample = list(positions)
                self.last_activity_time = now

        def stale_check(self):
            if self.last_j is not None and time.monotonic() - self.last_j > 1.0:
                if not self.last_stale_report:
                    print("[STALE] No valid J frames for >1 second", flush=True)
                    self.publish_text(self.pub_status, "STALE: no valid ESP32 J frames")
                    self.q = None
                    self.last_stale_report = True

    rclpy.init()
    node = ArmMonitor()
    c7_gate = MicroGate(c7_plan) if c7_plan is not None else None
    c8_gate = None
    if args.c8_enable:
        if c7_plan is None:
            raise SystemExit('[C8 BLOCKED] --c8-enable needs --c7-microtest-file')
        folder = Path(__file__).resolve().parent / 'Step37C8_Continue_1s'
        if not (folder / 'segment_c8.py').is_file():
            raise SystemExit('[C8 BLOCKED] Missing C8 module: ' + str(folder))
        sys.path.insert(0, str(folder))
        from segment_c8 import SegmentGate
        try:
            c8_gate = SegmentGate(c7_plan)
        except (ValueError, OSError) as ex:
            raise SystemExit('[C8 BLOCKED] '+str(ex))
    c20k_gate = SequentialGate(c20k_plan) if args.c20k_sequential else None
    c21_ready_gate=None  # C21G: guarded post-home return to READY.
    c21_gate=None  # C21C: load a *new* plan only when operator enters C21START.
    c21_min_plan_epoch=0.0  # Any H/A/R command or earlier cycle invalidates older plans.
    c21_home_pending=False   # Prevent commands during a firmware homing sequence.
    c21_home_ack=False
    c21_manual_pending=None  # Prevent a second A before encoder-confirmed completion.
    c21_posthome=AutoPostHomeOpen() if args.c21_cycle else None
    c21_posthome_failed=False

    from release_gate_c20m import ReleaseGate
    from place_gate_c20n import PlaceGate
    from return_gate_c20o import ReturnGate
    place_gate = PlaceGate(c20k_plan) if args.c20k_sequential else None
    return_gate = ReturnGate(c20k_plan["goal"]) if args.c20k_sequential else None
    release_gate = ReleaseGate() if args.c20k_sequential else None
    # C20L: one-command, encoder-informed gradual gripper control.
    # Uses existing single serial owner and P at CURRENT five joint feedback.
    grip_pending = None
    grip_monitor = None
    ser = None
    try:
        # pyserial default DTR=False in the previous bridge likely kept USB CDC
        # output silent. Assert DTR, leave RTS LOW to avoid reset circuitry.
        ser = serial.Serial()
        ser.port = args.port
        ser.baudrate = args.baud
        ser.timeout = 0.05
        ser.write_timeout = 0.5
        ser.exclusive = True
        ser.rts = False
        ser.dtr = True
        ser.open()
        # Some drivers change modem-control flags when opening; set explicitly.
        ser.rts = False
        ser.dtr = True
        print(f"\n[CONNECTED] {args.port} @ {args.baud}; DTR=ON RTS=OFF", flush=True)
        print("[ROS] /arm_pose_preview/joint_states (only when homed=2)", flush=True)
        print("[ROS] /arm_hardware/raw_serial, /arm_hardware/status, /arm_hardware/feedback_activity", flush=True)
        if args.publish_joint_states:
            print("[ROS] Also publishing /joint_states; ensure it has NO other publisher", flush=True)
        print("[KEYBOARD] ? = info, E = encoder diagnostic, X = stop", flush=True)
        if args.allow_motion:
            print("[KEYBOARD] H (idle J0 or J2), A <0..4> <absolute radians> (idle J2), V <0.05..1.0>, R (J3 fault only)", flush=True)
        else:
            print("[MOTION DISABLED] Add --allow-motion when ready for supervised homing/jog", flush=True)
        if args.allow_motion and args.allow_gripper_calibration:
            print("[KEYBOARD] G <500..2500> = manual gripper servo PWM; NOT an arm-axis command", flush=True)
        if args.enable_gripper_state_sync:
            print('[GSYNCOPEN] CHECK is read-only; CONFIRM may re-energize ALL FIVE joints and move the servo.', flush=True)
            print('[GSYNCOPEN] Requires fresh J2, recent ? control Serial, familiar detection posture and physical clearance.', flush=True)
        if c8_gate is not None:
            print('[C8 COMMANDS] T8PREVIEW (read-only), T8ARM, T8RUN, T8ABORT, X', flush=True)
            print('[C8 HARD CAP] t=0.5..1.5s, eleven samples; firmware and joint safety unmodified', flush=True)
        if c7_gate is not None:
            print('[C7 COMMANDS] TPREVIEW (read-only), TARM, TRUN, TABORT, X', flush=True)
            print('[C7 HARD CAP] 0.5s / 6 points ONLY; full trajectory playback unavailable', flush=True)
        if release_gate is not None:
            print('[C20N] Reverse the previously successful lift: C20PLACE FLOOR',flush=True)
            print('[C20N] Closed-gripper feedback 0.005m accepted; after floor support: C20RELEASE SUPPORTED',flush=True)
            print('[C20N] Descend A1 -0.7 -> -1.05 -> -1.17 -> -1.185 -> -1.2, then awaits floor support confirmation.',flush=True)
            print('[C20M] X aborts macro/axes; physical E-stop for gripper hazard (X does not stop servo).',flush=True)
        if return_gate is not None:
            print('[C20O] From released floor-level pickup pose to READY: C20READY (reverse A4 -> A1 -> A3 -> A2 -> A0)',flush=True)
        if args.c21_cycle:
            print('[C21N %s] C21MOVE: V5 AUTO CLOSE + V6 LIFT; V7 adds certified fold to A2 0.400rad HOLD (requires attached-bag/shield audit).'%postlift_mode,flush=True)
            print('[C21N %s] V7 HOLD: C21GRIP OK UNFOLDS then lowers; V6 HOLD: C21GRIP OK lowers. C21SUPPORTED releases/returns READY.'%postlift_mode,flush=True)
            print('[C21N GRIP STAGE MONITOR v2026-11-23] C21STATUS shows live phase, exact target and elapsed time.',flush=True)
            print('[C21D] After each completed H, automatic GSYNCOPEN CHECK + CONFIRM opens EMPTY gripper to 0.040m.',flush=True)
            print('[C21D] H moves the arm; AUTO GSYNC physically opens the servo. Never home while holding a bag.',flush=True)
            print('[C21D] Manual READY commands unlock only after successful automatic gripper sync.',flush=True)
            print('[C21D] If H finished under the OLD bridge, use C21SYNCOPEN ONCE (EMPTY gripper).',flush=True)
            print('[C21N V7] No C21GRIP command needed. Auto-closing cannot detect grip force; emergency stop accessible. X / C21STOP aborts axes.',flush=True)
            print('[C21C] Run PLAN_FRESH.sh in another terminal after homing and READY, then C21START here.',flush=True)
        if c20k_gate is not None:
            print('[C20K] Autonomous sequential: A0 -> A2 -> A3 -> A1 -> A4 (physical incident guard enforced)',flush=True)
            print('[C20K] One START: C20START | Stop immediately: X or C20STOP | speed 1.00',flush=True)
            print('[C20K] Does NOT close the gripper. Operate only with physical E-stop available.',flush=True)
            print('[C20L] Grip targets 0.000..0.040m; max 10mm/change. For full close use 0.010 -> 0.005 -> 0.000.',flush=True)
        print("[NOTE] Close Arduino Serial Monitor/miniterm/old bridge first. Ctrl+C quits.\n", flush=True)
        t_start = time.monotonic()
        warned_no_data = False
        sent_status_probe = False
        while rclpy.ok():
            raw = ser.readline()
            if raw:
                decoded = raw.decode("utf-8", errors="replace")
                node.process_serial_line(decoded)
                if args.c21_cycle and c21_home_pending and decoded.strip() == 'I HOMED':
                    c21_home_ack=True
                    c21_posthome.acknowledge()
                if c21_ready_gate is not None and c21_ready_gate.active:
                    ready_cmds,ready_notes=c21_ready_gate.on_info(time.monotonic(),decoded.strip(),node.state,node.q,node.last_j)
                    for ready_cmd in ready_cmds:
                        ser.write((ready_cmd+'\n').encode('ascii'));ser.flush()
                        print('[C21G READY -> ESP32] '+ready_cmd,flush=True)
                    for ready_note in ready_notes:print('[C21G READY] '+ready_note,flush=True)
                if c21_gate is not None and c21_gate.active:
                    commands_21, notes_21=c21_gate.on_info(time.monotonic(),decoded.strip(),node.state,node.q,node.last_j)
                    for command_21 in commands_21:
                        ser.write((command_21+'\n').encode('ascii'));ser.flush()
                        print('[C21 -> ESP32] '+command_21,flush=True)
                    for note_21 in notes_21:print('[C21] '+note_21,flush=True)
                if release_gate is not None and release_gate.active and decoded.lstrip().startswith('F '):
                    print('[C20M STOP] Firmware fault: '+decoded.strip(),flush=True)
                    release_gate.abort('firmware fault')
                # C20L waits for a fresh firmware-source acknowledgment before
                # sending a pose-holding P command. All motors remain untouched
                # until the operator has explicitly entered C20GRIP/C20OPEN.
                now_grip = time.monotonic()
                if grip_pending is not None:
                    if now_grip - grip_pending['requested_at'] > 2.0:
                        print('[C20L BLOCKED] No timely firmware authority reply; no P sent',flush=True)
                        grip_pending = None
                    elif decoded.startswith('I control '):
                        source = decoded[len('I control '):].split(';',1)[0].strip()
                        target = grip_pending['target']
                        grip_pending = None
                        wnd = node.gsync_pose_window
                        stationary = (len(wnd)>=3 and wnd[-1][0]-wnd[0][0]>=.8 and
                            all(max(x[1][j] for x in wnd)-min(x[1][j] for x in wnd)<.006 for j in range(5)))
                        if source != 'Serial':
                            print('[C20L BLOCKED] Control source '+source+' not Serial',flush=True)
                        elif (c20k_gate is not None and c20k_gate.active):
                            print('[C20L BLOCKED] Arm sequence still active',flush=True)
                        elif node.state != 2 or node.q is None or node.last_j is None or now_grip-node.last_j>.25:
                            print('[C20L BLOCKED] Missing fresh READY joint feedback',flush=True)
                        elif not stationary:
                            print('[C20L BLOCKED] Arm not stationary for 0.8s',flush=True)
                        elif abs(target-node.q[5])>.0105:
                            print('[C20L BLOCKED] Grip step >10mm; use smaller steps',flush=True)
                        elif target < node.q[5]-0.001 and (c20k_plan is None or
                              max(abs(node.q[j]-c20k_plan['goal'][j]) for j in range(5)) > .018):
                            print('[C20L BLOCKED] Cannot close unless the arm is at C20J grasp target',flush=True)
                        else:
                            current=list(node.q[:5])
                            command='P '+' '.join('%.5f'%v for v in current)+' %.5f'%target
                            ser.write((command+'\n').encode('ascii'));ser.flush()
                            print('[C20L -> ESP32] '+command,flush=True)
                            print('[C20L] Gripper target %.3fm. All 5 axis setpoints held at CURRENT feedback; watch for unexpected arm movement.'%target,flush=True)
                            grip_monitor={'q':current,'target':target,'until':now_grip+2.0}
                if grip_monitor is not None:
                    if node.state != 2 or node.q is None or node.last_j is None or now_grip-node.last_j>.3:
                        ser.write(b'X\n');ser.flush()
                        print('[C20L STOP] Lost J2; X sent',flush=True)
                        grip_monitor=None
                    elif max(abs(node.q[j]-grip_monitor['q'][j]) for j in range(5)) > .018:
                        ser.write(b'X\n');ser.flush()
                        print('[C20L STOP] Unexpected arm motion >0.018rad; X sent',flush=True)
                        grip_monitor=None
                    elif now_grip > grip_monitor['until']:
                        if abs(node.q[5]-grip_monitor['target'])>.003:
                            print('[C20L WARNING] Gripper reported position did not converge; check manually',flush=True)
                        else:
                            print('[C20L] Reported gripper position reached %.4fm; this is NOT grip-force feedback'%node.q[5],flush=True)
                        grip_monitor=None
                if place_gate is not None and place_gate.active:
                    cmds_n,notes_n=place_gate.on_info(time.monotonic(),decoded.strip(),node.state,node.q,node.last_j)
                    for command_n in cmds_n:
                        ser.write((command_n+'\n').encode('ascii'));ser.flush()
                        print('[C20N -> ESP32] '+command_n,flush=True)
                    for note_n in notes_n:print('[C20N] '+note_n,flush=True)
                if return_gate is not None and return_gate.active:
                    cmds_o, notes_o = return_gate.on_info(time.monotonic(), decoded.strip(),
                        node.state, node.q, node.last_j)
                    for co in cmds_o:
                        ser.write((co+'\n').encode('ascii'));ser.flush()
                        print('[C20O -> ESP32] '+co,flush=True)
                    for no in notes_o:print('[C20O] '+no,flush=True)
                if c20k_gate is not None and c20k_gate.active:
                    cmds, notes = c20k_gate.on_info(time.monotonic(), decoded.strip(),
                                                     node.state, node.q, node.last_j)
                    for command in cmds:
                        ser.write((command+'\n').encode('ascii'));ser.flush()
                        print('[C20K -> ESP32] '+command,flush=True)
                    for note in notes:print('[C20K] '+note,flush=True)
            now = time.monotonic()
            if node.last_j is None and now - t_start > 1.5 and not sent_status_probe:
                ser.write(b"?\n")
                sent_status_probe = True
                print("[PROBE] No J yet; sent '?' to request firmware info", flush=True)
            if node.last_j is None and now - t_start > 4 and not warned_no_data:
                print("[NO J] Check selected ARM port or firmware's Q quiet mode. "
                      "The raw I/F responses, if any, appear above.", flush=True)
                warned_no_data = True
            # C21C manual homing/READY adjustment completion locks.
            if args.c21_cycle:
                lock_now=time.monotonic()
                # C21D: do not unlock manual READY until post-H GSYNCOPEN finishes.
                if c21_home_pending:
                    cmds_h,notes_h=c21_posthome.tick(lock_now,node.state,node.q,node.last_j,
                        node.gsync_pose_window,node.gripper_sync_control,node.gripper_sync_control_at)
                    for cmd_h in cmds_h:
                        ser.write((cmd_h+'\n').encode('ascii'));ser.flush()
                        print('[C21D -> ESP32] '+cmd_h,flush=True)
                    for note_h in notes_h:print('[C21D] '+note_h,flush=True)
                    if c21_posthome.phase == 'done':
                        c21_home_pending=False;c21_home_ack=False;c21_posthome_failed=False
                    elif c21_posthome.phase == 'failed':
                        c21_posthome_failed=True
                if c21_manual_pending is not None:
                    pend=c21_manual_pending
                    if node.state!=2 or node.q is None or node.last_j is None or lock_now-node.last_j>.7:
                        ser.write(b'X\n');ser.flush()
                        print('[C21C] MANUAL A ABORT: stale or invalid J2 feedback; X sent',flush=True)
                        c21_manual_pending=None
                    else:
                        j=pend['axis'];target=pend['target'];q=node.q
                        if any(abs(q[k]-pend['initial'][k])>.03 for k in range(5) if k!=j):
                            ser.write(b'X\n');ser.flush()
                            print('[C21C] MANUAL A ABORT: unexpected other-axis movement; X sent',flush=True)
                            c21_manual_pending=None
                        else:
                            dist=abs(q[j]-target)
                            if dist<pend['best']-.0015:
                                pend['best']=dist;pend['progress']=lock_now
                            if dist<=.008:
                                if pend['settled'] is None:pend['settled']=lock_now
                                if lock_now-pend['settled']>=.7:
                                    print('[C21C] A%d reached %.6f, stationary confirmation complete'%(j,target),flush=True)
                                    c21_manual_pending=None
                            else:
                                pend['settled']=None
                            if c21_manual_pending is not None and (
                                lock_now-pend['start']>max(15.,min(60.,abs(pend['initial'][j]-target)/.22*5+10))
                                or (dist>.03 and lock_now-pend['progress']>6.)):
                                ser.write(b'X\n');ser.flush()
                                print('[C21C] MANUAL A ABORT: no encoder progress or timeout; X sent',flush=True)
                                c21_manual_pending=None
            # C20M: Same single serial owner and C20L P-based 10mm gripper stepping.
            # No arm-axis targets are generated by this macro.
            if release_gate is not None and release_gate.active:
                now_m = time.monotonic()
                target_m, note_m = release_gate.tick(
                    now_m, node.state, node.q, node.last_j, grip_pending is not None,
                    grip_monitor is not None)
                if note_m:
                    print('[C20M] '+note_m,flush=True)
                if target_m is not None:
                    grip_pending={'target':target_m,'requested_at':now_m}
                    ser.write(b'?\n');ser.flush()
                    print('[C20M] Checking Serial authority for %.3fm opening ...'%target_m,flush=True)
            if sys.stdin.isatty():
                ready, _, _ = select.select([sys.stdin], [], [], 0)
                if ready:
                    cmd = sys.stdin.readline().strip()
                    uc = cmd.upper()
                    ok = False
                    if args.c21_cycle:
                        now21=time.monotonic()
                        wnd=node.gsync_pose_window
                        stationary21=(len(wnd)>=3 and wnd[-1][0]>=.8 and
                          all(max(p[1][j] for p in wnd)-min(p[1][j] for p in wnd)<.006 for j in range(5)))
                        active21=(c21_gate is not None and c21_gate.active)
                        busy_ready21=(c21_ready_gate is not None and c21_ready_gate.active)
                        cs21=[];ns21=[]
                        if uc=='H':
                            if (c21_home_pending and not c21_posthome_failed) or c21_manual_pending is not None or busy_ready21:
                                ns21=['H BLOCKED: homing or manual joint adjustment still in progress; X to abort']
                            else:
                                reason=permit_h(now21,node.state,node.q,node.last_j,stationary21,active21)
                                if reason:ns21=['H BLOCKED: '+reason]
                                else:
                                    c21_gate=None
                                    c21_min_plan_epoch=time.time()
                                    c21_home_pending=True;c21_home_ack=False;c21_posthome_failed=False
                                    c21_posthome.begin(now21)
                                    cs21=['H'];ns21=['HOMING request sent. After I HOMED + stable J2, AUTO GSYNCOPEN CHECK and CONFIRM will run.']
                        elif uc=='C21SYNCOPEN':
                            # One-time recovery when the operator ALREADY homed with an older bridge.
                            # Same guarded auto CHECK -> CONFIRM used after every new H.
                            if active21 or c21_manual_pending is not None or busy_ready21:
                                ns21=['C21SYNCOPEN BLOCKED: arm motion/cycle is active']
                            elif c21_home_pending and not c21_posthome_failed:
                                ns21=['C21SYNCOPEN BLOCKED: post-home sync already running']
                            elif (node.state!=2 or node.q is None or node.last_j is None
                                  or now21-node.last_j>.3 or not stationary21):
                                ns21=['C21SYNCOPEN BLOCKED: need stationary fresh J2']
                            else:
                                c21_min_plan_epoch=time.time()
                                c21_home_pending=True;c21_home_ack=True;c21_posthome_failed=False
                                c21_posthome.begin(now21);c21_posthome.acknowledge()
                                ns21=['C21SYNCOPEN: operator declares gripper EMPTY; checking Serial control then opening servo to 0.040m.']
                        elif uc.startswith('A '):
                            parts=uc.split()
                            try:
                                if len(parts)!=3:raise ValueError('expected A <joint 0..4> <absolute radians>')
                                j=int(parts[1]);target=float(parts[2])
                                if c21_home_pending or c21_manual_pending is not None or busy_ready21:
                                    ns21=['A BLOCKED: post-home gripper sync or manual movement not yet complete']
                                else:
                                    reason=permit_manual_axis(now21,node.state,node.q,node.last_j,stationary21,active21 or busy_ready21,j,target)
                                    if reason:ns21=['A BLOCKED: '+reason]
                                    else:
                                        c21_gate=None
                                        c21_min_plan_epoch=time.time()
                                        if abs(node.q[j]-target)>.008:
                                            c21_manual_pending={'axis':j,'target':target,'initial':list(node.q[:5]),
                                                'start':now21,'progress':now21,'best':abs(node.q[j]-target),'settled':None}
                                            cs21=[f'A {j} {target:.6f}'];ns21=['Manual A in progress; next A command locked until encoder confirms arrival.']
                                        else:ns21=['A already at desired target; no movement needed']
                            except (ValueError,OverflowError) as ex:
                                ns21=['A BLOCKED: usage A 0 1.060 (joint id 0..4; absolute radians). '+str(ex)]
                        elif uc=='R':
                            if active21 or busy_ready21:ns21=['R BLOCKED: cycle active']
                            elif node.state!=3:ns21=['R BLOCKED: only permitted in J3 FAULT after investigating the fault']
                            else:
                                c21_gate=None;c21_min_plan_epoch=time.time()
                                cs21=['R'];ns21=['Fault reset sent. Homing will be required.']
                        elif uc.startswith('V '):
                            try:
                                v=float(uc.split()[1])
                                if len(uc.split())!=2 or not math.isfinite(v) or not .05<=v<=1 or active21 or busy_ready21 or c21_home_pending or c21_manual_pending is not None:
                                    raise ValueError('invalid range or active cycle')
                                cs21=[f'V {v:.2f}'];ns21=['Manual firmware speed changed']
                            except (ValueError,IndexError):ns21=['V BLOCKED: usage V 1.00 (0.05..1.00), idle only']
                        elif uc=='C21READY':
                            if active21 or busy_ready21 or c21_home_pending or c21_manual_pending is not None:
                                ns21=['C21READY BLOCKED: another arm operation active']
                            elif node.state!=2 or node.q is None or node.last_j is None or now21-node.last_j>.3:
                                ns21=['C21READY BLOCKED: fresh homed J2 feedback needed']
                            else:
                                try:
                                    proposed_ready=HomeReadyGate(node.q[:5])
                                    cr,nr=proposed_ready.request(now21,node.state,node.q,node.last_j,stationary21,False)
                                    cs21,ns21=cr,nr
                                    if proposed_ready.active:
                                        c21_ready_gate=proposed_ready
                                        c21_min_plan_epoch=time.time()
                                        ns21=['HOMED -> READY sequence A0,A1,A2,A3,A4. Follow encoder feedback.']+ns21
                                except (AssertionError,ValueError) as ex:
                                    ns21=['C21READY BLOCKED: post-home joint path fails guard; no axes moved. '+str(ex)]
                        elif uc in ('C21MOVE','C21START'):
                            if c21_home_pending or c21_manual_pending is not None or busy_ready21:
                                ns21=['C21MOVE BLOCKED: homing or manual READY movement still in progress']
                            elif active21:
                                ns21=['BLOCKED: C21 approach/cycle already running']
                            else:
                                try:
                                    doc21=load_recent_plan(c21_file,c21_min_plan_epoch)
                                    plan21=load_plan(c21_file)
                                    if postlift_mode=='V7':
                                        import hashlib
                                        # Explicit supervised operator-trial override applies ONLY
                                        # to V7's attached-object certificate. Grasp planning,
                                        # all firmware limits, C20C2 known collision combination,
                                        # encoder feedback, and autonomous stop logic remain live.
                                        if v7_operator_trial:
                                            cert=None
                                            proposed=MoveGripCycleV7(plan21,certificate=None,
                                                                    experimental=True)
                                            print('[V7 OPERATOR TRIAL] ATTACHED BAG/SHIELD AUDIT NOT VERIFIED; operator assumes clearance responsibility.',flush=True)
                                        else:
                                            # Default V7: require exact plan-bound clearance proof.
                                            auditfile=Path(__file__).resolve().parent/'c21_v7_attached_audit.json'
                                            if not auditfile.is_file():
                                                raise ValueError('V7 needs offline attached-bag/shield audit: c21_v7_attached_audit.json (or C21_V7_OPERATOR_TRIAL=1 for supervised experimental mode)')
                                            cert=json.loads(auditfile.read_text())
                                            phash=hashlib.sha256(c21_file.read_bytes()).hexdigest()
                                            validate_audit_receipt(cert,plan21['goal'],phash)
                                            proposed=MoveGripCycleV7(plan21,certificate=cert)
                                    else:
                                        proposed=MoveGripCycleV6(plan21)
                                    commands,notes=proposed.request(now21,node.state,node.q,node.last_j,stationary21)
                                    cs21,ns21=commands,notes
                                    if proposed.active:
                                        c21_gate=proposed
                                        c21_min_plan_epoch=time.time()
                                        ns21=['[C21N] ACTIVE +13mm FORWARD / LEFT 15mm; plan revision '+str(doc21['planning_revision']),
                                              'LOADED NEW camera measurement '+str(doc21['fresh_midpoint_m']),
                                              'FRESH IK '+str([round(x,6) for x in plan21['goal']]),
                                              'MOVEIT full-cycle checked states '+str(doc21['cycle_state_checks'])]+ns21
                                        if not doc21.get('camera_mount_calibrated') or not doc21.get('arm_position_live'):
                                            ns21.insert(0,'CAUTION: camera mount/live arm flags FALSE; user must verify physical clearance')
                                    else:c21_gate=None
                                except (ValueError,OSError,KeyError,AssertionError,TypeError) as ex:
                                    ns21=['C21START BLOCKED: '+str(ex)]
                        elif uc=='C21GRIP':
                            if c21_gate is None:ns21=['BLOCKED: no prior C21MOVE']
                            else:cs21,ns21=c21_gate.confirm_alignment(now21,node.state,node.q,node.last_j,stationary21)
                        elif uc=='C21STATUS':
                            if c21_gate is None:
                                ns21=['C21STATUS: no active or retained pickup sequence']
                            else:
                                phase=str(c21_gate.phase); group=str(c21_gate.group)
                                stage=c21_gate.stage
                                tgt='none' if stage is None else str(stage)
                                elapsed='none' if c21_gate.command_sent is None else '%.2fs'%(now21-c21_gate.command_sent)
                                observed='none' if node.q is None else ('%.4fm'%node.q[5])
                                ns21=['C21STATUS: phase=%s group=%s step=%d stage=%s elapsed=%s J2grip=%s last_error=%s'%(
                                    phase,group,c21_gate.index+1,tgt,elapsed,observed,c21_gate.last_error)]
                        elif uc=='C21GRIP OK':
                            if c21_gate is None:ns21=['BLOCKED: no running cycle']
                            else:cs21,ns21=c21_gate.confirm_grip(now21,node.state,node.q,node.last_j,stationary21)
                        elif uc=='C21SUPPORTED':
                            if c21_gate is None:ns21=['BLOCKED: no running cycle']
                            else:cs21,ns21=c21_gate.confirm_supported(now21,node.state,node.q,node.last_j,stationary21)
                        elif uc in ('X','C21STOP'):
                            if c21_gate is not None:cs21,ns21=c21_gate.abort('operator '+uc)
                            if c21_ready_gate is not None and c21_ready_gate.active:
                                ready_stop, ready_msg=c21_ready_gate.stop('operator '+uc)
                                cs21+=ready_stop;ns21+=ready_msg
                            c21_home_pending=False;c21_home_ack=False;c21_manual_pending=None
                            c21_posthome.cancel();c21_posthome_failed=False
                            c21_min_plan_epoch=time.time()
                            if 'X' not in cs21:cs21.append('X')
                        elif uc in ('?','E'):
                            cs21=[uc]
                        else:
                            ns21=['BLOCKED: C21D commands: H (auto GSYNCOPEN), C21SYNCOPEN (old-home recovery), A <id> <rad>, V 1.00, C21READY, C21MOVE, C21GRIP, C21GRIP OK, C21SUPPORTED, X, ?, E']
                        for command_21 in cs21:
                            ser.write((command_21+'\n').encode('ascii'));ser.flush()
                            print('[C21C -> ESP32] '+command_21,flush=True)
                        for note_21 in ns21:print('[C21C] '+note_21,flush=True)
                        continue
                    if c20k_gate is not None and (uc.startswith('C20GRIP ') or uc == 'C20OPEN'):
                        if (release_gate is not None and release_gate.active) or (place_gate is not None and place_gate.active) or (return_gate is not None and return_gate.active):
                            print('[C20N BLOCKED] Place/release macro active; X to abort',flush=True)
                            continue
                        try:
                            target = .04 if uc=='C20OPEN' else float(cmd.split()[1])
                            if not math.isfinite(target) or not (.000<=target<=.040):
                                raise ValueError('target range 0.000..0.040m')
                            if len(cmd.split()) != (1 if uc=='C20OPEN' else 2):
                                raise ValueError('syntax')
                            if c20k_gate.active:
                                raise ValueError('C20K sequence active')
                            if grip_pending is not None or grip_monitor is not None:
                                raise ValueError('gripper command pending / verifying')
                            if node.state!=2 or node.q is None or node.last_j is None or time.monotonic()-node.last_j>.25:
                                raise ValueError('fresh READY feedback needed')
                            if abs(target-node.q[5])>.0105:
                                raise ValueError('gripper step >10mm; use smaller step')
                            grip_pending={'target':target,'requested_at':time.monotonic()}
                            ser.write(b'?\n');ser.flush()
                            print('[C20L] Requested %.3fm; checking Serial authority automatically ...'%target,flush=True)
                        except (ValueError,IndexError) as exc:
                            print('[C20L BLOCKED] '+str(exc)+'; gradual close 0.010 -> 0.005 -> 0.000; reopen in <=10mm steps',flush=True)
                    elif return_gate is not None and uc == 'C20READY':
                        wnd=node.gsync_pose_window
                        stationary=(len(wnd)>=3 and wnd[-1][0]-wnd[0][0]>=.8 and
                          all(max(p[1][j] for p in wnd)-min(p[1][j] for p in wnd)<.006 for j in range(5)))
                        busy=(c20k_gate.active or place_gate.active or release_gate.active
                              or grip_pending is not None or grip_monitor is not None)
                        cmds_o,notes_o=return_gate.request(time.monotonic(),node.state,node.q,
                            node.last_j,stationary,busy)
                        for co in cmds_o:
                            ser.write((co+'\n').encode('ascii'));ser.flush()
                            print('[C20O -> ESP32] '+co,flush=True)
                        for no in notes_o:print('[C20O] '+no,flush=True)
                    elif place_gate is not None and uc == 'C20PLACE FLOOR':
                        wnd=node.gsync_pose_window
                        stationary=(len(wnd)>=3 and wnd[-1][0]-wnd[0][0]>=.8 and
                            all(max(p[1][j] for p in wnd)-min(p[1][j] for p in wnd)<.006 for j in range(5)))
                        cmds_n,notes_n=place_gate.request(time.monotonic(),node.state,node.q,node.last_j,
                            stationary, c20k_gate.active or release_gate.active or grip_pending is not None or grip_monitor is not None or return_gate.active)
                        for command_n in cmds_n:
                            ser.write((command_n+'\n').encode('ascii'));ser.flush()
                            print('[C20N -> ESP32] '+command_n,flush=True)
                        for note_n in notes_n:print('[C20N] '+note_n,flush=True)
                    elif release_gate is not None and uc == 'C20RELEASE SUPPORTED':
                        wnd=node.gsync_pose_window
                        stationary_n=(len(wnd)>=3 and wnd[-1][0]-wnd[0][0]>=.8 and
                            all(max(p[1][j] for p in wnd)-min(p[1][j] for p in wnd)<.006 for j in range(5)))
                        why_n=place_gate.release_ready(time.monotonic(),node.state,node.q,node.last_j,stationary_n)
                        if why_n:
                            print('[C20N BLOCKED] '+why_n+'; no release command sent',flush=True)
                            continue
                        wnd=node.gsync_pose_window
                        stationary=(len(wnd)>=3 and wnd[-1][0]-wnd[0][0]>=.8 and
                            all(max(p[1][j] for p in wnd)-min(p[1][j] for p in wnd)<.006 for j in range(5)))
                        ok_m,note_m=release_gate.request(time.monotonic(),node.state,node.q,
                            node.last_j,stationary,
                            c20k_gate.active or grip_pending is not None or grip_monitor is not None or return_gate.active)
                        print('[C20M] '+note_m,flush=True)
                    elif c20k_gate is not None and uc == 'C20START':
                        if return_gate is not None and return_gate.active:
                            print('[C20O BLOCKED] Return sequence running',flush=True)
                            continue
                        if place_gate is not None and place_gate.phase!='IDLE':
                            print('[C20N BLOCKED] Pick controller cannot run after floor-place was requested',flush=True)
                            continue
                        if release_gate is not None and release_gate.active:
                            print('[C20M BLOCKED] Release active; use X to stop first',flush=True)
                            continue
                        wnd=node.gsync_pose_window
                        stationary=(len(wnd)>=3 and wnd[-1][0]-wnd[0][0]>=.8 and
                            all(max(p[1][j] for p in wnd)-min(p[1][j] for p in wnd)<.006 for j in range(5)))
                        cmds,notes=c20k_gate.request_start(time.monotonic(),node.state,node.q,node.last_j,stationary)
                        for command in cmds:
                            ser.write((command+'\n').encode('ascii'));ser.flush()
                            print('[C20K -> ESP32] '+command,flush=True)
                        for note in notes:print('[C20K] '+note,flush=True)
                    elif c20k_gate is not None and uc in ('C20STOP','X'):
                        if return_gate is not None and return_gate.active:
                            _,notes_o=return_gate.stop('operator '+uc)
                            for no in notes_o:print('[C20O] '+no,flush=True)
                        if place_gate is not None and place_gate.active:
                            _,notes_n=place_gate.abort('operator '+uc)
                            for note_n in notes_n:print('[C20N] '+note_n,flush=True)
                        if release_gate is not None and release_gate.active:
                            print('[C20M] '+release_gate.abort('operator '+uc),flush=True)
                            grip_pending=None
                            grip_monitor=None
                        cmds,notes=c20k_gate.abort('operator '+uc)
                        if 'X' not in cmds:cmds.append('X')
                        for command in cmds:
                            ser.write((command+'\n').encode('ascii'));ser.flush()
                            print('[C20K -> ESP32] '+command,flush=True)
                        for note in notes:print('[C20K] '+note,flush=True)
                    elif return_gate is not None and return_gate.active and uc not in ('?','E'):
                        print('[C20O BLOCKED] Automatic return active; X to abort',flush=True)
                    elif place_gate is not None and place_gate.active and uc not in ('?','E'):
                        print('[C20N BLOCKED] Automatic reverse-lift active; X to abort',flush=True)
                    elif release_gate is not None and release_gate.active and uc not in ('?','E'):
                        print('[C20M BLOCKED] Release in progress; X to abort',flush=True)
                    elif c20k_gate is not None and c20k_gate.active and uc not in ('?','E'):
                        print('[C20K BLOCKED] autonomous sequence active; enter X to abort',flush=True)
                    elif c8_gate is not None and c8_gate.running and uc not in ('X','T8ABORT','?','E'):
                        print('[C8 BLOCKED] segment running; X/T8ABORT to stop',flush=True)
                    elif c8_gate is not None and uc == 'T8PREVIEW':
                        print(c8_gate.describe(), flush=True)
                    elif c8_gate is not None and uc == 'T8ARM':
                        wnd=node.gsync_pose_window
                        stationary=(len(wnd)>=3 and wnd[-1][0]-wnd[0][0]>=.8 and
                           all(max(x[1][j] for x in wnd)-min(x[1][j] for x in wnd)<.006 for j in range(5)))
                        age=(time.monotonic()-node.gripper_sync_control_at if node.gripper_sync_control_at is not None else None)
                        print('[C8] '+c8_gate.arm(time.monotonic(),node.state,node.q,node.last_j,
                           node.gripper_sync_control,age,stationary),flush=True)
                    elif c8_gate is not None and uc == 'T8RUN':
                        age=(time.monotonic()-node.gripper_sync_control_at if node.gripper_sync_control_at is not None else None)
                        print('[C8] '+c8_gate.start(time.monotonic(),node.state,node.q,node.last_j,
                           node.gripper_sync_control,age),flush=True)
                    elif c8_gate is not None and uc in ('T8ABORT','X'):
                        cmds,notes=c8_gate.abort('operator '+uc)
                        if uc=='X' and not cmds: cmds=['X']
                        for c in cmds:
                            ser.write((c+'\n').encode('ascii'));ser.flush()
                            print('[C8 -> ESP32] '+c,flush=True)
                        for n in notes:print('[C8] '+n,flush=True)
                    elif c7_gate is not None and c7_gate.running and uc not in ('X','TABORT','?','E'):
                        print('[C7 BLOCKED] microtest running; X/TABORT to stop', flush=True)
                    elif c7_gate is not None and uc == 'TPREVIEW':
                        ix = c7_gate.p['micro_idx']
                        a = c7_gate.p['vals'][0]
                        b = c7_gate.p['vals'][ix[-1]]
                        print('[C7 PREVIEW] start=' + str([round(x,5) for x in a]),flush=True)
                        print('[C7 PREVIEW] end=  ' + str([round(x,5) for x in b]),flush=True)
                        print('[C7 PREVIEW] delta=' + str([round(y-x,5) for x,y in zip(a,b)]),flush=True)
                        print('[C7 PREVIEW] no command sent',flush=True)
                    elif c7_gate is not None and uc == 'TARM' and (
                            len(node.gsync_pose_window) < 3
                            or node.gsync_pose_window[-1][0]-node.gsync_pose_window[0][0] < 0.8
                            or any(max(p[1][j] for p in node.gsync_pose_window)-
                                   min(p[1][j] for p in node.gsync_pose_window) > 0.006
                                   for j in range(5))):
                        print('[C7 BLOCKED] Need 0.8s stationary J 2 feedback (<0.006rad drift)', flush=True)
                    elif c7_gate is not None and uc == 'TARM':
                        age = (time.monotonic()-node.gripper_sync_control_at
                               if node.gripper_sync_control_at is not None else None)
                        msg=c7_gate.arm(time.monotonic(),node.state,node.q,node.last_j,
                                        node.gripper_sync_control,age)
                        print('[C7] ' + msg,flush=True)
                    elif c7_gate is not None and uc == 'TRUN':
                        age = (time.monotonic()-node.gripper_sync_control_at
                               if node.gripper_sync_control_at is not None else None)
                        msg=c7_gate.start(time.monotonic(),node.state,node.q,node.last_j,
                                          node.gripper_sync_control,age)
                        print('[C7] ' + msg,flush=True)
                    elif c7_gate is not None and uc == 'TABORT':
                        cmds,notes=c7_gate.abort('operator TABORT')
                        for c in cmds:
                            ser.write((c+'\n').encode('ascii'));ser.flush()
                            print('[C7 -> ESP32] '+c,flush=True)
                        for n in notes:print('[C7] '+n,flush=True)
                    elif c7_gate is not None and uc == 'X':
                        c7_gate.abort('operator X')
                        ser.write(b'X\n');ser.flush()
                        print('[C7 -> ESP32] X (immediate stop)',flush=True)
                    elif uc in ('GSYNCOPEN CHECK', 'GSYNCOPEN CONFIRM'):
                        dry = (uc == 'GSYNCOPEN CHECK')
                        if not (args.allow_motion and args.enable_gripper_state_sync):
                            print('[GSYNCOPEN BLOCKED] --allow-motion and --enable-gripper-state-sync required', flush=True)
                        elif (node.state != 2 or node.q is None or node.last_j is None
                              or time.monotonic() - node.last_j > 0.25):
                            print('[GSYNCOPEN BLOCKED] Need fresh J 2 encoder feedback', flush=True)
                        elif (node.gripper_sync_control != 'Serial' or node.gripper_sync_control_at is None
                              or time.monotonic() - node.gripper_sync_control_at > 10.0):
                            print('[GSYNCOPEN BLOCKED] Enter ? then verify a recent I control Serial line', flush=True)
                        elif (len(node.gsync_pose_window) < 3
                              or node.gsync_pose_window[-1][0] - node.gsync_pose_window[0][0] < 0.8
                              or any(max(p[1][i] for p in node.gsync_pose_window) -
                                     min(p[1][i] for p in node.gsync_pose_window) > 0.006 for i in range(5))):
                            print('[GSYNCOPEN BLOCKED] Need at least 0.8s stationary, fresh J2 feedback (<0.006rad drift on every axis)', flush=True)
                        elif not (-0.002 <= node.q[5] <= 0.005 or abs(node.q[5] - 0.04) <= 0.003):
                            print('[GSYNCOPEN BLOCKED] Unexpected physical gripper feedback', flush=True)
                        elif abs(node.q[5]-0.04) <= 0.003:
                            print('[GSYNCOPEN] Model already reports open 0.040m; no command needed', flush=True)
                        else:
                            live = list(node.q[:5])
                            payload = 'P ' + ' '.join('%.5f' % v for v in live) + ' 0.04000'
                            if dry:
                                node.gsync_preview = (tuple(live), time.monotonic())
                                print('[GSYNCOPEN CHECK] No command sent. Proposed: ' + payload, flush=True)
                                print('[GSYNCOPEN CHECK] P holds CURRENT five joints and sets modeled gripper OPEN; may physically move arm/gripper if CONFIRMED.', flush=True)
                                print('[GSYNCOPEN CHECK] Before CONFIRM: verify jaws already OPEN, mechanical support, clear swept space, and no RC activity.', flush=True)
                            else:
                                # Check source again as close to transmission as possible.
                                if (time.monotonic() - node.last_j > 0.25
                                        or time.monotonic() - node.gripper_sync_control_at > 10.0):
                                    print('[GSYNCOPEN BLOCKED] Feedback/source status became stale', flush=True)
                                elif (node.gsync_preview is None
                                      or time.monotonic() - node.gsync_preview[1] > 20.0
                                      or any(abs(node.q[i] - node.gsync_preview[0][i]) > 0.005 for i in range(5))):
                                    print('[GSYNCOPEN BLOCKED] Run CHECK again: no recent preview or physical pose changed >0.005rad', flush=True)
                                else:
                                    node.gsync_preview = None
                                    ser.write((payload + '\n').encode('ascii'))
                                    ser.flush()
                                    print('[GSYNCOPEN -> ESP32] ' + payload, flush=True)
                                    print('[GSYNCOPEN] Verify J finger=0.0400 and ? gripper: active. Abort on any unexpected arm/gripper movement.', flush=True)
                    elif uc in ("?", "E", "X"):
                        ok = True
                    elif uc == "H" and args.allow_motion:
                        if (node.state in (0, 2) and
                                node.last_j is not None and
                                time.monotonic() - node.last_j < 0.5):
                            print("[HOMING] Manual homing requested", flush=True)
                            ok = True
                        else:
                            print("[BLOCKED] H requires fresh J 0 or J 2 feedback", flush=True)
                    elif uc == "R" and args.allow_motion:
                        if node.state == 3:
                            print("[WARNING] R clears a fault and loses homing; only reset after investigating the fault cause", flush=True)
                            ok = True
                        else:
                            print("[BLOCKED] R only permitted in J 3 FAULT state", flush=True)
                    elif uc.startswith("G ") and args.allow_motion and args.allow_gripper_calibration:
                        parts = uc.split()
                        try:
                            if len(parts) != 2 or not parts[1].isdigit():
                                raise ValueError
                            pulse_us = int(parts[1])
                            if not (500 <= pulse_us <= 2500):
                                raise ValueError
                            if (node.state != 2 or node.q is None or node.last_j is None
                                    or time.monotonic() - node.last_j > 0.3):
                                print("[BLOCKED] G requires fresh J 2 homed feedback", flush=True)
                            else:
                                print(f"[MANUAL GRIPPER] Sending G {pulse_us} us; keep fingers/obstacles clear", flush=True)
                                ok = True
                        except ValueError:
                            print("[BLOCKED] Usage: G 1500 (integer microseconds, firmware range 500..2500)", flush=True)
                    elif uc.startswith("V ") and args.allow_motion:
                        parts = uc.split()
                        try:
                            if len(parts) != 2:
                                raise ValueError
                            value = float(parts[1])
                            if not math.isfinite(value) or not (0.05 <= value <= 1.0):
                                raise ValueError
                            ok = True
                        except ValueError:
                            print("[BLOCKED] Usage: V 1.0 (firmware range 0.05..1.0)", flush=True)
                    elif uc.startswith("A ") and args.allow_motion:
                        parts = uc.split()
                        try:
                            if len(parts) != 3:
                                raise ValueError
                            joint_id = int(parts[1]); target = float(parts[2])
                            if joint_id < 0 or joint_id >= 5 or not math.isfinite(target):
                                raise ValueError
                            if (node.state != 2 or node.q is None or node.last_j is None
                                    or time.monotonic() - node.last_j > 0.3):
                                print("[BLOCKED] Need fresh J 2 homed joint feedback", flush=True)
                            elif not (JOINT_LIMITS[joint_id][0] <= target <= JOINT_LIMITS[joint_id][1]):
                                print("[BLOCKED] Target is outside firmware joint limits", flush=True)
                            else:
                                ok = True
                        except ValueError:
                            print("[BLOCKED] Usage: A 0 1.05", flush=True)
                    elif cmd:
                        print("[BLOCKED] Commands: ?, E, X"
                              + (", H, A <id> <absolute radians>, V <scale>, R (fault only)" if args.allow_motion else "")
                              + ". No automatic N/P commands are sent.", flush=True)
                    if ok:
                        ser.write((uc + "\n").encode("ascii"))
                        ser.flush()
                        print("[PC -> ESP32] " + uc, flush=True)
            node.stale_check()
            if c21_ready_gate is not None and c21_ready_gate.active:
                ready_commands,ready_notes=c21_ready_gate.tick(time.monotonic(),node.state,node.q,node.last_j,
                    node.gripper_sync_control,node.gripper_sync_control_at)
                for rc in ready_commands:
                    ser.write((rc+'\n').encode('ascii'));ser.flush()
                    print('[C21G READY -> ESP32] '+rc,flush=True)
                for rn in ready_notes:print('[C21G READY] '+rn,flush=True)
            if c21_gate is not None:
                cmds21,notes21=c21_gate.tick(time.monotonic(),node.state,node.q,node.last_j,
                    node.gripper_sync_control,node.gripper_sync_control_at)
                for command21 in cmds21:
                    ser.write((command21+'\n').encode('ascii'));ser.flush()
                    print('[C21 -> ESP32] '+command21,flush=True)
                for note21 in notes21:print('[C21] '+note21,flush=True)
            if place_gate is not None:
                cmds_n,notes_n=place_gate.tick(time.monotonic(),node.state,node.q,node.last_j,
                     node.gripper_sync_control,node.gripper_sync_control_at)
                for command_n in cmds_n:
                    ser.write((command_n+'\n').encode('ascii'));ser.flush()
                    print('[C20N -> ESP32] '+command_n,flush=True)
                for note_n in notes_n:print('[C20N] '+note_n,flush=True)
            if return_gate is not None:
                cmds_o,notes_o=return_gate.tick(time.monotonic(),node.state,node.q,node.last_j,
                     node.gripper_sync_control,node.gripper_sync_control_at)
                for co in cmds_o:
                    ser.write((co+'\n').encode('ascii'));ser.flush()
                    print('[C20O -> ESP32] '+co,flush=True)
                for no in notes_o:print('[C20O] '+no,flush=True)
            if c20k_gate is not None:
                cmds,notes=c20k_gate.tick(time.monotonic(),node.state,node.q,node.last_j,
                     node.gripper_sync_control,node.gripper_sync_control_at)
                for command in cmds:
                    ser.write((command+'\n').encode('ascii'));ser.flush()
                    print('[C20K -> ESP32] '+command,flush=True)
                for note in notes:print('[C20K] '+note,flush=True)
            if c8_gate is not None:
                cmds,notes=c8_gate.tick(time.monotonic(),node.state,node.q,node.last_j)
                for c in cmds:
                    ser.write((c+'\n').encode('ascii'));ser.flush()
                    print('[C8 -> ESP32] '+c,flush=True)
                for n in notes:print('[C8] '+n,flush=True)
            if c7_gate is not None:
                cmds,notes=c7_gate.tick(time.monotonic(),node.state,node.q,node.last_j)
                for c in cmds:
                    ser.write((c+'\n').encode('ascii'))
                    ser.flush()
                    print('[C7 -> ESP32] ' + c,flush=True)
                for n in notes: print('[C7] ' + n,flush=True)
            rclpy.spin_once(node, timeout_sec=0.0)
    except serial.SerialException as exc:
        print("[SERIAL ERROR] " + str(exc), file=sys.stderr, flush=True)
        print("Close other port owners. If Permission denied: add your user to dialout, then log out/in.",
              file=sys.stderr, flush=True)
        return 2
    except KeyboardInterrupt:
        print("\n[CLOSING] Serial owner stopped", flush=True)
    finally:
        if c21_gate is not None and c21_gate.active and ser is not None and ser.is_open:
            try:
                ser.write(b'X\n');ser.flush()
                print('[C21] Bridge exiting during active cycle: X sent to arm axes; servo may still be moving',flush=True)
            except Exception as ex:
                print('[C21] STOP FAILED, USE PHYSICAL E-STOP: '+str(ex),flush=True)
        if return_gate is not None and return_gate.active and ser is not None and ser.is_open:
            try:
                ser.write(b'X\n');ser.flush()
                print('[C20O] Bridge exit during return: X sent',flush=True)
            except Exception as ex:
                print('[C20O ERROR] Physical E-stop required: '+str(ex),flush=True)
        if place_gate is not None and place_gate.active and ser is not None and ser.is_open:
            try:
                ser.write(b'X\n');ser.flush()
                print('[C20N] Bridge exit during lowering: X sent',flush=True)
            except Exception as ex:
                print('[C20N ERROR] Physical E-stop required: '+str(ex),flush=True)
        if release_gate is not None and release_gate.active:
            print('[C20M WARNING] Bridge exited mid-release. Servo motion is not stopped by X; check gripper physically.',flush=True)
        if c20k_gate is not None and c20k_gate.active and ser is not None and ser.is_open:
            try:
                ser.write(b'X\n');ser.flush()
                print('[C20K] Bridge exit during active sequence: X sent',flush=True)
            except Exception as ex:
                print('[C20K ERROR] Software X unavailable, use PHYSICAL E-stop: '+str(ex),flush=True)
        if c8_gate is not None and c8_gate.running and ser is not None and ser.is_open:
            try:
                ser.write(b'X\n');ser.flush()
                print('[C8] Bridge exit: X sent',flush=True)
            except Exception as ex:
                print('[C8 ERROR] X unavailable: use physical E-stop: '+str(ex),flush=True)
        if c7_gate is not None and c7_gate.running and ser is not None and ser.is_open:
            try:
                ser.write(b'X\n');ser.flush()
                print('[C7] Bridge exit: X sent', flush=True)
            except Exception as ex:
                print('[C7 ERROR] Stop command unavailable: physical stop required: '+str(ex),flush=True)
        if ser is not None and ser.is_open:
            ser.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
