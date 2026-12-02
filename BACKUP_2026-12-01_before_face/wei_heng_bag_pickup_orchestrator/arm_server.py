"""Arm server: keeps Wei Heng's arm stack running and takes commands from the task coordinator.

Runs on ROS's default FastDDS, domain 0 (like the arm test). The coordinator runs on the
nav setup (CycloneDDS, domain 42), so the two talk through files only:

  commands  -> ~/.ros/bag_pickup_logs/arm_server_cmd     (named pipe, one command per line)
  state     <- ~/.ros/bag_pickup_logs/arm_server_state.json (rewritten atomically)

Commands:
  READY     HOME -> READY (sent by the mission once the base has stopped at the bag)
  HOME      fold back to HOME (empty gripper only) before the base drives again
  PICKUP    search if needed, face, wrist-follow, PLAN_FRESH, V6 to the HOLD, grip check
  MEASURE   report the bag handle midpoint (arm base_link) without moving (reading saved to
            measure_reading.json)
  PICKUP_SAVED  like PICKUP but plans from pickup_reading.json (no look, no search; 29 Nov)
  LOWER     C21GRIP OK   (bag back to the floor pose)
  RELEASE   C21SUPPORTED (open + return to READY) - only when the bag rests on the floor
  RECOVER   failed/empty grasp: open the empty gripper where it is, back to READY
  STOP      C21STOP (axes stop; the gripper is not opened)
  QUIT

States: STARTING, HOMED (folded at HOME), IDLE (at READY), BUSY, HOLDING, LOWERED, FAULT, STOPPED.

    ros2 run wei_heng_bag_pickup_orchestrator arm_server
"""
import json
import math
import os
import select
import signal
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from . import arm_checks as ac
from .arm_bringup_test import (bring_up, collect_reading, ensure_feedback, fresh_detection, go_ready, home_arm,
                               pickup_to_hold, recover_to_ready, run_plan_fresh, say, scan_a3)
from .orchestrator_node import ArmSide, PATH_DEFAULTS
from .processes import ArmBridge, make_arm_services

CMD_PIPE = 'arm_server_cmd'
STATE_FILE = 'arm_server_state.json'

# Grip check: after the lift, if the arm camera still sees handles at the pre-grasp spot
# AND floor height, the bag was not taken.
GRIP_CHECK_XY_M = 0.07
GRIP_CHECK_Z_M = 0.04
GRIP_CHECK_WAIT_S = 4.0


def grip_check(before, after_payloads):
    """before: converter payload measured before the grasp. after_payloads: payloads seen
    at the HOLD. Returns 'miss' (bag still on the floor where it was) or 'likely_held'."""
    if before is None:
        return 'unknown'
    _, _, m0 = ac.contacts(before)
    for p in after_payloads:
        if p.get('status') != 'BOTH_CONTACTS_MEASURED':
            continue
        try:
            _, _, m = ac.contacts(p)
        except (KeyError, TypeError, ValueError):
            continue
        if math.hypot(m[0] - m0[0], m[1] - m0[1]) <= GRIP_CHECK_XY_M and abs(m[2] - m0[2]) <= GRIP_CHECK_Z_M:
            return 'miss'
    # 27 Nov: with NO camera frames at the hold the check proves nothing (a real miss was
    # reported 'likely_held' from 0 frames). Only call it held when the camera did look.
    return 'likely_held' if after_payloads else 'unknown'


MEASURE_FILE = 'measure_reading.json'    # 29 Nov: last MEASURE reading (arm base_link)
PICKUP_FILE = 'pickup_reading.json'      # 29 Nov: reading for PICKUP_SAVED (written by the coordinator)
SETTLE_WORDS = ('not stationary', 'must settle', 'arm not stationary')
SETTLE_TRIES = 10
SETTLE_WAIT_S = 1.5



def save_arm_frame(arm, log_dir, note):
    """30 Nov (user): keep the arm-camera picture of every failed measurement (to see / retrain on the views
    the detector misses). Best effort: never breaks the server."""
    try:
        import cv2
        import numpy as np
        m = getattr(arm, 'last_image', None)
        if m is None:
            say('no arm-camera picture available to save')
            return
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        if m.encoding == 'rgb8':
            a = a[:, :, ::-1]
        a = np.ascontiguousarray(a).copy()
        cv2.putText(a, note[:80], (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        d = log_dir / 'measure_fail_pictures'
        d.mkdir(parents=True, exist_ok=True)
        path = d / ('measure_fail_%s.jpg' % time.strftime('%Y%m%d_%H%M%S'))
        cv2.imwrite(str(path), a)
        say('saved the arm-camera picture of the failed measurement: %s' % path)
    except Exception as exc:
        say('could not save the arm-camera picture: %r' % (exc,))


def send_settled(bridge, cmd, done, timeout, stop):
    """28 Nov: send an operator command (C21GRIP OK / C21SUPPORTED) and wait for `done` or an
    abort. The friend's bridge refuses them while the arm is still settling ('BLOCKED: robot not
    stationary yet' right after LOWERING DONE): the release then waited 240 s for nothing. Now:
    wait a moment and send again (up to SETTLE_TRIES); any other refusal is returned at once."""
    ev = None
    for attempt in range(SETTLE_TRIES):
        if stop.is_set():
            return None
        time.sleep(SETTLE_WAIT_S if attempt else 1.0)
        mark = bridge.mark()
        bridge.send(cmd, operator=True)
        ev = bridge.wait_for(set(done) | {'blocked'}, mark, timeout, stop)
        if ev is None or ev[2] != 'blocked':
            return ev
        if not any(w in (ev[4] or '') for w in SETTLE_WORDS):
            return ev                      # a real refusal: report it
        say('%s refused (%s): waiting for the arm to settle, try %d/%d'
            % (cmd, ev[4].strip(), attempt + 1, SETTLE_TRIES))
    return ev


class StateFile:
    def __init__(self, path):
        self.path = Path(path)
        self.seq = 0
        self.data = {}

    def set(self, state, **kw):
        self.seq += 1
        self.data = dict(seq=self.seq, state=state, time=time.time(), **kw)
        tmp = self.path.with_suffix('.tmp')
        tmp.write_text(json.dumps(self.data))
        os.replace(tmp, self.path)
        say('STATE %s %s' % (state, json.dumps(kw)[:160]))


def main():
    os.environ.pop('RMW_IMPLEMENTATION', None)   # arm stack on FastDDS (see arm_bringup_test)
    os.environ.pop('CYCLONEDDS_URI', None)
    cfg = dict(PATH_DEFAULTS)
    log_dir = Path(cfg['log_dir'])
    log_dir.mkdir(parents=True, exist_ok=True)
    active = Path(cfg['active_c21n_dir'])
    st = StateFile(log_dir / STATE_FILE)
    st.set('STARTING')
    stop = threading.Event()

    def on_signal(sig, _frame):
        say('STOP SIGNAL %s: stopping (arm holds where it is; gripper unchanged)' % sig)
        stop.set()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, on_signal)

    ctx = Context()
    rclpy.init(context=ctx, domain_id=0, signal_handler_options=SignalHandlerOptions.NO)
    arm = ArmSide(ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(arm)
    def spin():
        while ctx.ok() and not stop.is_set():
            ex.spin_once(timeout_sec=0.2)
    threading.Thread(target=spin, daemon=True).start()

    bridge = ArmBridge(active, cfg['arm_serial_port'], log_dir)
    services = make_arm_services(cfg, log_dir)

    def step(name, ok, detail=''):
        say('%-28s %s %s' % (name, 'OK  ' if ok else 'FAIL', detail))
        return ok

    def q_now():
        j = list(arm.joints)
        return j[-1][1] if j and time.monotonic() - j[-1][0] < 1.0 else None

    def valid_payload():
        if ac.check_detection(arm.base, arm.cam, arm.base_rx or 0, arm.cam_rx or 0):
            return None
        return dict(arm.base)

    fifo = log_dir / CMD_PIPE
    try:
        bridge.start()
        # 27 Nov (user): stay folded at HOME after homing; READY only when the robot has
        # stopped next to the bag (the mission sends READY then).
        if not bring_up(bridge, services, q_now, step, stop, ready=False):
            st.set('FAULT', detail='start-up failed (see log)')
            return 1
        if fifo.exists():
            fifo.unlink()
        os.mkfifo(fifo)
        fd = os.open(str(fifo), os.O_RDWR | os.O_NONBLOCK)   # RDWR: no EOF spin when no writer
        st.set('HOMED', q=q_now())
        buf = b''
        while not stop.is_set():
            ready, _, _ = select.select([fd], [], [], 0.3)
            if not ready:
                continue
            buf += os.read(fd, 4096)
            *lines, buf = buf.split(b'\n')
            for raw in lines:
                cmd = raw.decode('ascii', 'ignore').strip().upper()
                if not cmd:
                    continue
                say('command: ' + cmd)
                state = st.data.get('state')
                if cmd == 'QUIT':
                    return 0
                if cmd == 'STOP':
                    bridge.send('C21STOP')
                    st.set('STOPPED', detail='axes stopped by coordinator', q=q_now())
                elif cmd == 'MEASURE':
                    # 28 Nov: wait up to 3 s for a fresh measured pair (not just the latest
                    # message), then the median of 1 s of converter results (wheel alignment).
                    t0 = time.monotonic()
                    why = fresh_detection(arm, t0, 8.0, stop)     # 29 Nov: 3 -> 8 s (start-up lag)
                    reading = None if why else collect_reading(arm, t0, stop, window=1.0)
                    if reading is None:
                        save_arm_frame(arm, log_dir, '; '.join(why or ['no converter reading']))
                        st.set(state, last='MEASURE', result='fail',
                               detail='; '.join(why or ['no converter reading'])[:200])
                    else:
                        L, R, mid = ac.contacts(reading['base'])
                        # 29 Nov: keep the full reading so the coordinator can shift it by a
                        # blind wheel move and hand it back with PICKUP_SAVED
                        rf = log_dir / MEASURE_FILE
                        rf.write_text(json.dumps(reading))
                        st.set(state, last='MEASURE', result='ok', mid=list(mid), left=list(L), right=list(R),
                               samples=reading['samples'], reading_file=str(rf), q=q_now())
                elif cmd == 'HOME' and state in ('IDLE', 'STOPPED', 'FAULT', 'HOMED'):
                    # 27 Nov: fold back to HOME before the base drives (EMPTY gripper only:
                    # never in HOLDING / LOWERED). The friend's bridge also refuses H when the
                    # gripper is not open.
                    st.set('BUSY', last='HOME')
                    ok = home_arm(bridge, step, stop)
                    if not ok and bridge.state == 'READY':     # homed; only the gripper re-sync refused
                        ok = True
                    st.set('HOMED' if ok else 'FAULT', last='HOME', result='ok' if ok else 'fail', q=q_now())
                elif cmd == 'READY' and state in ('HOMED', 'IDLE'):
                    st.set('BUSY', last='READY')
                    ok = go_ready(bridge, q_now, step, stop)
                    st.set('IDLE' if ok else 'FAULT', last='READY', result='ok' if ok else 'fail',
                           detail='' if ok else 'READY move failed (see arm log)', q=q_now())
                elif cmd in ('PICKUP', 'PICKUP_SAVED') and state == 'IDLE':
                    st.set('BUSY', last='PICKUP')
                    arm.saved_reading = None
                    if cmd == 'PICKUP_SAVED':
                        # 29 Nov: plan from a reading the coordinator prepared (measured from the
                        # look spot, shifted by the blind wheel move): the bag is now too close
                        # for the arm camera to measure from READY.
                        try:
                            arm.saved_reading = json.loads((log_dir / PICKUP_FILE).read_text())
                            problems = []
                        except (OSError, ValueError) as exc:
                            problems = ['no saved reading: %r' % exc]
                    else:
                        problems = fresh_detection(arm, 0.0, 3, stop)   # 27 Nov: 8 -> 3 s, then swing search
                        if problems:
                            problems = scan_a3(bridge, arm, q_now, step, stop)
                    if problems:
                        st.set('IDLE', last='PICKUP', result='no_bag', detail='; '.join(problems), q=q_now())
                        continue
                    try:
                        # 28 Nov (user): restart the bridge if the arm ESP32 feedback went stale
                        ensure_feedback(bridge, q_now, stop, 'before planning')
                    except RuntimeError as exc:
                        st.set('FAULT', last='PICKUP', result='feedback_lost', detail=str(exc)[:300], q=None)
                        continue
                    # 28 Nov (user): plan from the reading the search confirmed (None = live capture)
                    errors = run_plan_fresh(active, log_dir, step, saved=arm.saved_reading)
                    if errors:
                        st.set('IDLE', last='PICKUP', result='plan_failed', detail='; '.join(errors)[:300], q=q_now())
                        continue
                    # 29 Nov: grip check against where the bag REALLY is (true_base), not the
                    # deliberately shifted position the planner was given
                    before = (dict(arm.saved_reading.get('true_base') or arm.saved_reading['base'])
                              if cmd == 'PICKUP_SAVED' else
                              valid_payload() or (dict(arm.base) if arm.base else None))
                    if not pickup_to_hold(bridge, q_now, step, stop):
                        st.set('FAULT', last='PICKUP', result='motion_failed', detail='see arm log', q=q_now())
                        continue
                    seen, t_end = [], time.monotonic() + GRIP_CHECK_WAIT_S
                    t0 = time.monotonic()
                    last_b = last_c = None
                    while time.monotonic() < t_end:
                        # converter (handle positions) AND detector frames (incl. 'no bag')
                        if arm.base and (arm.base_rx or 0) > t0 and arm.base_rx != last_b:
                            last_b = arm.base_rx
                            seen.append(dict(arm.base))
                        if arm.cam and (arm.cam_rx or 0) > t0 and arm.cam_rx != last_c:
                            last_c = arm.cam_rx
                            seen.append(dict(arm.cam))
                        time.sleep(0.1)
                    verdict = grip_check(before, seen)
                    st.set('HOLDING', last='PICKUP', result=verdict, q=q_now(),
                           detail='grip check from %d arm-camera frames' % len(seen))
                elif cmd == 'LOWER' and state == 'HOLDING':
                    ev = send_settled(bridge, 'C21GRIP OK', {'lower_done', 'abort'}, 180, stop)
                    if ev is not None and ev[2] == 'lower_done':
                        st.set('LOWERED', last='LOWER', result='ok', q=q_now())
                    else:
                        st.set('FAULT', last='LOWER', result='fail', detail=ev[4] if ev else 'timeout', q=q_now())
                elif cmd == 'RELEASE' and state == 'LOWERED':
                    ev = send_settled(bridge, 'C21SUPPORTED', {'complete', 'abort'}, 240, stop)
                    if ev is not None and ev[2] == 'complete':
                        st.set('IDLE', last='RELEASE', result='ok', q=q_now())
                    else:
                        st.set('FAULT', last='RELEASE', result='fail', detail=ev[4] if ev else 'timeout', q=q_now())
                elif cmd == 'RECOVER' and state in ('HOLDING', 'STOPPED', 'FAULT', 'IDLE', 'LOWERED', 'HOMED'):
                    # 29 Nov: also from HOMED (server just started with the arm left somewhere)
                    st.set('BUSY', last='RECOVER')
                    ok = recover_to_ready(bridge, step, stop)
                    st.set('IDLE' if ok else 'FAULT', last='RECOVER', result='ok' if ok else 'fail', q=q_now())
                else:
                    st.set(state, last=cmd, result='refused', detail='not allowed in state %s' % state)
        return 1
    except Exception:
        import traceback
        err = traceback.format_exc()
        for line in err.splitlines():
            say('ERROR ' + line)
        st.set('FAULT', detail=err.splitlines()[-1][:200])
        return 1
    finally:
        say('arm server stopping (arm stays where it is; gripper unchanged) ...')
        try:
            if fifo.exists():
                fifo.unlink()
        except OSError:
            pass
        stoppers = [threading.Thread(target=bridge.stop)] + [threading.Thread(target=p.stop) for p in services.values()]
        for t in stoppers:
            t.start()
        for t in stoppers:
            t.join(15)
        if st.data.get('state') not in ('FAULT',):
            st.set('STOPPED', detail='server exited')
        stop.set()
        rclpy.shutdown(context=ctx)


if __name__ == '__main__':
    sys.exit(main())
