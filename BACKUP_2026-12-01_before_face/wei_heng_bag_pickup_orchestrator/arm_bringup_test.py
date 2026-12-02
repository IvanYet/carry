"""Arm-only bring-up test: Wei Heng's arm stack on its own, no navigation, no wheels.

Steps (stops at the first failure, then shuts everything down cleanly):
 1. serial bridge (RUN_CYCLE.sh, V6 mode, single owner)
 2. J3 FAULT -> R once -> H   (still J3 after R -> "physical issue")
    UNHOMED -> H
 3. C21READY if not already at READY with gripper open
 4. arm TF (robot_state_publisher on the REAL joint states), Orbbec camera,
    V2.3 detector, v23 camera->base converter, Step37 offline MoveIt
 5. fresh bag-handle detection check
 6. PLAN_FRESH.sh (planning only)
Never sends C21MOVE. Moves the arm only for R/H/C21READY.

    ros2 run wei_heng_bag_pickup_orchestrator arm_bringup_test
"""
import math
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
from .orchestrator_node import ArmSide, PATH_DEFAULTS
from .processes import ArmBridge, ArmInitError, arm_env, init_arm, make_arm_services

import subprocess


def say(msg):
    print('[arm_test] ' + msg, flush=True)


OPERATOR_HELP = ('type: C21GRIP OK  (lower the bag to the floor)   C21SUPPORTED  (only when the bag rests '
                 'on the floor: open + return READY)   C21STATUS   C21STOP   QUIT')


def pickup_to_hold(bridge, q_now, step, stop):
    """C21MOVE right after a fresh plan, then follow V6 to its lift HOLD. True on HOLD.
    On any failure the axes are stopped (C21STOP) and the gripper is left as it is."""
    q = q_now()
    # READY may be base-turned to face the bag: check A1..A4 + gripper (bridge checks the plan start).
    if not (q and max(abs(q[i] - ac.READY[i]) for i in range(1, 5)) <= ac.READY_TOL and ac.gripper_open(q)):
        return step('7 C21MOVE', False, 'arm left READY after planning: %s' % q)
    mark = bridge.mark()
    bridge.send('C21MOVE')
    stages = [({'c21n_banner'}, 10, '7a C21MOVE accepted (V6, +13mm / left 15mm)'),
              ({'approach_done'}, 150, '7b approach (A0,A2,A4,A3,A1)'),
              ({'align_pass'}, 60, '7c auto alignment -> gripper closing'),
              ({'hold'}, 240, '7d test lift + lift to HOLD (A1 -0.700)')]
    for ok, timeout, name in stages:
        say('waiting: %s ...' % name)
        ev = bridge.wait_for(ok | {'abort', 'move_blocked', 'v7_hold'}, mark, timeout, stop)
        if ev is None or ev[2] not in ok:
            why = ev[4] if ev else ('stopped' if stop.is_set() else 'timeout %ds' % timeout)
            if ev is None or ev[2] != 'abort':
                try:
                    bridge.send('C21STOP')
                except Exception:
                    pass
            step(name, False, why)
            say('ARM STOPPED (axes). Gripper not opened. Check the arm before anything else.')
            return False
        step(name, True, ev[4].replace('[C21C] ', '')[:110])
    q = q_now()
    step('7e hold pose / gripper', bool(q and ac.gripper_closed(q)),
         'joints %s (gripper position is NOT grip force: look at the bag)' % (q and [round(v, 3) for v in q]))
    return True


def pickup(bridge, q_now, step, stop, log_dir):
    """Step 7: pickup_to_hold, then wait for the operator. Never lowers or releases on its
    own (C21GRIP OK / C21SUPPORTED are typed or written to the command pipe)."""
    import os
    import select
    if not pickup_to_hold(bridge, q_now, step, stop):
        return 1
    # Operator phase: bridge stays alive so its cycle state (needed to lower/release) is kept.
    fifo = log_dir / 'arm_cmd'
    try:
        if fifo.exists():
            fifo.unlink()
        os.mkfifo(fifo)
    except OSError:
        fifo = None
    say('HOLDING THE BAG. ' + OPERATOR_HELP)
    if fifo:
        say('(commands can also be written to %s)' % fifo)
    # 28 Nov: O_RDWR keeps our own writer end open, so the pipe never reports end-of-file
    # between two `echo CMD > arm_cmd` writers. With O_RDONLY the second command crashed the
    # test (BlockingIOError) after C21GRIP OK, and C21SUPPORTED was never sent.
    fifo_fd = os.open(str(fifo), os.O_RDWR | os.O_NONBLOCK) if fifo else None
    seen = bridge.mark()
    buf = b''
    try:
        while not stop.is_set():
            for e in [e for e in list(bridge.events) if e[0] > seen]:
                seen = e[0]
                say('arm: ' + e[4].replace('[C21C] ', ''))
                if e[2] == 'complete':
                    step('8 lower + release + READY', True, e[4][:100])
                    return 0
            srcs = [fifo_fd] if fifo_fd is not None else []
            if sys.stdin.isatty():
                srcs.append(sys.stdin.fileno())
            ready, _, _ = select.select(srcs, [], [], 0.3)
            lines = []
            for fd in ready:
                try:
                    chunk = os.read(fd, 4096)
                except (BlockingIOError, InterruptedError):
                    continue
                if fd == fifo_fd:
                    buf += chunk
                    *done, buf = buf.split(b'\n')
                    lines += done
                else:
                    lines.append(chunk)
            for raw in lines:
                cmd = raw.decode('ascii', 'ignore').strip().upper()
                if not cmd:
                    continue
                if cmd == 'QUIT':
                    say('QUIT: stopping programs. If the bag is still held, the arm holds where it is.')
                    return 0
                try:
                    bridge.send(cmd, operator=True)
                    say('sent: ' + cmd)
                except Exception as exc:
                    say('refused: %s (%s)' % (cmd, exc))
        return 1
    finally:
        if fifo_fd is not None:
            os.close(fifo_fd)
        if fifo:
            try:
                fifo.unlink()
            except OSError:
                pass


ARRIVE_CLOSE_ENOUGH = 0.02   # rad: accepted when the bridge stops a manual move just short
# 28 Nov (user: loosen whenever necessary): the base (A0, low 3.75 gear ratio) ends 0.016-0.027
# rad off (0.8238 for 0.851 while facing the bag) -> 0.035 for A0, the rest keep 0.02.
ARRIVE_CLOSE_ENOUGH_A0 = 0.035


def close_enough(j, q, target):
    return q is not None and abs(q[j] - target) <= (ARRIVE_CLOSE_ENOUGH_A0 if j == 0 else ARRIVE_CLOSE_ENOUGH)
RETURN_ORDER = (1, 3, 4, 2, 0)   # friend's post-release return order (A1 up first)

# A3 (elbow) scan: tilts the arm camera from straight down (READY -1.50, sees ~0.49 m)
# up to look farther (-0.90 sees ~1.0 m). Firmware A3 limits: -1.54 .. +1.26.
SCAN_A3_STEP = 0.08
SCAN_A3_MAX = -0.90
FIRMWARE_A3 = (-1.54, 1.26)
REACH_MAX_M = 0.68   # successful grasps so far: 0.59-0.66 m from the arm base


MEASURED = 'BOTH_CONTACTS_MEASURED'


def _cam_history(arm):
    """[(rx_monotonic, detector dict), ...] oldest first. Falls back to the latest message
    only when the listener has no history (older fakes)."""
    hist = getattr(arm, 'cam_hist', None)
    if hist is not None:
        return list(hist)
    return [(arm.cam_rx or 0, arm.cam)] if arm.cam else []


def cam_hits(arm, since, window=None):
    """28 Nov: detector frames received after `since` (and within the last `window` s) that
    measured BOTH handle contacts with enough confidence. Uses the history, not just the
    latest message: the detector flickers between NO_BAG_RGB and measured frames."""
    lo = since if window is None else max(since, time.monotonic() - window)
    return [(t, c) for t, c in _cam_history(arm)
            if t > lo and c.get('status') == MEASURED
            and float(c.get('auto_rim_confidence') or 0) >= ac.MIN_CONFIDENCE]


def q_at(arm, t, max_gap=0.3):
    """Joint angles recorded closest to monotonic time `t` (None if no sample within max_gap)."""
    best = None
    for tj, q in list(getattr(arm, 'joints', ()) or ()):
        if best is None or abs(tj - t) < abs(best[0] - t):
            best = (tj, q)
    return list(best[1]) if best and abs(best[0] - t) <= max_gap else None


def fresh_detection(arm, since, timeout, stop):
    """Wait for a valid converter+detector pair received after `since` (monotonic).
    Returns [] when found, else the last list of problems.
    28 Nov: the detector side is the newest MEASURED frame after `since`, not only the very
    latest message (which is often a NO_BAG_RGB flicker between two good frames)."""
    deadline = time.monotonic() + timeout
    problems = ['no data']
    while time.monotonic() < deadline and not stop.is_set():
        hits = cam_hits(arm, since)
        if hits:
            cam, cam_rx = hits[-1][1], hits[-1][0]
        else:
            cam, cam_rx = arm.cam, arm.cam_rx or 0
        if (arm.base_rx or 0) > since and cam_rx > since:
            problems = ac.check_detection(arm.base, cam, arm.base_rx, cam_rx)
            if not problems:
                return []
        else:
            problems = ['no detection since the arm stopped']
        time.sleep(0.1)
    return problems


class StaleFeedback(RuntimeError):
    """The arm ESP32 stopped sending joint frames (bridge: 'stale or invalid J2 feedback')."""


STALE_WORDS = ('stale', 'No valid J frames')
HEAL_FEEDBACK_S = 20.0


def is_stale_event(ev):
    return ev is not None and any(w in (ev[4] or '') for w in STALE_WORDS)


def bridge_alive(bridge):
    return getattr(bridge, 'alive', lambda: True)()


def heal_bridge(bridge, q_now, stop, why=''):
    """28 Nov (user): the arm ESP32's joint feedback sometimes goes stale (no J frames for
    >1 s; the bridge aborts the move). Restarting the serial bridge brings it back. The board
    itself stays homed (re-opening the port does not reset it: homing survived every bridge
    restart on 28 Nov). Only used while the gripper is EMPTY (search / before planning) -
    never inside the friend's pickup cycle, whose state lives in the bridge."""
    say('arm feedback stale%s: restarting the serial bridge' % (' (%s)' % why if why else ''))
    try:
        bridge.send('X')
    except Exception:
        pass
    bridge.stop()
    time.sleep(1.5)
    bridge.state = None
    bridge.start()
    deadline = time.monotonic() + HEAL_FEEDBACK_S
    while q_now() is None and time.monotonic() < deadline and not stop.is_set():
        time.sleep(0.1)
    if q_now() is None:
        raise RuntimeError('arm feedback still missing after restarting the bridge '
                           '(check power / USB of the arm ESP32)')
    if bridge.state in ('UNHOMED', 'FAULT'):
        raise RuntimeError('arm board is %s after the bridge restart: needs homing' % bridge.state)
    time.sleep(2.0)
    try:
        bridge.send('?')          # absorbs a garbled first command after (re)connecting
    except Exception:
        pass
    time.sleep(1.0)
    say('bridge restarted: arm feedback is back (state %s)' % bridge.state)


def ensure_feedback(bridge, q_now, stop, why=''):
    """Restart the bridge if it died or the joint feedback is stale."""
    if not bridge_alive(bridge) or q_now() is None:
        heal_bridge(bridge, q_now, stop, why or 'no joint feedback')


def move_axis(bridge, q_now, j, target, stop, timeout=75):
    """move_axis_once; on stale joint feedback restart the bridge and try the move once more."""
    ensure_feedback(bridge, q_now, stop, 'before A%d move' % j)
    try:
        return move_axis_once(bridge, q_now, j, target, stop, timeout)
    except StaleFeedback as exc:
        heal_bridge(bridge, q_now, stop, str(exc))
        return move_axis_once(bridge, q_now, j, target, stop, timeout)


def move_axis_once(bridge, q_now, j, target, stop, timeout=75):
    """One guarded manual A move through the friend's bridge. Waits for the BRIDGE to say the
    move is over ('A<j> reached ... stationary confirmation complete', 'A already at desired
    target', or 'MANUAL A ABORT'), so the next command is never refused as 'manual movement
    still in progress' (26 Nov 00:19)."""
    for _ in range(15):
        time.sleep(1.0)
        mark = bridge.mark()
        bridge.send('A %d %.4f' % (j, target), recovery=True)
        ev = bridge.wait_for({'manual_blocked', 'manual_noop', 'manual_reached', 'manual_abort'}, mark, 1.5, stop)
        if ev is None or ev[2] != 'manual_blocked':
            break
        if 'stationary' not in ev[4] and 'not yet complete' not in ev[4]:
            raise RuntimeError(ev[4])
    else:
        raise RuntimeError('arm never became stationary for A%d' % j)
    if ev is None or ev[2] not in ('manual_noop', 'manual_reached', 'manual_abort'):
        ev = bridge.wait_for({'manual_noop', 'manual_reached', 'manual_abort'}, mark, timeout, stop)
    if ev is None:
        if not bridge_alive(bridge) or q_now() is None:
            raise StaleFeedback('A%d: bridge / joint feedback lost during the move' % j)
        raise RuntimeError('A%d: no completion from the bridge within %d s' % (j, timeout))
    time.sleep(0.3)
    q = q_now()
    if ev[2] in ('manual_noop', 'manual_reached'):
        return q
    if is_stale_event(ev) or q is None:
        raise StaleFeedback('A%d: %s' % (j, ev[4]))
    # The base (A0, low 3.75 gear ratio) can settle ~0.015 rad short; the bridge then aborts
    # for 'no encoder progress' (26 Nov 00:14). Close enough for searching / facing.
    if close_enough(j, q, target):
        say('A%d stopped %.3f rad off %.3f: close enough' % (j, target - q[j], target))
        return q
    raise RuntimeError('A%d stopped at %s, target %.3f: %s' % (j, q and round(q[j], 4), target, ev[4]))


SCAN_A0_OFFSETS = (0.0, 0.25, -0.25, 0.50, -0.50, 0.75, -0.75)   # rad from READY A0 1.06
SCAN_A3_LEVELS = (-1.50, -1.38, -1.26, -1.14)                      # ~0.49 .. 0.85 m out
FIRMWARE_A0 = (0.02, 2.65)


SWING_A0 = (1.78, 0.34)                 # base search range: READY 1.06 +- 0.72
SWING_A3_LEVELS = (-1.50, -1.38, -1.26, -1.14)  # near .. far, 0.12 rad per level
SWING_A4 = (0.10, -0.50)                # small wrist wiggle around READY -0.20 (+-0.3)
STEP_A0 = 0.12                          # 27 Nov (user): SMALL moves each time (~7 deg), not big swings


SEARCH_A0_STEPS = 3                     # base columns each side of READY (x STEP_A0 = +-0.36 rad)
SEARCH_A4 = (0.10, -0.20, -0.50)        # wrist angles tried at every (A0, A3): READY -0.20 +- 0.3


def search_plan():
    """28 Nov (user): move the BASE (A0) one small step, try ALL combinations of A3 (reach)
    and A4 (wrist) there, and only then step the base again.
      base columns: READY, +0.12, +0.24, +0.36, then -0.12, -0.24, -0.36
      per column  : snake over A3 levels x A4 angles, so each move is one small step
    Every entry is ONE move (joint, target)."""
    cols = ([round(ac.READY[0] + k * STEP_A0, 4) for k in range(0, SEARCH_A0_STEPS + 1)]
            + [round(ac.READY[0] - k * STEP_A0, 4) for k in range(1, SEARCH_A0_STEPS + 1)])
    plan, a3_up, a4_fwd = [], True, True
    q3, q4 = ac.READY[3], ac.READY[4]
    for i, a0 in enumerate(cols):
        if i:
            plan.append((0, a0))
        levels = SWING_A3_LEVELS if a3_up else SWING_A3_LEVELS[::-1]
        for a3 in levels:
            if abs(a3 - q3) > 1e-6:
                plan.append((3, a3))
                q3 = a3
            wrist = SEARCH_A4 if a4_fwd else SEARCH_A4[::-1]
            for a4 in wrist:
                if abs(a4 - q4) > 1e-6:
                    plan.append((4, a4))
                    q4 = a4
            a4_fwd = not a4_fwd
        a3_up = not a3_up
    return plan


def bag_in_view(arm, since):
    """Fast 'is there a bag in the arm camera?' check usable WHILE moving: any detector status
    other than NO_BAG_RGB received after `since` (monotonic)."""
    c = arm.cam
    return bool(c) and (arm.cam_rx or 0) > since and c.get('status') not in (None, 'NO_BAG_RGB')


ROLL_ALIGN_STEPS = (0.30, -0.30, 0.60, -0.60)   # wrist roll tries around where the bag was glimpsed


def roll_align(bridge, arm, q_now, stop):
    """27 Nov (user): the bag can be IN VIEW but not measurable because the camera does not
    look at it square-on (handles not side by side). Roll the wrist (A4) in small steps until
    both handle contacts are measured. Returns True when measured (arm left there)."""
    q = q_now()
    if q is None:
        return False
    start = q[4]
    for d in ROLL_ALIGN_STEPS:
        t = start + d
        if not -1.50 <= t <= 3.10:
            continue
        move_axis(bridge, q_now, 4, t, stop)
        time.sleep(0.3)
        if not fresh_detection(arm, time.monotonic(), 1.2, stop):
            say('  bag measured after rolling the wrist A4 %+.2f -> %.2f' % (d, t))
            return True
        if stop.is_set():
            return False
    move_axis(bridge, q_now, 4, start, stop)
    return False


SWING_IGNORE_S = 0.3     # frames right after a move command still show the old view
CONFIRM_S = 1.5          # still look after stopping on a sighting (converter now ~20 Hz)
END_LOOK_S = 1.0         # still look at the end of every move (was 0.5 s)
MAX_SIGHTING_TRIES = 2   # failed confirmations per move before it just finishes the move
BACK_MIN_RAD = 0.01      # only go back when the arm really passed the good pose


def _confirm_or_go_back(bridge, arm, q_now, j, best, stop, look):
    """Arm is still. Confirm here; if not measured and the detector DID measure the bag at an
    earlier pose `best` of this move, go back to exactly that joint angle and look again.
    True when confirmed (arm left there)."""
    if not fresh_detection(arm, time.monotonic(), look, stop):
        return True
    q = q_now()
    if best is not None and q is not None and abs(q[j] - best[j]) > BACK_MIN_RAD:
        say('  going back A%d %.3f -> %.3f where the bag was measured' % (j, q[j], best[j]))
        move_axis(bridge, q_now, j, best[j], stop)
        time.sleep(0.4)
        if not fresh_detection(arm, time.monotonic(), CONFIRM_S, stop):
            return True
    return False


def swing_axis(bridge, arm, q_now, j, target, stop, timeout=75):
    """27 Nov (user): move ONE joint continuously while the detector keeps looking.
    28 Nov (user: good views were missed, and once passed they are hard to find again):
      * stop (X) on the FIRST measured detector frame while moving (or a glimpse of a bag);
      * remember the joint angles of every measured frame (`best`);
      * after stopping, confirm still; if the arm coasted past the good view, go BACK to
        `best` before trying the wrist roll;
      * also look while the arm stands still between moves and for 1 s at the end of a move.
    Returns True if the bag was confirmed (arm stopped there), False if the move reached
    `target` without a confirmed bag."""
    best = None
    tries = 0
    ignore_before = 0.0
    while not stop.is_set():
        ensure_feedback(bridge, q_now, stop, 'before swinging A%d' % j)
        t_cmd = time.monotonic()
        for _ in range(15):
            mark = bridge.mark()
            bridge.send('A %d %.4f' % (j, target), recovery=True)
            ev = bridge.wait_for({'manual_blocked', 'manual_noop', 'manual_reached', 'manual_abort'}, mark, 1.0, stop)
            if ev is None or ev[2] != 'manual_blocked':
                break
            if 'stationary' not in ev[4] and 'not yet complete' not in ev[4]:
                raise RuntimeError(ev[4])
            # Refused: the arm is standing still waiting for the bridge's quiet window.
            # 28 Nov: that pause is a free still look (16:00:32 had 1.7 s of measurements here).
            if tries < MAX_SIGHTING_TRIES and cam_hits(arm, max(t_cmd, ignore_before)):
                if not fresh_detection(arm, t_cmd, CONFIRM_S, stop):
                    say('  bag measured while the arm was still before A%d moved' % j)
                    return True
                tries += 1
            time.sleep(0.7)
        else:
            raise RuntimeError('arm never became stationary for A%d' % j)
        if ev is not None and ev[2] == 'manual_noop':
            return _confirm_or_go_back(bridge, arm, q_now, j, best, stop, END_LOOK_S)
        end = time.monotonic() + timeout
        while time.monotonic() < end and not stop.is_set():
            since = max(t_cmd + SWING_IGNORE_S, ignore_before)
            hits = cam_hits(arm, since)
            if hits:
                q_hit = q_at(arm, hits[-1][0])
                if q_hit is not None:
                    best = q_hit                            # newest pose that measured the bag
            if ev is None and not bridge_alive(bridge):
                ev = (0, 0, 'manual_abort', None, 'stale: arm bridge exited')
            if ev is not None and ev[2] in ('manual_reached', 'manual_abort'):
                q = q_now()
                if ev[2] == 'manual_abort' and (is_stale_event(ev) or q is None):
                    # 28 Nov (user): ESP32 joint feedback went stale -> restart the bridge,
                    # then search on from wherever the arm stopped.
                    heal_bridge(bridge, q_now, stop, 'A%d move: %s' % (j, ev[4]))
                    q = q_now()
                    say('  A%d continues the search from %.3f after the bridge restart' % (j, q[j]))
                elif ev[2] == 'manual_abort' and not close_enough(j, q, target):
                    # 28 Nov live: the base (A0) stalls short on SMALL steps ('no encoder
                    # progress', stopped at 1.208 for 1.18) and the whole search ended at once.
                    # For a search step that is harmless: look from here, then go on.
                    if 'no encoder progress' in ev[4] or 'timeout' in ev[4]:
                        say('  A%d stopped at %s short of %.3f: searching from here'
                            % (j, q and round(q[j], 3), target))
                    else:
                        raise RuntimeError('A%d swing aborted at %s: %s' % (j, q and round(q[j], 3), ev[4]))
                # end of the move: still look (1 s), else back to where it was measured
                time.sleep(0.3)
                if tries >= MAX_SIGHTING_TRIES:
                    return not fresh_detection(arm, time.monotonic(), END_LOOK_S, stop)
                return _confirm_or_go_back(bridge, arm, q_now, j, best, stop, END_LOOK_S)
            if tries < MAX_SIGHTING_TRIES and (hits or bag_in_view(arm, since)):
                bridge.send('X')                           # stop the axis right here
                bridge.wait_for({'manual_abort', 'manual_reached'}, bridge.mark(), 1.5, stop)
                time.sleep(0.4)
                if _confirm_or_go_back(bridge, arm, q_now, j, best, stop, CONFIRM_S):
                    say('  bag measured while moving A%d: stopped at %.3f' % (j, (q_now() or [0] * 6)[j]))
                    return True
                if roll_align(bridge, arm, q_now, stop):
                    return True
                tries += 1
                ignore_before = time.monotonic()           # only NEW frames may stop it again
                say('  sighting while moving A%d not confirmed (%d/%d): continuing'
                    % (j, tries, MAX_SIGHTING_TRIES))
                break                                      # re-issue the same move
            ev = bridge.wait_for({'manual_reached', 'manual_abort'}, mark, 0.1, stop)
        else:
            if stop.is_set():
                return False
            raise RuntimeError('A%d: no completion from the bridge within %d s' % (j, timeout))
    return False


READING_WINDOW_S = 1.0


def _good_base(b):
    try:
        return (b.get('status') == MEASURED and b.get('frame') == 'base_link'
                and b.get('left_method') == 'DIRECT_MEASUREMENT'
                and b.get('right_method') == 'DIRECT_MEASUREMENT'
                and float(b.get('rim_confidence') or 0) >= ac.MIN_CONFIDENCE
                and float(b.get('rgb_cloud_delta_ms', 1000)) <= ac.MAX_RGB_DEPTH_DELTA_MS
                and float(b.get('separation_m', 0)) > 0)
    except (TypeError, ValueError):
        return False


def collect_reading(arm, since, stop, window=READING_WINDOW_S):
    """28 Nov (user): once the bag is confirmed, keep THAT reading for planning.
    Gathers the converter results for `window` s with the arm still at the confirmed pose and
    takes the median handle positions (base_link = fixed arm base frame, so the reading stays
    valid when the arm moves afterwards). Returns {'base','camera','saved_unix','samples'}
    or None when nothing usable arrived."""
    import statistics
    end = time.monotonic() + window
    while time.monotonic() < end and not stop.is_set():
        time.sleep(0.05)
    hist = list(getattr(arm, 'base_hist', ()) or ())
    good = [b for t, b in hist if t > since and _good_base(b)]
    if not good and arm.base is not None and _good_base(arm.base):
        good = [arm.base]
    hits = cam_hits(arm, since - 2.0)
    cam = hits[-1][1] if hits else (arm.cam if arm.cam and arm.cam.get('status') == MEASURED else None)
    if not good or cam is None:
        return None
    base = dict(good[-1])
    for key in ('left_base_xyz_m', 'right_base_xyz_m'):
        base[key] = [statistics.median(float(b[key][i]) for b in good) for i in range(3)]
    base['separation_m'] = round(math.dist(base['left_base_xyz_m'], base['right_base_xyz_m']), 5)
    base['rim_confidence'] = statistics.median(float(b['rim_confidence']) for b in good)
    return {'base': base, 'camera': dict(cam), 'saved_unix': time.time(), 'samples': len(good)}


def scan_a3(bridge, arm, q_now, step, stop):
    """Search for the bag by SWINGING joints with the detector running (27 Nov, user: faster,
    and the wrist A4 swings too because the robot can arrive slanted to the bag):
      wrist A4 swing at READY -> base A0 swing right/left -> A3 one step farther -> A0 back
      -> wrist swing -> ... (3 A3 levels). Stops the moment the bag is seen and confirmed.
    Then: wrist back to READY, turn the base to face the bag, re-measure at READY tilt."""
    import math
    found = None
    say('%s: SWING search with A4 (wrist), A0 (left/right) and A3 (near/far)' % (
        '--force-scan' if '--force-scan' in sys.argv else 'bag not seen from READY'))
    try:
        plan = search_plan()
        for j, target in plan:
            if stop.is_set():
                return ['stopped']
            if j == 0 and not FIRMWARE_A0[0] + .025 <= target <= FIRMWARE_A0[1] - .025:
                continue
            if j == 3 and not FIRMWARE_A3[0] + .02 <= target <= FIRMWARE_A3[1] - .02:
                continue
            say('  swing A%d -> %.2f' % (j, target))
            if swing_axis(bridge, arm, q_now, j, target, stop):
                q = q_now()
                found = (q[0], q[3], dict(arm.base))
                break
        if found is None:
            move_axis(bridge, q_now, 4, ac.READY[4], stop)
            move_axis(bridge, q_now, 3, ac.READY[3], stop)
            move_axis(bridge, q_now, 0, ac.READY[0], stop)
            return ['bag not found: swung A4 %.2f..%.2f, A0 %.2f..%.2f, A3 %.2f..%.2f'
                    % (SWING_A4[1], SWING_A4[0], SWING_A0[1], SWING_A0[0], SWING_A3_LEVELS[0], SWING_A3_LEVELS[-1])]
        a0_found, a3_found, base = found
        # 28 Nov (user): "once both contacts are measured, plan the pickup from that reading".
        # Keep the reading taken right here (arm still at the confirmed pose); no facing turn
        # and no re-measure (the big A0 facing turns overshot / lost the feedback twice).
        reading = collect_reading(arm, time.monotonic(), stop)
        arm.saved_reading = reading
        L, R, mid = ac.contacts(reading['base'] if reading else base)
        dist = math.hypot(mid[0], mid[1])
        dphi = math.atan2(mid[1], mid[0]) - math.atan2(ac.REFERENCE_MID[1], ac.REFERENCE_MID[0])
        step('5a search found bag', True, 'at A0 %.2f A3 %.2f: %.2f m from arm base, %.1f deg from straight ahead'
             % (a0_found, a3_found, dist, math.degrees(dphi)))
        if reading is None:
            return ['bag confirmed but no converter reading could be saved for planning']
        # The planner starts from the READY tilt (A1..A4); A0 may stay turned (friend's
        # BASE_FACE plans in the straight-ahead frame). The saved base_link reading is unaffected.
        q = q_now()
        if q is not None and abs(q[4] - ac.READY[4]) > 0.02:
            move_axis(bridge, q_now, 4, ac.READY[4], stop)
        q = q_now()
        if q is not None and abs(q[3] - ac.READY[3]) > 0.02:
            move_axis(bridge, q_now, 3, ac.READY[3], stop)
        step('5b reading saved for planning', True, '%d converter samples; arm back to READY tilt, A0 stays %.3f'
             % (reading['samples'], (q_now() or [a0_found])[0]))
        if dist > REACH_MAX_M:
            say('  note: bag %.2f m from the arm base; grasps so far worked at 0.59-%.2f m'
                % (dist, REACH_MAX_M))
        return []
    except RuntimeError as exc:
        try:
            bridge.send('C21STOP')
        except Exception:
            pass
        return ['search stopped: %s' % exc]


def home_arm(bridge, step, stop):
    """Send H (homing) through the friend's bridge. It homes all joints, then its own
    AUTO GSYNC opens the (empty) gripper. J3 -> R once first (user rule). The bridge
    itself refuses H while a cycle runs or when the gripper is not open at J2."""
    deadline = time.monotonic() + 20
    while bridge.state is None and time.monotonic() < deadline and not stop.is_set():
        time.sleep(0.1)
    if bridge.state is None:
        return step('H home', False, 'no arm feedback')
    if bridge.state == 'FAULT':
        mark = bridge.mark()
        bridge.send('R')
        ev = bridge.wait_for({'state'}, mark, 8.0, stop)
        if ev is None or ev[3] == 'FAULT':
            return step('H home', False, 'still J3 FAULT after one R: physical issue, inspect the arm')
    time.sleep(1.5)   # bridge needs a stationary window before H
    mark = bridge.mark()
    bridge.send('H')
    ev = bridge.wait_for({'home_done', 'home_failed', 'abort'}, mark, 180, stop)
    if ev is None:
        return step('H home', False, 'homing did not finish in 180 s')
    if ev[2] != 'home_done':
        return step('H home', False, ev[4])
    return step('H home', True, ev[4].replace('[C21C] ', '')[:100])


def recover_to_ready(bridge, step, stop):
    """After a failed pickup: end the cycle, open the EMPTY gripper where it is, then move
    joint by joint to READY in the friend's return order. Every command is re-checked by
    his bridge (firmware limits, A1/A3 incident guard, stationary feedback)."""
    samples = []

    def on_line(line):
        f = line.replace('[J] ', '').split()
        if len(f) == 8 and f[0] == 'J':
            try:
                samples.append((time.monotonic(), int(f[1]), [float(x) for x in f[2:]]))
                del samples[:-50]
            except ValueError:
                pass
    bridge.proc.add_listener(on_line)

    def q_wait(cond, timeout, what):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not stop.is_set():
            if samples and time.monotonic() - samples[-1][0] < 1.0 and cond(samples[-1][2]):
                return samples[-1][2]
            time.sleep(0.1)
        raise RuntimeError('timeout waiting for ' + what)

    try:
        q = q_wait(lambda q: True, 10, 'arm feedback')
        if samples[-1][1] != 2:
            raise RuntimeError('arm not in J2 (state %d); not moving' % samples[-1][1])
        if ac.at_ready(q, 0.012) and ac.gripper_open(q):
            return step('R ready', True, 'already at READY, gripper open')
        bridge.send('C21STOP')
        time.sleep(1.5)
        # 28 Nov: ALWAYS sync. A new bridge locks manual A moves ('post-home gripper sync not
        # yet complete') until C21SYNCOPEN succeeds; with the gripper already open it completes
        # without moving. Second try if the first reports failure (e.g. gripper still opening).
        for sync_try in (1, 2):
            mark = bridge.mark()
            bridge.send('C21SYNCOPEN', recovery=True)
            ev = bridge.wait_for({'home_done', 'home_failed', 'manual_blocked'}, mark, 40, stop)
            if ev is not None and ev[2] == 'home_done':
                break
            time.sleep(2.0)
        if True:
            if ev is None or ev[2] != 'home_done':
                # The bridge's X does not stop the gripper servo: it often finishes opening
                # anyway (27 Nov 00:34). Carry on if it reads open a moment later.
                try:
                    q = q_wait(ac.gripper_open, 6, 'gripper open')
                    say('gripper sync reported failure but the gripper reads open: continuing')
                except RuntimeError:
                    raise RuntimeError('gripper open failed: %s' % (ev[4] if ev else 'timeout'))
            q = q_wait(ac.gripper_open, 10, 'gripper open')
            step('R1 open empty gripper', True, 'gripper %.3f' % q[5])
        for j in RETURN_ORDER:
            target = ac.READY[j]
            if abs(q[j] - target) <= 0.008:
                continue
            for attempt in range(15):   # big wrist turns take seconds to settle
                time.sleep(1.0)   # bridge needs a stationary window before each A
                mark = bridge.mark()
                bridge.send('A %d %.4f' % (j, target), recovery=True)
                ev = bridge.wait_for({'manual_blocked'}, mark, 1.5, stop)
                if ev is None:
                    break
                if 'stationary' not in ev[4] and 'not yet complete' not in ev[4]:
                    raise RuntimeError(ev[4])
            else:
                raise RuntimeError('arm never became stationary for A%d' % j)
            # 28 Nov: the base (A0) overshoots ~0.016 rad (1.0767 for 1.060); same 0.020 as
            # the friend's READY gate now accepts. Other joints keep 0.012.
            tol = READY_A0_LOOSE if j == 0 else 0.012   # 28 Nov: A0 slack ~0.05-0.07
            q = q_wait(lambda q, j=j, t=target, tol=tol: abs(q[j] - t) <= tol, 45, 'A%d to %.3f' % (j, target))
            step('R2 A%d -> %.3f' % (j, target), True, 'now %.3f' % q[j])
        q = q_wait(lambda q: ready_tilt_ok(q), 10, 'READY pose')
        return step('R ready', True, ' '.join('%.3f' % v for v in q))
    except RuntimeError as exc:
        try:
            bridge.send('C21STOP')
        except Exception:
            pass
        return step('R recovery', False, str(exc))


def bring_up(bridge, services, q_now, step, stop, ready=True):
    """Steps 2-4: J3 -> R once -> H, gripper sync, READY, then start the 5 arm programs.
    True when the arm is at READY with the gripper open and all programs started.
    ready=False (27 Nov, user): stay folded at HOME after homing; go_ready() is called later,
    only once the base has stopped next to the bag."""
    # 2 fault reset + homing
    try:
        init_arm(bridge, log=say, abort=stop)
    except ArmInitError as exc:
        step('2 fault reset / homing', False, str(exc))
        return False
    step('2 fault reset / homing', True, 'firmware state READY (homed)')

    # 3 READY pose (or stay at HOME)
    if not ready:
        if not sync_gripper(bridge, q_now, step, stop):
            return False
        step('3 READY pose', True, 'SKIPPED: arm stays at HOME until the robot reaches the bag')
    elif not go_ready(bridge, q_now, step, stop):
        return False

    # 4 programs
    for p in services.values():
        p.start()
    say('waiting 20 s for camera / detector / converter / MoveIt to come up ...')
    for _ in range(200):
        if stop.is_set():
            return False
        time.sleep(0.1)
    all_up = True
    for name, p in services.items():
        alive = p.alive()
        all_up &= alive
        step('4 ' + name, alive, '' if alive else 'exited: ' + ' | '.join(p.tail(3)))

    return True


def sync_gripper(bridge, q_now, step, stop):
    """Make sure the post-homing gripper sync is done (READY moves are locked without it).
    With the gripper already open, C21SYNCOPEN completes without moving anything."""
    deadline = time.monotonic() + 5
    while q_now() is None and time.monotonic() < deadline and not stop.is_set():
        time.sleep(0.1)
    q = q_now()
    if q is None:
        step('3 gripper sync', False, 'no /arm_pose_preview/joint_states on domain 0')
        return False
    time.sleep(1.5)
    mark = bridge.mark()
    bridge.send('C21SYNCOPEN', recovery=True)
    ev = bridge.wait_for({'home_done', 'home_failed', 'manual_blocked'}, mark, 40, stop)
    if ev is None or ev[2] != 'home_done':
        # same tolerance as recover_to_ready: the sync may be refused for a tiny settle while
        # the servo has in fact opened -> accept if the gripper reads open within 6 s
        end = time.monotonic() + 6
        while time.monotonic() < end and not stop.is_set():
            q = q_now()
            if q is not None and ac.gripper_open(q):
                step('3 gripper sync', True, 'sync check refused (%s) but gripper reads OPEN'
                     % ((ev[4] if ev else 'timeout')[:60]))
                return True
            time.sleep(0.2)
        step('3 gripper sync', False, ev[4] if ev else 'C21SYNCOPEN timeout')
        return False
    step('3 gripper sync', True, ev[4].replace('[C21C] ', '')[:90])
    return True


def go_ready(bridge, q_now, step, stop):
    """-> READY with the gripper open (friend's C21SYNCOPEN + C21READY)."""
    deadline = time.monotonic() + 5
    while q_now() is None and time.monotonic() < deadline and not stop.is_set():
        time.sleep(0.1)
    q = q_now()
    if q is None:
        step('3 READY pose', False, 'no /arm_pose_preview/joint_states on domain 0')
        return False
    if not ((ac.at_ready(q) and ac.gripper_open(q)) or ready_tilt_ok(q)):
        # A homed arm whose gripper sync was not completed by THIS bridge (homed under
        # another bridge, or AUTO GSYNC refused after a tiny post-homing drift) has READY
        # moves locked. The friend's C21SYNCOPEN re-runs that sync; with the gripper
        # already open it completes without moving anything.
        time.sleep(1.5)
        mark = bridge.mark()
        bridge.send('C21SYNCOPEN', recovery=True)
        ev = bridge.wait_for({'home_done', 'home_failed', 'manual_blocked'}, mark, 40, stop)
        if ev is None or ev[2] != 'home_done':
            step('3 gripper sync', False, ev[4] if ev else 'C21SYNCOPEN timeout')
            return False
        step('3 gripper sync', True, ev[4].replace('[C21C] ', '')[:90])
        # 28 Nov: the base (A0) sometimes stalls on the way ('RETURN ABORTED: A0 no encoder
        # progress', 1.010 for 1.060). Retry C21READY (the friend's READY skips joints that
        # already arrived); restart the bridge first if the feedback went stale.
        ev = None
        for attempt in range(1, READY_ATTEMPTS + 1):
            ensure_feedback(bridge, q_now, stop, 'before C21READY')
            time.sleep(1.0)
            mark = bridge.mark()
            bridge.send('C21READY')
            ev = bridge.wait_for({'ready_done', 'ready_blocked', 'ready_aborted', 'abort'}, mark, 120, stop)
            if ev is not None and ev[2] == 'ready_done':
                break
            q = q_now()
            if ready_tilt_ok(q):
                break                       # only A0 is off: accepted below
            say('READY attempt %d/%d did not finish: %s' % (attempt, READY_ATTEMPTS,
                                                            ev[4] if ev else 'timeout'))
            if ev is None or ev[2] in ('ready_blocked', 'abort') or stop.is_set():
                break
        time.sleep(1.0)
        q = q_now()
        if not ((ev is not None and ev[2] == 'ready_done') or ready_tilt_ok(q)):
            step('3 READY pose', False, ev[4] if ev else 'C21READY timeout')
            return False
    if not (q and (ac.at_ready(q) or ready_tilt_ok(q)) and ac.gripper_open(q)):
        step('3 READY pose', False, 'joints %s' % q)
        return False
    note = '' if ac.at_ready(q) else ' (A0 %.3f off READY: accepted, the search/planner turn the base anyway)' % (q[0] - ac.READY[0])
    step('3 READY pose', True, ' '.join('%.3f' % v for v in q) + note)
    return True


READY_ATTEMPTS = 3
READY_A0_LOOSE = 0.10   # 28 Nov (user: loosen whenever necessary): A0 near READY is good enough


def ready_tilt_ok(q):
    """A1..A4 at READY (the friend's capture needs those within 0.03), gripper open, and A0
    within READY_A0_LOOSE: the search moves A0 anyway and the planner handles a turned base."""
    return (q is not None and abs(q[0] - ac.READY[0]) <= READY_A0_LOOSE
            and max(abs(q[i] - ac.READY[i]) for i in range(1, 5)) <= 0.03 and ac.gripper_open(q))


def run_plan_fresh(active, log_dir, step, saved=None):
    """Step 6: the friend's PLAN_FRESH.sh (planning only). Returns the list of errors.
    28 Nov: `saved` = the reading the search confirmed; the friend's capture then plans from it
    (C21_SAVED_DETECTION) instead of waiting for a new live measurement."""
    env = arm_env(0)
    if saved:
        import json
        path = Path(log_dir) / ('search_reading_%s.json' % time.strftime('%Y%m%d_%H%M%S'))
        path.write_text(json.dumps(saved, indent=1))
        env['C21_SAVED_DETECTION'] = str(path)
        say('running PLAN_FRESH.sh from the saved search reading (%s) ...' % path.name)
    else:
        say('running PLAN_FRESH.sh (planning only) ...')
    r = subprocess.run(['bash', 'PLAN_FRESH.sh'], cwd=str(active), env=env,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=300)
    text = r.stdout.decode('utf-8', 'replace')
    log = log_dir / ('plan_fresh_%s.log' % time.strftime('%Y%m%d_%H%M%S'))
    log.write_text(text)
    errors = ac.parse_plan_output(text, r.returncode)
    last = [l for l in text.splitlines() if l.strip()][-3:]
    step('6 PLAN_FRESH', not errors, ('; '.join(errors) + ' | ' + ' | '.join(last)) if errors else str(log))
    return errors


def main():
    # Arm-only test: same middleware as the arm programs (FastDDS default), not the
    # nav CycloneDDS loopback setup. Must happen before rclpy.init loads the RMW.
    import os
    os.environ.pop('RMW_IMPLEMENTATION', None)
    os.environ.pop('CYCLONEDDS_URI', None)
    cfg = dict(PATH_DEFAULTS)
    log_dir = Path(cfg['log_dir'])
    active = Path(cfg['active_c21n_dir'])
    stop = threading.Event()
    def on_signal(sig, _frame):
        say('STOP SIGNAL %s received: stopping (arm holds where it is; gripper unchanged)' % sig)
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
    results = []

    def step(name, ok, detail=''):
        results.append((name, ok, detail))
        say('%-28s %s %s' % (name, 'OK  ' if ok else 'FAIL', detail))
        return ok

    def q_now():
        j = list(arm.joints)
        return j[-1][1] if j and time.monotonic() - j[-1][0] < 0.5 else None

    try:
        # 1 bridge
        try:
            bridge.start()
        except Exception as exc:
            step('1 serial bridge', False, str(exc))
            return 1
        step('1 serial bridge', True, 'log %s' % bridge.proc.log_path)

        if '--recover' in sys.argv:
            ok = recover_to_ready(bridge, step, stop)
            return 0 if ok else 1
        if '--home' in sys.argv:
            return 0 if home_arm(bridge, step, stop) else 1

        if not bring_up(bridge, services, q_now, step, stop):
            return 1

        # 5 detection
        arm.saved_reading = None
        problems = fresh_detection(arm, 0.0, 20 if '--pickup' not in sys.argv else 10, stop)
        if (problems or '--force-scan' in sys.argv) and '--pickup' in sys.argv:
            # Not seen from READY: swing A3 to look farther, stop as soon as the bag is seen.
            problems = scan_a3(bridge, arm, q_now, step, stop)
        step('5 bag handle detection', not problems, '; '.join(problems))

        # 6 PLAN_FRESH (run even if 5 failed: it prints its own reason)
        try:
            ensure_feedback(bridge, q_now, stop, 'before planning')
        except RuntimeError as exc:
            step('6 PLAN_FRESH', False, str(exc))
            return 1
        errors = run_plan_fresh(active, log_dir, step, saved=arm.saved_reading)
        if errors or '--pickup' not in sys.argv:
            return 0 if all(ok for _, ok, _ in results) else 1
        return pickup(bridge, q_now, step, stop, log_dir)
    except Exception:
        import traceback
        err = traceback.format_exc()
        (log_dir / ('arm_test_error_%s.log' % time.strftime('%Y%m%d_%H%M%S'))).write_text(err)
        for line in err.splitlines():
            say('ERROR ' + line)
        return 1
    finally:
        say('stopping all arm programs (arm stays where it is; gripper unchanged) ...')
        stoppers = [threading.Thread(target=bridge.stop)] + [threading.Thread(target=p.stop) for p in services.values()]
        for t in stoppers:
            t.start()
        for t in stoppers:
            t.join(15)
        stop.set()
        rclpy.shutdown(context=ctx)
        say('SUMMARY')
        for name, ok, detail in results:
            say('  %s %s' % ('PASS' if ok else 'FAIL', name))
        say('logs: %s' % log_dir)


if __name__ == '__main__':
    sys.exit(main())
