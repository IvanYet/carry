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


def pickup(bridge, q_now, step, stop, log_dir):
    """Step 7: C21MOVE right after the fresh plan, follow V6 to its lift HOLD, then wait for
    the operator. Never lowers or releases on its own (C21GRIP OK / C21SUPPORTED are typed)."""
    import os
    import select
    q = q_now()
    # READY may be base-turned to face the bag: check A1..A4 + gripper (bridge checks the plan start).
    if not (q and max(abs(q[i] - ac.READY[i]) for i in range(1, 5)) <= ac.READY_TOL and ac.gripper_open(q)):
        return int(not step('7 C21MOVE', False, 'arm left READY after planning: %s' % q)) or 1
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
            return 1
        step(name, True, ev[4].replace('[C21C] ', '')[:110])
    q = q_now()
    step('7e hold pose / gripper', bool(q and ac.gripper_closed(q)),
         'joints %s (gripper position is NOT grip force: look at the bag)' % (q and [round(v, 3) for v in q]))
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
    fifo_fd = os.open(str(fifo), os.O_RDONLY | os.O_NONBLOCK) if fifo else None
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
                chunk = os.read(fd, 4096)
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


RETURN_ORDER = (1, 3, 4, 2, 0)   # friend's post-release return order (A1 up first)

# A3 (elbow) scan: tilts the arm camera from straight down (READY -1.50, sees ~0.49 m)
# up to look farther (-0.90 sees ~1.0 m). Firmware A3 limits: -1.54 .. +1.26.
SCAN_A3_STEP = 0.08
SCAN_A3_MAX = -0.90
FIRMWARE_A3 = (-1.54, 1.26)
REACH_MAX_M = 0.68   # successful grasps so far: 0.59-0.66 m from the arm base


def fresh_detection(arm, since, timeout, stop):
    """Wait for a valid converter+detector pair received after `since` (monotonic).
    Returns [] when found, else the last list of problems."""
    deadline = time.monotonic() + timeout
    problems = ['no data']
    while time.monotonic() < deadline and not stop.is_set():
        if (arm.base_rx or 0) > since and (arm.cam_rx or 0) > since:
            problems = ac.check_detection(arm.base, arm.cam, arm.base_rx, arm.cam_rx)
            if not problems:
                return []
        else:
            problems = ['no detection since the arm stopped']
        time.sleep(0.1)
    return problems


def move_axis(bridge, q_now, j, target, stop, tol=0.012, timeout=45):
    """One guarded manual A move through the friend's bridge, waiting for arrival."""
    for _ in range(15):
        time.sleep(1.0)
        mark = bridge.mark()
        bridge.send('A %d %.4f' % (j, target), recovery=True)
        ev = bridge.wait_for({'manual_blocked'}, mark, 1.5, stop)
        if ev is None:
            break
        if 'stationary' not in ev[4] and 'not yet complete' not in ev[4] and 'already at' not in ev[4]:
            raise RuntimeError(ev[4])
    else:
        raise RuntimeError('arm never became stationary for A%d' % j)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not stop.is_set():
        q = q_now()
        if q is not None and abs(q[j] - target) <= tol:
            return q
        time.sleep(0.1)
    raise RuntimeError('A%d did not reach %.3f' % (j, target))


SCAN_A0_OFFSETS = (0.0, 0.25, -0.25, 0.50, -0.50, 0.75, -0.75)   # rad from READY A0 1.06
SCAN_A3_LEVELS = (-1.50, -1.38, -1.26, -1.14)                      # ~0.49 .. 0.85 m out
FIRMWARE_A0 = (0.02, 2.65)
FACE_DEADBAND_DEG = 8.0   # within this, stay at READY A0 (friend's tuning covers it)


def scan_a3(bridge, arm, q_now, step, stop):
    """Search left/right (A0) and near/far (A3) until the bag is seen; stop at once; turn
    the base to face it; re-measure at that (base-turned) READY for the planner."""
    import math
    found = None
    say('%s: searching with A0 (left/right) and A3 (near/far)' % (
        '--force-scan' if '--force-scan' in sys.argv else 'bag not seen from READY'))
    try:
        for off in SCAN_A0_OFFSETS:
            a0 = round(ac.READY[0] + off, 4)
            if not FIRMWARE_A0[0] + .025 <= a0 <= FIRMWARE_A0[1] - .025:
                continue
            q = q_now()
            if q is not None and abs(q[3] - ac.READY[3]) > 0.012:
                move_axis(bridge, q_now, 3, ac.READY[3], stop)    # tuck before turning the base
            if q is None or abs(q[0] - a0) > 0.008:
                move_axis(bridge, q_now, 0, a0, stop)
            for a3 in SCAN_A3_LEVELS:
                if stop.is_set():
                    return ['stopped']
                q = q_now()
                if q is None or abs(q[3] - a3) > 0.008:
                    move_axis(bridge, q_now, 3, a3, stop)
                settled = time.monotonic() + 0.6
                time.sleep(0.6)
                if not fresh_detection(arm, settled, 2.5, stop):
                    found = (a0, a3, dict(arm.base))
                    break
                say('  A0 %.2f A3 %.2f: no bag' % (a0, a3))
            if found:
                break
        if found is None:
            move_axis(bridge, q_now, 3, ac.READY[3], stop)
            move_axis(bridge, q_now, 0, ac.READY[0], stop)
            return ['bag not found: searched A0 %.2f..%.2f and A3 -1.50..%.2f'
                    % (ac.READY[0] + min(SCAN_A0_OFFSETS), ac.READY[0] + max(SCAN_A0_OFFSETS), SCAN_A3_LEVELS[-1])]
        a0_found, a3_found, base = found
        L, R, mid = ac.contacts(base)
        dist = math.hypot(mid[0], mid[1])
        dphi = math.atan2(mid[1], mid[0]) - math.atan2(ac.REFERENCE_MID[1], ac.REFERENCE_MID[0])
        step('5a search found bag', True, 'at A0 %.2f A3 %.2f: %.2f m from arm base, %.1f deg from straight ahead'
             % (a0_found, a3_found, dist, math.degrees(dphi)))
        face = ac.READY[0] if abs(math.degrees(dphi)) <= FACE_DEADBAND_DEG else round(ac.READY[0] + dphi, 4)
        if not FIRMWARE_A0[0] + .025 <= face <= FIRMWARE_A0[1] - .025:
            raise RuntimeError('facing the bag needs A0 %.3f, outside firmware limits' % face)
        move_axis(bridge, q_now, 3, ac.READY[3], stop)
        q = q_now()
        if q is None or abs(q[0] - face) > 0.008:
            move_axis(bridge, q_now, 0, face, stop)
        step('5b face the bag', True, 'A0 %.4f (READY %+.1f deg)' % (face, math.degrees(face - ac.READY[0])))
        settled = time.monotonic() + 0.6
        time.sleep(0.6)
        problems = fresh_detection(arm, settled, 6, stop)
        if problems:
            if dist > REACH_MAX_M:
                return ['bag at %.2f m: beyond the arm\'s reach (about 0.45-%.2f m). Move the robot or bag closer'
                        % (dist, REACH_MAX_M)]
            return ['bag at %.2f m not visible after facing it: %s' % (dist, '; '.join(problems))]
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
        if not ac.gripper_open(q):
            mark = bridge.mark()
            bridge.send('C21SYNCOPEN', recovery=True)
            ev = bridge.wait_for({'home_done', 'home_failed', 'manual_blocked'}, mark, 40, stop)
            if ev is None or ev[2] != 'home_done':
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
            q = q_wait(lambda q, j=j, t=target: abs(q[j] - t) <= 0.012, 45, 'A%d to %.3f' % (j, target))
            step('R2 A%d -> %.3f' % (j, target), True, 'now %.3f' % q[j])
        q = q_wait(lambda q: ac.at_ready(q, 0.015) and ac.gripper_open(q), 10, 'READY pose')
        return step('R ready', True, ' '.join('%.3f' % v for v in q))
    except RuntimeError as exc:
        try:
            bridge.send('C21STOP')
        except Exception:
            pass
        return step('R recovery', False, str(exc))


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

        # 2 fault reset + homing
        try:
            init_arm(bridge, log=say, abort=stop)
        except ArmInitError as exc:
            step('2 fault reset / homing', False, str(exc))
            return 1
        step('2 fault reset / homing', True, 'firmware state READY (homed)')

        # 3 READY pose
        deadline = time.monotonic() + 5
        while q_now() is None and time.monotonic() < deadline and not stop.is_set():
            time.sleep(0.1)
        q = q_now()
        if q is None:
            step('3 READY pose', False, 'no /arm_pose_preview/joint_states on domain 0')
            return 1
        if not (ac.at_ready(q) and ac.gripper_open(q)):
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
                return 1
            step('3 gripper sync', True, ev[4].replace('[C21C] ', '')[:90])
            time.sleep(1.0)
            mark = bridge.mark()
            bridge.send('C21READY')
            ev = bridge.wait_for({'ready_done', 'ready_blocked', 'abort'}, mark, 120, stop)
            if ev is None or ev[2] != 'ready_done':
                step('3 READY pose', False, ev[4] if ev else 'C21READY timeout')
                return 1
            time.sleep(1.0)
            q = q_now()
        if not (q and ac.at_ready(q) and ac.gripper_open(q)):
            step('3 READY pose', False, 'joints %s' % q)
            return 1
        step('3 READY pose', True, ' '.join('%.3f' % v for v in q))

        # 4 programs
        for p in services.values():
            p.start()
        say('waiting 20 s for camera / detector / converter / MoveIt to come up ...')
        for _ in range(200):
            if stop.is_set():
                return 1
            time.sleep(0.1)
        all_up = True
        for name, p in services.items():
            alive = p.alive()
            all_up &= alive
            step('4 ' + name, alive, '' if alive else 'exited: ' + ' | '.join(p.tail(3)))

        # 5 detection
        problems = fresh_detection(arm, 0.0, 20 if '--pickup' not in sys.argv else 10, stop)
        if (problems or '--force-scan' in sys.argv) and '--pickup' in sys.argv:
            # Not seen from READY: swing A3 to look farther, stop as soon as the bag is seen.
            problems = scan_a3(bridge, arm, q_now, step, stop)
        step('5 bag handle detection', not problems, '; '.join(problems))

        # 6 PLAN_FRESH (run even if 5 failed: it prints its own reason)
        say('running PLAN_FRESH.sh (planning only) ...')
        r = subprocess.run(['bash', 'PLAN_FRESH.sh'], cwd=str(active), env=arm_env(0),
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=300)
        text = r.stdout.decode('utf-8', 'replace')
        log = log_dir / ('plan_fresh_%s.log' % time.strftime('%Y%m%d_%H%M%S'))
        log.write_text(text)
        errors = ac.parse_plan_output(text, r.returncode)
        last = [l for l in text.splitlines() if l.strip()][-3:]
        step('6 PLAN_FRESH', not errors, ('; '.join(errors) + ' | ' + ' | '.join(last)) if errors else str(log))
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
