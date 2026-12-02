"""30 Nov: ISOLATED arm test - move the arm from the lift HOLD pose to the compact carry pose "A" and
back, one small joint step at a time, with a keypress before every step. NOT part of the mission:
nothing in the mission code imports or calls this; it only re-uses the arm test helpers read-only.

Pose A = A0 and A4 as they are, A1 +0.28, A2 -1.20, A3 +1.24 (like the shoulder / elbow / wrist angles of
the HOME pose, kept facing forward). Calculated tip reach 0.44 m from the robot centre (HOLD: 0.68 m).

How to run (arm must be at the lift HOLD pose, e.g. right after the arm-only pickup, gripper closed on
the bag - HOLD THE BAG with a hand underneath it):

    cd "/home/hao/Desktop/help me carry/task2_with_nav/task2_with_nav" && source ros_env.sh
    python3 "/home/hao/Desktop/help me carry/arm_tuck_test/tuck_test.py"

Keys (type, then Enter):  Enter = next step   b = go back to HOLD now   q = stop where it is
Ctrl-C = stop where it is. Path (30 Nov, chosen by calculation): ALL THREE joints move together in
10 small rounds (A1, A2, A3 a little each round). One joint at a time would swing the arm up and back
over the robot (tip behind the robot centre, 0.86 m up); the together-path keeps the tip at least
0.33 m in front of the robot centre and never higher than at HOLD.
"""
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path

os.environ.pop('RMW_IMPLEMENTATION', None)       # arm side = FastDDS default, like arm_bringup_test
os.environ.pop('CYCLONEDDS_URI', None)

import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from wei_heng_bag_pickup_orchestrator import arm_bringup_test as abt
from wei_heng_bag_pickup_orchestrator.orchestrator_node import ArmSide, PATH_DEFAULTS
from wei_heng_bag_pickup_orchestrator.processes import ArmBridge

HOLD = (1.1574, -0.7008, 1.2848, -1.2367, 1.8171)      # last logged lift HOLD (q0..q4)
POSES = {'A': {1: 0.28, 2: -1.20, 3: 1.24},     # tightest: tip ~0.45 m from the robot centre (A1/A3 kept 0.02 inside the limits)
         'C': {1: 0.00, 2: -0.80, 3: 1.00}}      # gentler: tip ~0.54 m
TUCK = dict(POSES['A'])                         # replaced by --pose / --a1 --a2 --a3
WARN_X, WARN_Z, WARN_REACH = 0.15, 0.55, 0.80   # a round whose tip goes behind x=0.15 m, above 0.55 m or past 0.80 m needs "yes"
LIMITS = {0: (0.02, 2.65), 1: (-1.60, 0.30), 2: (-1.23, 1.60), 3: (-1.54, 1.26), 4: (-1.55, 3.14)}
ROUNDS = 10                                             # small rounds: each moves A1, A2, A3 by 1/ROUNDS of the way

# ---- forward kinematics of the friend's arm (reference_arm_model.urdf), for the printed check only
def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))

def _rot(a, q):
    a = np.array(a, float)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K

CHAIN = [((0, 0, 0.0615), (0, 0, 0), (0, 0, 1)), ((0, 0.0114, 0.075), (0, 0, -math.pi / 2), (1, 0, 0)),
         ((0.03, 0, 0.24), (0, math.pi / 2, 0), (0, 0, 1)), ((0, 0.24, -0.015), (-math.pi / 2, math.pi, 0), (0, 1, 0)),
         ((0, 0, 0.13), (0, 0, 0), (0, 0, 1))]

def tip_in_robot(q):
    R, p = np.eye(3), np.zeros(3)
    for (xyz, rp, ax), qi in zip(CHAIN, q):
        p = p + R @ np.array(xyz)
        R = R @ _rpy(*rp) @ _rot(ax, qi)
    tip = p + R @ np.array([0, 0, 0.12])
    try:
        import json
        m = json.loads((Path.home() / '.ros/help_me_carry/arm_mount.json').read_text())
    except Exception:
        m = dict(x=0.13, y=0.0, yaw=-1.0524)
    c, s = math.cos(m['yaw']), math.sin(m['yaw'])
    tr = lambda v: (m['x'] + c * v[0] - s * v[1], m['y'] + s * v[0] + c * v[1], v[2])
    return tr(p), tr(tip)


def rounds(q_start):
    """ROUNDS rounds; round k = [(joint, target), ...] with every joint at k/ROUNDS of the way HOLD -> A."""
    out = []
    for k in range(1, ROUNDS + 1):
        out.append([(j, q_start[j] + (TUCK[j] - q_start[j]) * k / ROUNDS) for j in (1, 2, 3)])
    return out



# ---- SEQUENCE mode: scan pose -> mock pickup pose -> tuck pose, one run, no keypress between steps
SCAN = [1.07, -0.35, 0.90, -1.50, -0.20]          # READY / bag-scanning pose (arm camera looking down)
PICK = [1.11, -1.28, 1.03, -0.88, 1.615]          # the last planned grasp pose (gripper stays OPEN: mock pickup)
TUCKP = [PICK[0], POSES['A'][1], POSES['A'][2], POSES['A'][3], PICK[4]]   # pose A, A0 / A4 as at the pickup
LEG_ROUNDS = 8                                    # small all-joint rounds per leg (the bridge moves ONE joint at a time)
ORDER_APPROACH = (0, 2, 4, 3, 1)                  # the friend's approach order (A0, A2, A4, A3, A1)
ORDER_OTHER = (1, 2, 3, 0, 4)


def run_leg(bridge, q_now, stop, a, b, order, name, rounds_n=None):
    """All joints from pose a to pose b in rounds_n small rounds; refuses (asks "yes") only if a round's
    wrist / tip would go behind x=WARN_X, above WARN_Z or past WARN_REACH."""
    rounds_n = rounds_n or LEG_ROUNDS
    say('--- %s ---' % name)
    for k in range(1, rounds_n + 1):
        goal = [a[i] + (b[i] - a[i]) * k / rounds_n for i in range(5)]
        w, t = tip_in_robot(goal)
        risky = min(w[0], t[0]) < WARN_X or max(w[2], t[2]) > WARN_Z or max(math.hypot(w[0], w[1]), math.hypot(t[0], t[1])) > WARN_REACH
        if risky and input('   WARNING at round %d (tip x %+.2f, height %+.2f): type yes to do it: ' % (k, t[0], t[2])).strip().lower() != 'yes':
            say('stopped by you'); return False
        if stop.is_set():
            return False
        for j in order:
            cur = q_now()
            if cur is not None and abs(cur[j] - goal[j]) < 0.004:
                continue
            abt.move_axis(bridge, q_now, j, goal[j], stop)
        now = q_now()
        say('  round %d/%d  reached %s   tip~ x %+.2f m, height %+.2f m, reach %.2f m'
            % (k, rounds_n, ' '.join('%.2f' % v for v in now[:5]) if now else '?', t[0], t[2], math.hypot(t[0], t[1])))
    return True


def run_sequence(bridge, q_now, stop):
    cur = q_now()[:5]
    say('arm now: ' + ' '.join('%.3f' % v for v in cur))
    if max(abs(cur[i] - SCAN[i]) for i in range(5)) > 0.06:
        if not run_leg(bridge, q_now, stop, cur, SCAN, ORDER_OTHER, 'to the SCAN pose'):
            return 1
    time.sleep(1.0)
    if not run_leg(bridge, q_now, stop, q_now()[:5], PICK, ORDER_APPROACH, 'SCAN -> MOCK PICKUP pose (gripper open)'):
        return 1
    say('mock pickup pose reached (no gripper action). Holding 2 s ...')
    time.sleep(2.0)
    if not run_leg(bridge, q_now, stop, q_now()[:5], TUCKP, ORDER_OTHER, 'MOCK PICKUP -> TUCK pose'):
        return 1
    say('TUCK pose reached. Look at it.')
    ans = input('Enter = go back to the SCAN pose, q = stay here: ').strip().lower()
    if ans != 'q':
        run_leg(bridge, q_now, stop, q_now()[:5], SCAN, ORDER_OTHER, 'TUCK -> SCAN')
    return 0



# ---- DIRECT mode: each joint moves ONCE, straight to its tuck target (1 joint = 1 step)
import itertools

def best_order(start, goal):
    """Try every order of the joints that change; return (order, (min x, min height, max height, max reach))
    for the order whose path keeps the tip most in front of the robot and lowest (by FK, 14 sub-steps per move)."""
    joints = [j for j in range(5) if abs(goal[j] - start[j]) > 0.02]
    best = None
    for order in itertools.permutations(joints):
        q = list(start); res = [9, 9, -9, 0]
        def upd():
            w, t = tip_in_robot(q)
            res[:] = [min(res[0], w[0], t[0]), min(res[1], w[2], t[2]), max(res[2], w[2], t[2]),
                      max(res[3], math.hypot(w[0], w[1]), math.hypot(t[0], t[1]))]
        upd()
        for j in order:
            a = q[j]
            for k in range(1, 15):
                q[j] = a + (goal[j] - a) * k / 14
                upd()
        score = res[0] - 0.5 * max(0, res[2] - 0.45) - 0.5 * max(0, -0.08 - res[1]) - 0.5 * max(0, res[3] - 0.75)
        if best is None or score > best[0]:
            best = (score, order, tuple(res))
    return best[1], best[2]


def run_direct(bridge, q_now, stop):
    cur = list(q_now()[:5])
    goal = list(cur)
    for j, v in TUCK.items():
        goal[j] = v
    order, st = best_order(cur, goal)
    unsafe = lambda st: st[0] < WARN_X or st[2] > WARN_Z or st[3] > WARN_REACH or st[1] < -0.10
    if unsafe(st) and max(abs(cur[i] - SCAN[i]) for i in range(5)) > 0.06:
        # straight from here the hand would dip / swing out too far: first the safe 3-round leg to the SCAN pose
        say('from this pose a straight move is outside my limits (min height %+.2f, reach %.2f m): first going to the SCAN pose (3 small steps)' % (st[1], st[3]))
        if not run_leg(bridge, q_now, stop, cur, SCAN, ORDER_OTHER, 'to the SCAN pose', 3):
            return 1
        cur = list(q_now()[:5])
        goal = list(cur)
        for j, v in TUCK.items():
            goal[j] = v
        order, st = best_order(cur, goal)
    say('now:    ' + ' '.join('%.2f' % v for v in cur))
    say('tuck:   ' + ' '.join('%.2f' % v for v in goal))
    say('best joint order (calculated): ' + ' then '.join('A%d' % j for j in order))
    say('path check: tip min x %+.2f m, tip/wrist min height %+.2f, max height %+.2f, max reach %.2f m' % st)
    if unsafe(st):
        say('WARNING: even the best one-move-per-joint order is outside my limits (x>=%.2f, height<=%.2f, reach<=%.2f, not below -0.10).' % (WARN_X, WARN_Z, WARN_REACH))
        if input('   type "yes" to do it anyway: ').strip().lower() != 'yes':
            say('not moving'); return 1
    for j in order:
        if stop.is_set():
            return 1
        say('A%d: %.2f -> %.2f' % (j, cur[j], goal[j]))
        abt.move_axis(bridge, q_now, j, goal[j], stop)
    now = q_now()
    say('TUCK pose reached: ' + (' '.join('%.2f' % v for v in now[:5]) if now else '?'))
    return 0


def say(msg):
    print('[tuck_test] ' + msg, flush=True)


def main():
    stop = threading.Event()
    def on_signal(sig, _f):
        say('STOP signal: stopping where the arm is (gripper unchanged)')
        stop.set()
    for sg in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sg, on_signal)

    cfg = dict(PATH_DEFAULTS)
    log_dir, active = Path(cfg['log_dir']), Path(cfg['active_c21n_dir'])
    ctx = Context()
    rclpy.init(context=ctx, domain_id=0, signal_handler_options=SignalHandlerOptions.NO)
    arm = ArmSide(ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(arm)
    def spin():
        while ctx.ok() and not stop.is_set():
            ex.spin_once(timeout_sec=0.2)
    threading.Thread(target=spin, daemon=True).start()

    def q_now():
        j = list(arm.joints)
        return j[-1][1] if j and time.monotonic() - j[-1][0] < 0.5 else None

    bridge = ArmBridge(active, cfg['arm_serial_port'], log_dir)
    try:
        bridge.start()
        say('bridge started; waiting for joint feedback ...')
        end = time.monotonic() + 20
        while q_now() is None and time.monotonic() < end and not stop.is_set():
            time.sleep(0.2)
        q = q_now()
        if q is None:
            say('NO joint feedback: not moving anything.')
            return 1
        say('arm now: ' + ' '.join('%.3f' % v for v in q[:5]) + '   gripper %.3f' % q[5])
        args = sys.argv[1:]
        if '--pose' in args:
            TUCK.clear(); TUCK.update(POSES[args[args.index('--pose') + 1].upper()])
        for key, j in (('--a1', 1), ('--a2', 2), ('--a3', 3)):
            if key in args:
                TUCK[j] = float(args[args.index(key) + 1])
        auto = '--auto' in args
        if '--direct' in args:
            return run_direct(bridge, q_now, stop)
        if '--rounds' in args:
            globals()['LEG_ROUNDS'] = max(1, int(args[args.index('--rounds') + 1]))
        if '--sequence' in args:
            return run_sequence(bridge, q_now, stop)
        say('target pose: A1 %.2f  A2 %.2f  A3 %.2f   (%s)' % (TUCK[1], TUCK[2], TUCK[3], 'auto: no Enter per round' if auto else 'Enter per round'))
        start = list(q)
        for j, (lo, hi) in LIMITS.items():
            if j in TUCK and not lo <= TUCK[j] <= hi:
                say('target outside firmware limits: refusing'); return 1
        rnds = rounds(start)
        say('%d rounds (3 joint moves each). Enter = next round, b = back to the start pose, q = stop.' % len(rnds))
        done = []                                   # (joint, previous value) for going back
        w, t = tip_in_robot(start)
        say('START: wrist reach %.2f m, tip~ reach %.2f m, tip height %+.2f m' % (math.hypot(w[0], w[1]), math.hypot(t[0], t[1]), t[2]))

        def go_back():
            say('going back to the start pose ...')
            for j, prev in reversed(done):
                if stop.is_set():
                    break
                abt.move_axis(bridge, q_now, j, prev, stop)
                say('  A%d back at %.3f' % (j, prev))
            done.clear()

        for i, moves in enumerate(rnds, 1):
            q = q_now() or start
            trial = list(q)
            for j, target in moves:
                trial[j] = target
            w, t = tip_in_robot(trial[:5])
            say('round %d/%d: %s   (after: wrist reach %.2f m, tip~ %.2f m at x=%+.2f, tip height %+.2f m)'
                % (i, len(rnds), ', '.join('A%d %.2f->%.2f' % (j, q[j], tg) for j, tg in moves),
                   math.hypot(w[0], w[1]), math.hypot(t[0], t[1]), t[0], t[2]))
            risky = min(w[0], t[0]) < WARN_X or max(w[2], t[2]) > WARN_Z or max(math.hypot(w[0], w[1]), math.hypot(t[0], t[1])) > WARN_REACH
            if stop.is_set():
                ans = 'q'
            elif risky:
                say('   WARNING: this round puts the wrist/tip behind x=%.2f m, above %.2f m or past %.2f m (over/behind the robot)' % (WARN_X, WARN_Z, WARN_REACH))
                ans = input('   type "yes" to do it, b = back, q = stop here: ').strip().lower()
                if ans != 'yes' and ans not in ('b', 'q'):
                    ans = 'q'
            elif auto:
                ans = ''
            else:
                ans = input('   Enter = do it, b = back, q = stop here: ').strip().lower()
            if ans == 'q':
                say('stopped here (arm holds)'); return 0
            if ans == 'b':
                go_back(); return 0
            for j, target in moves:
                prev = (q_now() or q)[j]
                abt.move_axis(bridge, q_now, j, target, stop)
                done.append((j, prev))
            now = q_now()
            say('   reached: ' + (' '.join('%.3f' % v for v in now[:5]) if now else 'no feedback'))
        say('TUCK POSE reached (A1 %.2f A2 %.2f A3 %.2f). Look at it as long as you like.' % (TUCK[1], TUCK[2], TUCK[3]))
        ans = input('Enter = go back to the start pose, q = stay here: ').strip().lower()
        if ans != 'q':
            go_back()
        return 0
    except Exception:
        import traceback
        say('ERROR:\n' + traceback.format_exc())
        return 1
    finally:
        say('stopping the bridge (arm stays where it is; gripper unchanged)')
        try:
            bridge.stop()
        except Exception:
            pass
        stop.set()
        rclpy.shutdown(context=ctx)


if __name__ == '__main__':
    sys.exit(main())
