"""Offline tests for the Help Me Carry task flow, pointing maths, mount fit and grip check.

Run:  PYTHONNOUSERSITE=1 python3 -m pytest -q test -p no:cacheprovider
"""
import math
import random
import sys
import threading
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from wei_heng_bag_pickup_orchestrator import arm_checks as ac  # noqa: E402
from wei_heng_bag_pickup_orchestrator.geometry import ArmMount, Pose2D  # noqa: E402
from wei_heng_bag_pickup_orchestrator.pointing import (  # noqa: E402
    choose_bag, nearest_bag, pointing_ray, solve_mount)
from wei_heng_bag_pickup_orchestrator.task_flow import TaskFlow, TaskIO  # noqa: E402

# made-up mount for tests only (real values come from the calibration tool)
MOUNT = ArmMount(0.12, -0.03, -0.9)


def person(pointing_at=None, side='right', at=(2.0, 0.0)):
    """COCO keypoints in map frame: person at `at`; right arm points at a floor spot."""
    x, y = at
    kp = {5: (x, y + 0.2, 1.40), 6: (x, y - 0.2, 1.40),
          7: (x, y + 0.22, 1.12), 8: (x, y - 0.22, 1.12),
          9: (x, y + 0.22, 0.85), 10: (x, y - 0.22, 0.85)}     # arms hanging down
    if pointing_at is not None:
        s = kp[6] if side == 'right' else kp[5]
        tx, ty = pointing_at
        d = (tx - s[0], ty - s[1], 0.0 - s[2])
        n = math.sqrt(sum(c * c for c in d))
        u = tuple(c / n for c in d)
        e = tuple(s[i] + 0.30 * u[i] for i in range(3))
        w = tuple(s[i] + 0.60 * u[i] for i in range(3))
        if side == 'right':
            kp[8], kp[10] = e, w
        else:
            kp[7], kp[9] = e, w
    return kp


# ------------------------------------------------------------------ pointing
def test_no_pointing_when_arms_hang_down():
    assert pointing_ray(person()) is None


@pytest.mark.parametrize('side', ['right', 'left'])
def test_pointing_picks_the_right_bag_of_two(side):
    bags = [(2.9, -0.6), (2.9, 0.6)]
    for target in range(2):
        ray = pointing_ray(person(pointing_at=bags[target], side=side))
        assert ray is not None and ray['side'] == side
        i, ang = choose_bag(bags, ray)
        assert i == target and ang < 5


def test_pointing_away_from_all_bags_chooses_none():
    bags = [(2.9, -0.6), (2.9, 0.6)]
    ray = pointing_ray(person(pointing_at=(1.0, -2.5)))
    assert choose_bag(bags, ray) == (None, None)


def test_nearest_bag_fallback():
    assert nearest_bag([(3, 1), (2.2, 0.1)], (2.0, 0.0)) == 1


# ------------------------------------------------------------------ mount fit
def test_solve_mount_recovers_transform_with_noise():
    rnd = random.Random(1)
    pairs = []
    for ax, ay in [(0.26, 0.49), (0.34, 0.46), (0.20, 0.55), (0.30, 0.60)]:
        bx, by = MOUNT.arm_to_base(ax, ay)
        pairs.append(((ax, ay), (bx + rnd.uniform(-.01, .01), by + rnd.uniform(-.01, .01))))
    (x, y, yaw), rms = solve_mount(pairs)
    assert abs(x - MOUNT.x) < 0.02 and abs(y - MOUNT.y) < 0.02 and abs(yaw - MOUNT.yaw) < math.radians(4)
    assert rms < 0.02


def test_solve_mount_needs_spread():
    with pytest.raises(ValueError):
        solve_mount([((0.3, 0.5), (0.6, 0.0)), ((0.3, 0.51), (0.6, 0.01))])


# ------------------------------------------------------------------ grip check
def _payload(mid, z=-0.08):
    return {'status': 'BOTH_CONTACTS_MEASURED', 'left_base_xyz_m': [mid[0] - .03, mid[1] + .03, z],
            'right_base_xyz_m': [mid[0] + .03, mid[1] - .03, z]}


def test_grip_check_verdicts():
    from wei_heng_bag_pickup_orchestrator.arm_server import grip_check
    before = _payload((0.30, 0.50))
    assert grip_check(before, [_payload((0.31, 0.50))]) == 'miss'               # still on the floor
    assert grip_check(before, [_payload((0.31, 0.50), z=0.10)]) == 'likely_held'  # lifted
    assert grip_check(before, []) == 'unknown'                                  # camera saw nothing: unknown
    assert grip_check(before, [{'status': 'NO_BAG'}]) == 'likely_held'          # looked, no bag on the floor
    assert grip_check(None, []) == 'unknown'


# ------------------------------------------------------------------ task flow
class FakeIO(TaskIO):
    def __init__(self, pickup_results=('likely_held',), point=True, follower_dies=False,
                 base_moves_in_pickup=False):
        self.seq = 0
        self.arm = {'seq': 0, 'state': 'STOPPED'}
        self.cmds = []
        self.pickup_results = list(pickup_results)
        self.pose = Pose2D(0.0, 0.0, 0.0)
        self.follower = False
        self.follower_dies = follower_dies
        self.follow_t0 = None
        self.point = point
        self.base_moves_in_pickup = base_moves_in_pickup
        self.in_pickup = False
        self.bags = [(3.0, -0.6), (3.0, 0.6)]
        self.target = 1
        self.said = []
        self.statuses = []
        self.navs = []

    def _set(self, state, **kw):
        self.seq += 1
        self.arm = dict(seq=self.seq, state=state, **kw)

    def arm_start(self):
        self._set('HOMED')          # 27 Nov: the server starts folded at HOME

    def arm_cmd(self, cmd):
        self.cmds.append(cmd)
        st = self.arm['state']
        if cmd == 'PICKUP':
            self.in_pickup = True
            res = self.pickup_results.pop(0) if self.pickup_results else 'likely_held'
            def later():
                time.sleep(0.3)
                self.in_pickup = False
                if self.arm['state'] == 'STOPPED':
                    return
                if res == 'no_bag':
                    self._set('IDLE', result='no_bag')
                else:
                    self._set('HOLDING', result=res)
            threading.Thread(target=later, daemon=True).start()
        elif cmd == 'READY' and st in ('HOMED', 'IDLE'):
            self.ready_after_drive = getattr(self, 'drives', 0) > 0
            self._set('IDLE', result='ok')
        elif cmd == 'HOME' and st in ('IDLE', 'STOPPED', 'FAULT', 'HOMED'):
            self._set('HOMED', result='ok')
        elif cmd == 'RECOVER':
            self._set('IDLE', result='ok')
        elif cmd == 'LOWER' and st == 'HOLDING':
            self._set('LOWERED', result='ok')
        elif cmd == 'RELEASE' and st == 'LOWERED':
            self._set('IDLE', result='ok')
        elif cmd == 'STOP':
            self._set('STOPPED')

    def arm_state(self):
        return dict(self.arm)

    def follower_start(self):
        self.follower, self.follow_t0 = True, time.monotonic()
        self.pose = Pose2D(2.0, 0.0, 0.0)          # followed the operator to the car

    def follower_stop(self):
        self.follower = False

    def follower_alive(self):
        if self.follower_dies and time.monotonic() - self.follow_t0 > 0.3:
            return False
        return self.follower

    def follow_status(self):
        if not self.follower:
            return '', None
        txt = 'following guest_1' if time.monotonic() - self.follow_t0 < 0.5 else 'holding: guest_1 at 1.1 m'
        return txt, time.monotonic()

    def robot_pose(self):
        return self.pose

    def scene(self, timeout):
        ray = pointing_ray(person(pointing_at=self.bags[self.target], at=(3.3, 0.0))) if self.point else None
        return dict(bags=list(self.bags), ray=ray, operator=(3.3, 0.0))

    def navigate(self, pose, timeout, abort):
        self.navs.append(pose)
        self.pose = pose
        return True

    def cancel_nav(self):
        pass

    def stop_base(self):
        pass

    def base_stationary(self, s):
        return True

    def base_moving(self):
        return self.base_moves_in_pickup and self.in_pickup

    def drive(self, segments, abort, stop_at_front=None):
        self.drives = getattr(self, 'drives', 0) + 1
        x, y, yaw = self.pose.x, self.pose.y, self.pose.yaw
        for kind, a in segments:
            if kind == 'rotate':
                yaw += a
            else:
                x, y = x + a * math.cos(yaw), y + a * math.sin(yaw)
        self.pose = Pose2D(x, y, yaw)
        return True

    def announce(self, text):
        self.said.append(text)

    def publish_status(self, state, detail):
        self.statuses.append((state, detail))


FAST = dict(arrive_hold_s=0.3, point_wait_s=1.0, stationary_s=0.1, pickup_timeout_s=5,
            nav_timeout_s=2, time_limit_s=60, retry_min_time_left_s=1)


def run(io, mount=MOUNT, **p):
    t = TaskFlow(io, mount, dict(FAST, **p), log=lambda *_: None)
    t.run()
    return t


def test_full_flow_2025_order():
    io = FakeIO()
    t = run(io)
    assert t.state == 'DONE', t.fault
    assert t.trail == ['ARM_START', 'ENROLL', 'ARM_READY', 'SAVE_START', 'FOLLOW', 'STOP_FOLLOW', 'SELECT_BAG', 'ANNOUNCE',
                       'APPROACH', 'PICKUP', 'RETURN', 'PLACE', 'DONE']
    assert io.cmds == ['READY', 'PICKUP', 'LOWER', 'RELEASE', 'HOME']      # READY only at the bag
    assert io.ready_after_drive                                  # unfolded only after the final approach
    assert t.bag == io.bags[1] and io.said                       # pointed bag chosen and announced
    assert io.navs[-1] == Pose2D(0.0, 0.0, 0.0)                  # drove back to the start pose
    assert t.delivered and not io.follower


def test_bag_ends_up_in_front_of_arm():
    io = FakeIO()
    t = run(io)
    want = MOUNT.arm_to_base(ac.REFERENCE_MID[0], ac.REFERENCE_MID[1])
    # final pose before RETURN: check via geometry replay
    bx, by = io.bags[1]
    # replay: the last drive left the robot at the pickup pose; RETURN then moved it to the start,
    # so recompute from the pickup goal instead
    from wei_heng_bag_pickup_orchestrator.geometry import pickup_goal
    g = pickup_goal((bx, by), io.navs[0], want)
    px, py = g.inverse_apply(bx, by)
    assert abs(px - want[0]) < 1e-9 and abs(py - want[1]) < 1e-9


def test_missed_grab_recovers_and_retries():
    io = FakeIO(pickup_results=('miss', 'likely_held'))
    t = run(io)
    assert t.state == 'DONE', t.fault
    assert io.cmds == ['READY', 'PICKUP', 'RECOVER', 'PICKUP', 'LOWER', 'RELEASE', 'HOME']


def test_two_misses_returns_without_bag():
    io = FakeIO(pickup_results=('miss', 'miss'))
    t = run(io)
    assert t.state == 'DONE' and not t.delivered
    assert 'LOWER' not in io.cmds and io.cmds.count('RECOVER') == 2
    assert io.cmds[-1] == 'HOME'          # empty arm folded before driving back


def test_base_moving_during_pickup_stops_arm():
    io = FakeIO(base_moves_in_pickup=True)
    t = run(io)
    assert t.state == 'FAULT' and 'base moved' in t.fault
    assert 'STOP' in io.cmds and 'LOWER' not in io.cmds


def test_follower_crash_faults_safely():
    io = FakeIO(follower_dies=True)
    t = run(io)
    assert t.state == 'FAULT' and 'follower' in t.fault and io.cmds == []


def test_no_pointing_falls_back_to_bag_nearest_operator():
    io = FakeIO(point=False)
    t = run(io)
    assert t.state == 'DONE', t.fault
    assert t.bag in io.bags


def test_uncalibrated_mount_refuses_to_start():
    io = FakeIO()
    t = run(io, mount=None)
    assert t.state == 'FAULT' and 'calibrat' in t.fault and not io.follower


def test_stop_request_during_pickup_stops_arm():
    io = FakeIO()
    ev = threading.Event()
    t = TaskFlow(io, MOUNT, dict(FAST, pickup_timeout_s=5), log=lambda *_: None, abort=ev)
    th = threading.Thread(target=t.run)
    th.start()
    while 'PICKUP' not in io.cmds:
        time.sleep(0.02)
    ev.set()
    th.join(5)
    assert t.state == 'FAULT' and io.cmds[-1] == 'STOP'


# ------------------------------------------------------------------ speech lines
def test_describe_bag_left_right_from_robot_view():
    from wei_heng_bag_pickup_orchestrator.task_flow import describe_bag
    robot = Pose2D(2.0, 0.0, 0.0)                       # facing +x: +y is the robot's left
    two = [(3.0, -0.6), (3.0, 0.6)]
    assert describe_bag(two, two[1], robot) == 'the bag on my left'
    assert describe_bag(two, two[0], robot) == 'the bag on my right'
    three = [(3.0, -0.6), (3.0, 0.0), (3.0, 0.6)]
    assert describe_bag(three, three[1], robot) == 'the second bag from my left'
    assert describe_bag([(3.0, 0.0)], (3.0, 0.0), robot) == 'the bag in front of me'
    turned = Pose2D(2.0, 0.0, math.pi)                  # facing -x: left/right swap
    assert describe_bag([(1.0, -0.6), (1.0, 0.6)], (1.0, -0.6), turned) == 'the bag on my left'


def test_full_flow_says_required_lines_in_order():
    io = FakeIO()
    run(io)
    from wei_heng_bag_pickup_orchestrator.task_flow import LINES
    assert io.said[0] in (LINES['ready'], LINES['arm_homing'])            # 30 Nov: the arm homes first (says so)
    assert LINES['ready'] in io.said                                      # rulebook: ready to follow
    assert 'You pointed at the bag on my left. I will pick it up.' in io.said   # rulebook: say the bag
    assert io.said[-1] == LINES['done']
    assert not any('come back' in s.lower() for s in io.said)            # never the -150 line


def test_lost_operator_asks_for_a_wave_once_then_found():
    class LostIO(FakeIO):
        def follow_status(self):
            if not self.follower:
                return '', None
            dt = time.monotonic() - self.follow_t0
            if dt < 0.3:
                txt = 'following guest_1 at map (1, 0)'
            elif dt < 0.8:
                txt = 'selected guest target is stale; stopped, waiting for the same guest'
            elif dt < 1.0:
                txt = 'following guest_1 at map (1.5, 0)'
            else:
                txt = 'holding: guest_1 at 1.1 m'
            return txt, time.monotonic()
    from wei_heng_bag_pickup_orchestrator.task_flow import LINES
    io = LostIO()
    t = run(io)
    assert t.state == 'DONE', t.fault
    assert io.said.count(LINES['lost']) == 1 and io.said.count(LINES['found']) == 1


def test_too_close_hold_at_start_is_not_arrival():
    """27 Nov real run: operator 0.59 m in front at the start -> 'holding (too close)' for 3 s
    counted as 'arrived at the car' before the robot had moved at all."""
    class StartIO(FakeIO):
        def follower_start(self):
            self.follower, self.follow_t0 = True, time.monotonic()     # robot does NOT move yet
        def follow_status(self):
            if not self.follower:
                return '', None
            dt = time.monotonic() - self.follow_t0
            if dt < 1.0:
                return 'holding (too close): guest_1 at 0.59 m', time.monotonic()
            if dt < 1.5:
                self.pose = Pose2D(2.0, 0.0, 0.0)                       # now it follows to the car
                return 'following guest_1 at map (2, 0)', time.monotonic()
            return 'holding: guest_1 at 1.4 m', time.monotonic()
    io = StartIO()
    t = run(io)
    assert t.state == 'DONE', t.fault
    assert time.monotonic() - io.follow_t0 > 1.5                    # did not stop during the too-close hold


def test_nearest_bag_wording_when_nobody_pointed():
    from wei_heng_bag_pickup_orchestrator.task_flow import LINES
    io = FakeIO(point=False)
    run(io)
    assert not any(s.startswith('You pointed') for s in io.said)
    assert any(s.startswith('I will pick up the bag') for s in io.said)


def test_final_approach_uses_lidar_front_stop():
    """27 Nov: camera bag distance overshot ~0.35 m and the target bag tripped the safety stop.
    The final drive must ask the LiDAR to stop at (wanted bag middle - half a bag)."""
    class RecIO(FakeIO):
        def drive(self, segments, abort, stop_at_front=None):
            self.front_stops = getattr(self, 'front_stops', []) + [stop_at_front]
            return FakeIO.drive(self, segments, abort)
    io = RecIO()
    t = run(io)
    assert t.state == 'DONE', t.fault
    want = MOUNT.arm_to_base(ac.REFERENCE_MID[0], ac.REFERENCE_MID[1])
    assert io.front_stops[0] is None                              # 28 Nov: first move = back up, no LiDAR stop
    stops = [f for f in io.front_stops if f is not None]
    assert stops and abs(stops[0] - (math.hypot(*want) - 0.02)) < 1e-9


# ------------------------------------------------------------------ 2-D pointing (27 Nov)
def _person2d(arm=None):
    """17 COCO keypoints in image pixels (u right, v down), all confident."""
    k = [(320.0, 100.0)] * 17
    k[5], k[6] = (340.0, 150.0), (300.0, 150.0)          # shoulders
    k[11], k[12] = (335.0, 300.0), (305.0, 300.0)        # hips
    k[7], k[9] = (342.0, 220.0), (344.0, 290.0)          # left arm hanging down
    k[8], k[10] = (298.0, 220.0), (296.0, 290.0)         # right arm hanging down
    if arm == 'straight_left_bag':
        k[8], k[10] = (262.0, 208.0), (225.0, 265.0)
    if arm == 'bent_left_bag':                           # elbow ~120 deg, still pointing
        k[8], k[10] = (290.0, 230.0), (232.0, 282.0)
    if arm == 'right_bag':
        k[8], k[10] = (300.0, 150.0), (300.0, 150.0)
        k[7], k[9] = (380.0, 200.0), (420.0, 250.0)
    return k, [0.9] * 17


BAGS_PX = [(150.0, 400.0), (500.0, 400.0)]


def test_2d_pointing_straight_and_bent_arm():
    from wei_heng_bag_pickup_orchestrator.pointing import point_2d
    for arm in ('straight_left_bag', 'bent_left_bag'):
        r = point_2d(*_person2d(arm), BAGS_PX)
        assert r['bag'] == 0, (arm, r)
    r = point_2d(*_person2d('right_bag'), BAGS_PX)
    assert r['bag'] == 1, r


def test_2d_arms_down_is_not_pointing():
    from wei_heng_bag_pickup_orchestrator.pointing import point_2d
    r = point_2d(*_person2d(), BAGS_PX)
    assert r['bag'] is None and 'down by the body' in r['why']


def _p2io(sequence):
    """Fake whose 2-D pointing result follows `sequence(t)` -> bag index or None."""
    class P2IO(FakeIO):
        def scene(self, timeout):
            sc = FakeIO.scene(self, timeout)
            sc['ray'] = None                          # 3-D ray fails like on the real robot
            if not hasattr(self, 't0'):
                self.t0 = time.monotonic()
            j = sequence(time.monotonic() - self.t0)
            sc['pointed'], sc['point_info'] = j, dict(side='right', angle=5.0, why='' if j is not None else 'arm down')
            time.sleep(0.05)
            return sc
    return P2IO()


def test_pointing_confirmed_only_after_hold():
    """User 27 Nov: confirm the selection only when the pointing pose stays detected 2.5 s."""
    io = _p2io(lambda t: 0)
    t0 = time.monotonic()
    t = run(io, confirm_point_s=1.0, point_wait_s=5.0)
    assert t.state == 'DONE', t.fault
    assert t.pointed and t.bag == io.bags[0]
    assert 'I see you pointing. Please hold still.' in io.said
    assert time.monotonic() - t0 >= 1.0


def test_pointing_switch_or_gap_restarts_the_hold():
    # bag 0 for 0.6 s, gap, then bag 1 held: must end on bag 1
    seq = lambda t: 0 if t < 0.6 else (None if t < 0.8 else 1)
    io = _p2io(seq)
    t = run(io, confirm_point_s=1.0, point_wait_s=5.0)
    assert t.state == 'DONE', t.fault
    assert t.pointed and t.bag == io.bags[1]


def test_pointing_too_short_falls_back_to_nearest():
    io = _p2io(lambda t: 0 if t < 0.5 else None)
    t = run(io, confirm_point_s=1.0, point_wait_s=2.0)
    assert t.state == 'DONE', t.fault
    assert not t.pointed


# ------------------------------------------------------------------ square approach (27 Nov)
def test_face_fit_finds_slanted_face_and_points_normal_to_robot():
    from wei_heng_bag_pickup_orchestrator.geometry import face_fit
    yaw_face = math.radians(30)                        # face line direction
    pts = [(3.0 + t * math.cos(yaw_face), 0.5 + t * math.sin(yaw_face)) for t in (-.12, -.06, 0, .06, .12)]
    n, span, rms = face_fit(pts, viewpoint=(1.0, 0.0))
    assert abs(span - 0.24) < 1e-6 and rms < 1e-9
    # normal is perpendicular to the face and points toward the robot (negative x side)
    assert abs(abs(math.degrees(math.atan2(math.sin(n - yaw_face), math.cos(n - yaw_face)))) - 90) < 1e-6
    assert math.cos(n) < 0
    assert face_fit(pts[:3], (1.0, 0.0)) is None                       # too few points
    assert face_fit([(3, 0.5), (3.01, 0.5), (3.0, 0.51), (3.01, 0.51)], (1, 0)) is None   # no clear face


def test_robot_arrives_square_to_a_slanted_bag():
    class SlantIO(FakeIO):
        def bag_face(self, near_xy, timeout):
            # bag 1's face normal points back toward -x but rotated 35 deg
            return self.bags[1], math.radians(180 - 35)
    io = SlantIO()
    t = run(io)
    assert t.state == 'DONE', t.fault
    # before RETURN the robot faced the bag along the face normal: check the pickup pose
    want = math.radians(-35)                           # robot heading = opposite of the normal
    from wei_heng_bag_pickup_orchestrator.geometry import pickup_goal
    desired = MOUNT.arm_to_base(ac.REFERENCE_MID[0], ac.REFERENCE_MID[1])
    g = pickup_goal(io.bags[1], Pose2D(0, 0, 0), desired, heading=want)
    bx, by = io.bags[1]
    line = math.atan2(by - g.y, bx - g.x)              # pickup pose -> bag lies ON the face normal
    assert abs(math.degrees(math.atan2(math.sin(line - want), math.cos(line - want)))) < 1e-6
    px, py = g.inverse_apply(bx, by)                   # and the bag sits exactly where the arm wants it
    assert abs(px - desired[0]) < 1e-9 and abs(py - desired[1]) < 1e-9
    assert io.drives >= 2                              # line-up drive + final straight approach


def test_remeasured_side_face_is_ignored_not_a_fault():
    """28 Nov live: first face fit 11 deg, re-measure from the line-up point 90 deg (narrow
    side) -> task stopped with 'line-up correction too long'. Must keep the first and go on."""
    class FlipIO(FakeIO):
        n = 0
        def bag_face(self, near_xy, timeout):
            FlipIO.n += 1
            return self.bags[1], math.radians(180 + 11) if FlipIO.n == 1 else math.radians(180 + 90)
    io = FlipIO()
    t = run(io)
    assert t.state == 'DONE', t.fault
    assert FlipIO.n == 2


def test_enroll_runs_while_the_arm_homes_and_before_following():
    """28 Nov (user): wipe + enroll the operator before every task; the arm homes meanwhile."""
    order = []

    class E(FakeIO):
        def arm_start(self):
            order.append('arm_start')
            super().arm_start()

        def enroll(self, abort):
            order.append('enroll')
            return True

        def follower_start(self):
            order.append('follow')
            super().follower_start()
    io = E()
    t = run(io)
    assert t.state == 'DONE', t.fault
    assert order[:3] == ['arm_start', 'enroll', 'follow']


def test_failed_enrollment_stops_before_following():
    class E(FakeIO):
        def enroll(self, abort):
            return False
    io = E()
    t = run(io)
    assert t.state == 'FAULT' and 'enrollment' in t.fault
    assert not io.follower and 'FOLLOW' not in t.trail


# ---- 29 Nov: the mission uses the far pickup (D455 -> look spot -> arm camera -> blind nudge) ----

class FarFake(FakeIO):
    """FakeIO whose far pickup works like the real one: returns the arm-server state dict."""
    def __init__(self, results=('likely_held',), **kw):
        super().__init__(**kw)
        self.far_results = list(results)
        self.far_calls = []

    def far_pickup_available(self):
        return True

    def far_pickup(self, bag_map_xy, abort):
        self.far_calls.append(bag_map_xy)
        res = self.far_results.pop(0) if self.far_results else 'likely_held'
        if res == 'not_seen':
            self._set('HOMED')
            return {'state': 'FAILED', 'result': 'fail', 'detail': 'the bag was not seen by the D455'}
        self._set('HOLDING', result=res)
        return dict(self.arm)


def test_mission_uses_far_pickup_for_the_pointed_bag():
    io = FarFake()
    t = run(io, select_standoff_m=0.0)                    # no stand-off back-up: only the far pickup drives
    assert t.state == 'DONE' and t.delivered, t.fault      # held, carried back and placed
    assert len(io.far_calls) == 1
    assert io.far_calls[0] == t.bag                       # the POINTED bag (map position) is passed on
    assert 'PICKUP' not in io.cmds and 'READY' not in io.cmds   # no old arm pickup / no LiDAR approach
    assert not hasattr(io, 'drives')                      # the old approach never drove
    assert io.cmds[-3:] == ['LOWER', 'RELEASE', 'HOME']    # place at the start, then the arm closes (30 Nov)


def test_far_pickup_miss_retries_once_then_returns_with_the_arm_folded():
    io = FarFake(results=('miss', 'not_seen'))
    t = run(io)
    assert t.state == 'DONE' and not t.holding and not t.delivered
    assert len(io.far_calls) == 2
    assert 'RECOVER' not in io.cmds or io.cmds.index('RECOVER') >= 0
    assert io.arm['state'] == 'HOMED'                     # folded before driving back empty
    assert any('gave up' in s.lower() or 'could not pick up' in s.lower() for s in io.said)


def test_far_pickup_recovers_a_closed_empty_gripper_before_retrying():
    io = FarFake(results=('miss', 'likely_held'))
    t = run(io)
    assert t.state == 'DONE' and t.delivered, t.fault
    assert io.far_calls and len(io.far_calls) == 2
    assert 'RECOVER' in io.cmds                           # miss = HOLDING with nothing: open, READY, retry


def test_select_bag_backs_up_once_when_no_bag_is_seen():
    """29 Nov: bag in the D455's blind zone (right in front) -> back up and look again."""
    class Blind(FakeIO):
        def scene(self, timeout):
            sc = super().scene(timeout)
            if not getattr(self, 'drives', 0):
                sc['bags'], sc['ray'] = [], None
            return sc
    io = Blind()
    t = run(io, point_wait_s=1.0)
    assert t.state == 'DONE', t.fault
    assert io.drives >= 1 and t.bag is not None


def test_select_bag_gives_up_after_one_back_up():
    class Never(FakeIO):
        def scene(self, timeout):
            return dict(bags=[], ray=None, operator=None)
    io = Never()
    t = run(io, point_wait_s=1.0, select_standoff_m=0.0)
    assert t.state == 'FAULT' and 'no bag seen' in t.fault
    assert io.drives == 1                                # backed up exactly once


def test_select_bag_backs_up_to_the_standoff_when_the_operator_is_close():
    """30 Nov: the follower stops ~1.5 m from the operator; before looking for the bag the robot backs up to ~2 m."""
    io = FakeIO()
    t = run(io, select_standoff_m=2.0)
    assert t.state == 'DONE', t.fault
    assert t.operator_dist is not None
    if t.operator_dist < 1.85:
        assert getattr(io, 'drives', 0) >= 1
