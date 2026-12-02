"""28 Nov: return-to-start tests (breadcrumbs, reverse-out, failure reasons, close enough).
Offline: fake IO, no ROS. Failures seen 27-28 Nov night: start >6 m away = off Nav2's 12 x 12 m
rolling global costmap (3x), boxed in by obstacles (1x), dead wheels after a USB drop (1x)."""
import math
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from wei_heng_bag_pickup_orchestrator.geometry import Pose2D  # noqa: E402
from wei_heng_bag_pickup_orchestrator.task_flow import (  # noqa: E402
    LINES, TaskFlow, TaskIO, classify_nav_failure, plan_return)

FAST = dict(stationary_s=0.1, nav_time_base_s=1, nav_time_per_m=0.1, time_limit_s=60,
            arrive_hold_s=0.3)


class WalkIO(TaskIO):
    """Following = the robot walks along `route` (list of x, y) at `speed` m/s.
    navigate() fails 'off_map' when the goal is >6 m from the robot in x or y (Nav2's rolling
    12 x 12 m global costmap), else it moves the robot there (unless told to fail)."""
    def __init__(self, route, speed=20.0, front=None, fail=None):
        self.route, self.speed = route, speed
        self.pose = Pose2D(route[0][0], route[0][1], 0.0)
        self.following = False
        self.t0 = None
        self.front = front                  # front_range() value
        self.fail = list(fail or [])        # reasons to fail the next navigate() calls with
        self.navs, self.drives, self.said, self.reason = [], [], [], None
        self.clears = 0

    def _walk(self):
        d = (time.monotonic() - self.t0) * self.speed
        for (ax, ay), (bx, by) in zip(self.route, self.route[1:]):
            seg = math.hypot(bx - ax, by - ay)
            if d <= seg:
                f = d / seg
                return Pose2D(ax + f * (bx - ax), ay + f * (by - ay), 0.0)
            d -= seg
        return Pose2D(self.route[-1][0], self.route[-1][1], 0.0)

    def robot_pose(self):
        if self.following:
            self.pose = self._walk()
        return self.pose

    def follower_start(self):
        self.following, self.t0 = True, time.monotonic()

    def follower_stop(self):
        if self.following:
            self.pose = self._walk()
        self.following = False

    def follower_alive(self):
        return True

    def follow_status(self):
        return 'following guest_1', time.monotonic()

    def navigate(self, pose, timeout, abort):
        self.navs.append((pose.x, pose.y))
        if self.fail:
            self.reason = self.fail.pop(0)
            return False
        if abs(pose.x - self.pose.x) > 6 or abs(pose.y - self.pose.y) > 6:
            self.reason = 'off_map'
            return False
        self.pose = Pose2D(pose.x, pose.y, pose.yaw)
        return True

    def nav_failure(self):
        return self.reason

    def drive(self, segments, abort, stop_at_front=None):
        self.drives.append(segments)
        for kind, a in segments:
            if kind == 'forward':
                self.pose = Pose2D(self.pose.x + a * math.cos(self.pose.yaw),
                                   self.pose.y + a * math.sin(self.pose.yaw), self.pose.yaw)
        self.front = None
        return True

    def front_range(self):
        return self.front

    def clear_costmaps(self):
        self.clears += 1

    def cancel_nav(self): pass
    def stop_base(self): pass
    def base_stationary(self, s): return True
    def base_moving(self): return False
    def announce(self, text): self.said.append(text)
    def publish_status(self, state, detail): pass


def nav_test(io, after=0.5, **p):
    key = threading.Event()
    threading.Timer(after, key.set).start()
    t = TaskFlow(io, None, dict(FAST, **p), log=lambda *_: None)
    t.run_nav_test(key)
    return t


def test_plan_return_hops_back_along_the_crumbs():
    path = [(0.0, 0.0)] + [(1.5 * k, 0.0) for k in range(1, 7)]       # walked 9 m along x
    goals = plan_return(path, (9.2, -0.4), 4.5)
    assert goals[-1] == (0.0, 0.0)
    cur = (9.2, -0.4)
    for g in goals:
        assert math.hypot(g[0] - cur[0], g[1] - cur[1]) <= 4.5 + 1e-9
        cur = g
    assert plan_return(path, (3.0, 0.0), 4.5) == [(0.0, 0.0)]        # close: straight home


def test_plan_return_follows_a_corner():
    """Walked 6 m along x then 6 m along y: never cut back across the corner's far side."""
    path = [(0.0, 0.0)] + [(1.5 * k, 0.0) for k in range(1, 5)] + [(6.0, 1.5 * k) for k in range(1, 5)]
    goals = plan_return(path, (6.0, 6.0), 4.5)
    assert goals[-1] == (0.0, 0.0) and len(goals) >= 3


def test_classify_nav_failure():
    assert classify_nav_failure(['The goal sent to the planner is off the global costmap. Planning will always fail to this goal.']) == 'off_map'
    assert classify_nav_failure(['No valid trajectories out of 419! ']) == 'blocked'
    assert classify_nav_failure(['Collision Ahead - Exiting DriveOnHeading']) == 'blocked'
    assert classify_nav_failure(['GridBased: failed to create plan with tolerance 1.00.']) == 'no_path'
    assert classify_nav_failure(['Goal succeeded']) is None


def test_far_return_uses_breadcrumbs_and_never_goes_off_map():
    """23:56 / 00:18 case: start 9 m away. Every goal now stays on the planner's map."""
    io = WalkIO([(0.0, 0.0), (9.0, 0.0), (9.0, -3.0)])
    t = nav_test(io)
    assert t.state == 'DONE', t.fault
    assert io.navs[-1] == (0.0, 0.0) and len(io.navs) >= 2
    assert io.reason is None                                   # no 'off_map' failure at all
    assert LINES['back_start'] in io.said


def test_boxed_in_at_the_start_of_the_return_backs_out_first():
    io = WalkIO([(0.0, 0.0), (3.0, 0.0)], front=0.4)
    t = nav_test(io)
    assert t.state == 'DONE', t.fault
    assert io.drives and io.drives[0][0][0] == 'forward' and io.drives[0][0][1] < 0
    assert LINES['make_way'] in io.said


def test_blocked_on_the_way_reverses_then_retries():
    io = WalkIO([(0.0, 0.0), (3.0, 0.0)], fail=['blocked'])
    t = nav_test(io)
    assert t.state == 'DONE', t.fault
    assert len(io.drives) == 1 and io.clears >= 2 and LINES['make_way'] in io.said


def test_dead_wheels_stop_quickly_and_say_so():
    io = WalkIO([(0.0, 0.0), (3.0, 0.0)], fail=['wheels'])
    t = nav_test(io)
    assert t.state == 'FAULT' and 'wheels' in t.fault
    assert LINES['wheels'] in io.said and len(io.navs) == 1


def test_close_enough_to_the_start_counts_as_back():
    class Stuck(WalkIO):
        def navigate(self, pose, timeout, abort):
            self.navs.append((pose.x, pose.y))
            self.pose = Pose2D(pose.x + 0.35, pose.y, 0.0)     # always stops 35 cm short
            self.reason = 'timeout'
            return False
    io = Stuck([(0.0, 0.0), (3.0, 0.0)])
    t = nav_test(io)
    assert t.state == 'DONE', t.fault


def test_unreachable_start_faults_after_the_tries():
    io = WalkIO([(0.0, 0.0), (3.0, 0.0)], fail=['no_path'] * 10)
    t = nav_test(io, nav_attempts=3)
    assert t.state == 'FAULT' and 'could not get back' in t.fault
    assert len(io.navs) == 3


def test_full_mission_return_unchanged_for_a_short_trip():
    """The real mission's RETURN still ends with a goal at the start pose."""
    io = WalkIO([(0.0, 0.0), (2.0, 0.0)])
    t = TaskFlow(io, None, dict(FAST), log=lambda *_: None)
    t.start_pose = Pose2D(0.0, 0.0, 0.3)
    io.pose = Pose2D(2.5, 0.5, 0.0)
    t.t0 = time.monotonic()
    t.return_home()
    assert io.navs == [(0.0, 0.0)]


def test_wheels_dead_watchdog():
    from collections import deque
    from types import SimpleNamespace
    from wei_heng_bag_pickup_orchestrator.help_me_carry_task import CoordinatorIO
    now = time.monotonic()
    cmds = deque((now - 6 + 0.1 * k, 0.2, 0.0) for k in range(60))        # Nav2 driving for 6 s
    moving = deque((now - 6 + 0.1 * k, 0.18, 0.0) for k in range(60))
    still = deque((now - 6 + 0.1 * k, 0.0, 0.0) for k in range(60))
    fake = lambda odom: SimpleNamespace(cmd_hist=cmds, rio=SimpleNamespace(nav=SimpleNamespace(odom=odom)))
    assert CoordinatorIO.wheels_dead(fake(moving)) is False
    assert CoordinatorIO.wheels_dead(fake(still)) is True                 # commanded, not moving
    assert CoordinatorIO.wheels_dead(fake(deque())) is True               # /odom gone (driver died)
    quiet = SimpleNamespace(cmd_hist=deque((now - 6 + 0.1 * k, 0.0, 0.0) for k in range(60)),
                            rio=SimpleNamespace(nav=SimpleNamespace(odom=still)))
    assert CoordinatorIO.wheels_dead(quiet) is False                      # Nav2 holding still: fine


# ---- 28 Nov: voice enrollment inside the nav test --------------------------------------------

def _coach(clock):
    from wei_heng_bag_pickup_orchestrator.enroll import EnrollCoach
    return EnrollCoach(need=10, clock=lambda: clock[0])


def _obs(people=1, tall=True, face=None, body=None, track=7):
    return dict(people=people, track=track, tall=tall, face=face, body=body,
                dot=lambda a, b: 1.0 if a == b else 0.0)


def test_enroll_asks_to_come_closer_until_face_is_30px():
    clock = [0.0]
    c = _coach(clock)
    assert c.step(_obs(people=0)) == ('nobody', False)
    assert c.step(_obs(tall=False)) == ('closer', False)
    assert c.step(_obs(face=None, body='b')) == ('face', False)       # the "30px" case
    clock[0] += 1.0
    assert c.step(_obs(face=None, body='b')) == (None, False)         # not repeated within 5 s
    clock[0] += 5.0
    assert c.step(_obs(face=None, body='b')) == ('face', False)       # ...but again after 5 s


def test_enroll_collects_10_distinct_samples_then_done():
    clock = [0.0]
    c = _coach(clock)
    keys = []
    for k in range(10):
        clock[0] += 0.6
        keys.append(c.step(_obs(face='f%d' % k, body='b%d' % k)))
    assert keys[0] == ('begin', False) and ('half', False) in keys and keys[-1] == ('done', True)
    assert len(c.face) == 10 and len(c.body) == 10


def test_enroll_skips_same_view_and_respects_sample_gap():
    clock = [0.0]
    c = _coach(clock)
    c.step(_obs(face='f', body='b'))
    clock[0] += 0.2
    assert c.step(_obs(face='g', body='b')) == (None, False)          # < 0.55 s since last sample
    clock[0] += 0.6
    assert c.step(_obs(face='f', body='b')) == ('similar', False)     # duplicate view
    assert len(c.face) == 1


def test_wipe_gallery(tmp_path):
    from wei_heng_bag_pickup_orchestrator.enroll import wipe_gallery
    g = tmp_path / 'guest_gallery.json'
    g.write_text('{}')
    wipe_gallery(g, lambda *_: None)
    assert not g.exists()
    wipe_gallery(g, lambda *_: None)                                    # already gone: fine


def test_mission_enroll_wipes_the_old_gallery_first(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from wei_heng_bag_pickup_orchestrator import enroll as E
    from wei_heng_bag_pickup_orchestrator.help_me_carry_task import CoordinatorIO
    g = tmp_path / 'guest_gallery.json'
    g.write_text('{"old": "operator"}')
    seen = {}

    def fake_enroll(frame_fn, say, log, gallery, root, **kw):
        seen['existed_when_enrolling'] = Path(gallery).exists()
        return True
    monkeypatch.setattr(E, 'enroll', fake_enroll)
    io = SimpleNamespace(GALLERY=g, guest='guest_1', announce=lambda t: None, nav=SimpleNamespace(color=None),
                         _frames=lambda: None)
    io.wipe_gallery = lambda: CoordinatorIO.wipe_gallery(io)
    assert CoordinatorIO.enroll(io, threading.Event()) is True
    assert seen['existed_when_enrolling'] is False


def test_enroll_takes_the_clearly_nearest_person_among_several():
    """29 Nov (user): the enrollment takes the CLOSEST person. Several people are only a problem
    when nobody is clearly the nearest."""
    clock = [0.0]
    c = _coach(clock)
    o = _obs(people=3, face='f0', body='b0')
    o['ratio'] = 2.0                                    # nearest box twice as tall as the next
    assert c.step(o) == ('begin', False)                # enrolled, no 'many'
    clock = [0.0]
    c2 = _coach(clock)
    o2 = _obs(people=2, face='f0', body='b0')
    o2['ratio'] = 1.1                                   # two people at about the same distance
    assert c2.step(o2) == ('many', False)
