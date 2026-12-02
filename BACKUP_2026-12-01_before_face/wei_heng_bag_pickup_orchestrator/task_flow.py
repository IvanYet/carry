"""Help Me Carry (RoboCup@Home 2025.1 order) task flow. No ROS here: everything goes
through `io` (see TaskIO), so the whole flow runs against fakes in tests.

  ARM_START -> ENROLL -> ARM_READY -> SAVE_START -> FOLLOW -> STOP_FOLLOW -> SELECT_BAG -> ANNOUNCE -> APPROACH
  -> PICKUP (one retry) -> RETURN -> PLACE -> DONE      (FAULT on anything unsafe)

Rules kept everywhere:
* the follower and the friend's arm code are only started/stopped/read, never changed;
* the arm moves only when the base is stopped with no Nav2 goal; if the base moves
  during an arm motion, the arm gets STOP (axes stop, gripper unchanged);
* the bag is never dropped on purpose: a FAULT keeps holding it.
"""
import math
import re
import time

from . import arm_checks as ac
from .geometry import ArmMount, Pose2D, diff_drive_segments, pickup_goal, staging_goal
from .pointing import choose_bag, nearest_bag

DEFAULTS = dict(
    time_limit_s=300.0,
    arm_start_timeout_s=300.0,
    arrive_hold_s=3.0,          # follower must report 'holding' this long = arrived at the car
    min_follow_m=1.0,           # ...and the robot must have travelled this far from the start
                                # (27 Nov: a 'too close' hold at the start counted as arrival)
    point_wait_s=20.0,          # wait this long for a pointing gesture at the car
    confirm_point_s=1.5,        # pointing at the same bag must stay detected this long
    point_sample_s=0.8,         # one pointing check about this often
    staging_distance=1.0,       # Nav2 leg ends this far from the bag
    final_approach_max_m=1.4,
    bag_refine_radius_m=0.40,   # re-detected bag must be this close to the chosen one
    bag_half_depth_m=0.02,      # LiDAR stop: bag front = wanted bag middle - this (28 Nov: 0.07 -> 0.02,
                                # robot stopped 5-6 cm too close, gripper reached past the bag)
    lineup_m=0.50,              # parallel approach: line up on the bag face normal this far back
    reverse_m=0.40,             # back up this much at the car before measuring the bag face
    face_agree_deg=25.0,        # a re-measured face must agree with the first within this
    max_correction_m=0.40,      # bigger line-up corrections are skipped (bad re-measure), not faulted
    max_drive_m=2.0,            # own straight-line drives longer than this are refused
    pickup_timeout_s=420.0,
    ready_timeout_s=180.0,      # HOME -> READY at the bag
    retry_min_time_left_s=100.0,
    nav_timeout_s=120.0,
    stationary_s=1.0,
    # 28 Nov: return to the start (last night 3 of 5 returns failed: the start was >6 m away =
    # outside Nav2's 12 x 12 m rolling global costmap; one boxed in; one with dead wheels).
    crumb_m=1.5,                # breadcrumb every this far while following
    hop_m=4.5,                  # each return goal at most this far (costmap half-width is 6 m)
    reverse_out_m=0.6,          # back out straight this far when boxed in
    reverse_out_tries=3,
    front_clear_m=0.7,          # something closer than this ahead at the start of the return -> back out first
    close_enough_m=0.5,         # final goal: this close to the start counts as arrived
    waypoint_close_m=0.8,       # breadcrumb goals: this close is good enough to go on
    nav_time_base_s=30.0,       # per-goal Nav2 time = base + per_m * distance
    nav_time_per_m=20.0,
    nav_attempts=3,             # tries per return goal (each try reacts to the failure reason)
    select_back_m=0.6,          # SELECT_BAG: back up this much when no bag is seen, then look again
    carry_box=False,            # 30 Nov (user): while carrying, the Nav2 footprint = a rectangle reaching carry_box_front_m past the front
    carry_box_front_m=0.30,     # 30 Nov: 0.58 -> 0.30 (the 1.08 m footprint spun the robot in place next to a wall, arm out)
    point_gap_s=0.8,            # 30 Nov (user): a pointing gap shorter than this does not restart the confirmation
    _carry_box_front_m_old=0.58,     # (so the arm / bag in front is avoided); the normal footprint comes back after the release
    select_standoff_m=2.0,      # 30 Nov (user): at the car, if the operator is closer than this (m), back up so the camera sees
    select_standoff_max_back_m=0.8,   # the whole person and the bags (LiDAR checks behind); never more than this
    arrive_bag_conf=0.3,        # 30 Nov (user): 'at the car' = operator stopped AND a trained paper_bag is seen
    arrive_bag_range_m=3.5,     # (D455, this confidence, within this range); no bag seen = keep waiting
    arrive_bag_check_s=1.0,     # how often the bag check runs while the operator is stopped
    release_in_place=False,     # 30 Nov (user, test logic): after the pickup lower + release the bag WHERE IT
                                # WAS PICKED UP, then drive back to the start empty (default: carry it back)
)


# Everything the robot says, hardcoded (no LLM). Rulebook 2025 5.1: tell the operator when
# ready to follow; say/show which bag. Lost operator -> ask for a WAVE (natural, -50), never
# ask them to come back (-150) or to touch the robot (-200).
LINES = dict(
    ready='Hello! I am ready to follow you. Please walk to the car.',
    lost='I lost you. Please wave at me.',
    found='I see you again. I am following you.',
    arm_homing='Please wait. My arm is starting up first, then I will learn what you look like.',
    no_bags='I cannot see the bags yet. Please walk to the bags and stop next to them.',
    point='Are we at the car? Please stand where I can see all of you, and point at the bag you want me to carry.',
    point_again='I could not see where you pointed. Please point again with your arm straight.',
    no_point='I could not see you pointing, so I will take the bag closest to you.',
    hold_point='I see you pointing. Please hold still.',
    bag='You pointed at {where}. I will pick it up.',
    bag_nearest='I will pick up {where}.',
    clear_path='I am driving to the bag. Please stay clear of my path.',
    arm_moving='Please step back. My arm is moving.',
    retry='I missed the bag. I will try again.',
    got_it='I have your bag.',
    gave_up='Sorry, I could not pick up the bag.',
    returning='I am taking your bag back to the starting point.',
    returning_empty='I am going back to the starting point.',
    make_way='Please make way. I am reversing.',
    wheels='I have a problem with my wheels. Please help me.',
    back_start='I am back at the starting point.',
    placing='We are back at the starting point. I am putting your bag down.',
    done='Here is your bag. Thank you!',
    fault='I have stopped for safety.',
)
ORDINALS = ('first', 'second', 'third', 'fourth', 'fifth')
ARM_OK = ('HOMED', 'IDLE')     # arm server ready: folded at HOME, or already at READY


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def plan_return(path, here, hop):
    """28 Nov: breadcrumb return. `path` = [start, crumb1, crumb2, ...] (oldest first, map
    x/y), `here` = robot x/y. Returns the goals back to the start, each within `hop` of the
    previous one where the crumbs allow, always moving back along the path (never forward),
    ending exactly at the start."""
    goals, cur, idx = [], here, len(path)
    while True:
        if _dist(cur, path[0]) <= hop:
            goals.append(path[0])
            return goals
        cands = [k for k in range(1, idx) if _dist(path[k], cur) <= hop]
        k = min(cands) if cands else idx - 1      # farthest back still in reach, else the next crumb
        if k <= 0:
            goals.append(path[0])
            return goals
        goals.append(path[k])
        cur, idx = path[k], k


NAV_FAILURES = (
    ('off_map', ('off the global costmap',)),
    ('blocked', ('No valid trajectories', 'Hits Obstacle', 'Collision Ahead', 'Failed to make progress')),
    ('no_path', ('failed to create plan', 'failed to generate a valid path', 'Failed to create a plan')),
)


def classify_nav_failure(messages):
    """Nav2 log lines seen during one goal -> 'off_map' | 'blocked' | 'no_path' | None.
    (Humble's NavigateToPose result carries no error code, so the reason comes from /rosout.)"""
    for reason, keys in NAV_FAILURES:
        if any(k.lower() in m.lower() for m in messages for k in keys):
            return reason
    return None


def describe_bag(bags, chosen, robot):
    """Which bag, in words, as seen from the robot (y > 0 = robot's left)."""
    if len(bags) <= 1 or robot is None:
        return 'the bag in front of me'
    order = sorted(bags, key=lambda b: -robot.inverse_apply(b[0], b[1])[1])   # left -> right
    i = min(range(len(order)), key=lambda k: math.hypot(order[k][0] - chosen[0], order[k][1] - chosen[1]))
    if len(order) == 2:
        return 'the bag on my left' if i == 0 else 'the bag on my right'
    if i == 0:
        return 'the bag on my far left'
    if i == len(order) - 1:
        return 'the bag on my far right'
    return 'the %s bag from my left' % ORDINALS[min(i, len(ORDINALS) - 1)]


class TaskFault(Exception):
    pass


class TaskIO:
    """Implemented by the ROS coordinator node; faked in tests."""
    def arm_start(self): raise NotImplementedError
    def arm_cmd(self, cmd): raise NotImplementedError
    def arm_state(self): raise NotImplementedError            # dict with 'seq', 'state', ...
    def follower_start(self): raise NotImplementedError
    def follower_stop(self): raise NotImplementedError
    def follower_alive(self): raise NotImplementedError
    def follow_status(self): raise NotImplementedError        # (text, monotonic receive time)
    def robot_pose(self): raise NotImplementedError           # Pose2D in map or None
    def scene(self, timeout): raise NotImplementedError       # dict(bags=[(x,y)], ray=..|None, operator=(x,y)|None)
    def navigate(self, pose, timeout, abort): raise NotImplementedError
    def cancel_nav(self): raise NotImplementedError
    def stop_base(self): raise NotImplementedError
    def base_stationary(self, seconds): raise NotImplementedError
    def base_moving(self): raise NotImplementedError
    def drive(self, segments, abort, stop_at_front=None): raise NotImplementedError
    def announce(self, text): raise NotImplementedError
    def bag_face(self, near_xy, timeout): return None      # optional: (bag_xy, normal_yaw) in map
    def bags_base(self, timeout): return []                # optional: bags (x, y) in base_footprint
    def front_range(self): return None                     # optional: nearest LiDAR range ahead (m)
    def enroll(self, abort): return True                   # optional: wipe gallery + learn the operator
    # 29 Nov: far pickup = D455 finds the POINTED bag -> drive to a look spot -> arm camera ->
    # blind nudge -> grab. The LiDAR is mounted higher than the bag, so the old LiDAR-stop
    # approach cannot work; when this is available it replaces APPROACH + the old PICKUP.
    def far_pickup_available(self): return False
    def far_pickup(self, bag_map_xy, abort): raise NotImplementedError   # -> arm state dict
    def clear_costmaps(self): pass                         # optional: clear Nav2 costmaps
    def nav_failure(self): return None                     # optional: why the last navigate() failed
    def publish_status(self, state, detail): raise NotImplementedError


class TaskFlow:
    def __init__(self, io, mount, params=None, log=print, abort=None, clock=time.monotonic):
        self.io = io
        self.p = dict(DEFAULTS)
        self.p.update(params or {})
        self.mount = mount               # ArmMount (measured with the calibration tool) or None
        self.log = log
        self.clock = clock
        self.abort = abort
        self.state = 'IDLE'
        self.trail = []
        self.fault = None
        self.start_pose = None
        self.bag = None
        self.bags_seen = []
        self.pointed = False
        self.holding = False
        self.delivered = False
        self.operator_dist = None
        self.box_on = False
        self.t0 = None
        self.crumbs = []                 # 28 Nov: (x, y) on the map every crumb_m while following
        self.return_key = None           # nav test: an Event; when set, following ends
        self._select_retried = False     # 29 Nov: SELECT_BAG backs up and retries once
        self.return_log = []

    # ------------------------------------------------------------ helpers
    def _enter(self, state, detail=''):
        self.state = state
        self.trail.append(state)
        self.log('[help_me_carry] %s %s' % (state, detail))
        self.io.publish_status(state, detail)

    def _say(self, key, **kw):
        try:
            self.io.announce(LINES[key].format(**kw))
        except Exception as exc:          # talking must never break the task
            self.log('[help_me_carry] say failed: %r' % exc)

    def _check(self):
        if self.abort is not None and self.abort.is_set():
            raise TaskFault('stop requested')

    def time_left(self):
        return self.p['time_limit_s'] - (self.clock() - self.t0)

    def _wait(self, cond, timeout, what, poll=0.1):
        end = self.clock() + timeout
        while self.clock() < end:
            self._check()
            v = cond()
            if v:
                return v
            time.sleep(poll)
        raise TaskFault('timeout waiting for ' + what)

    def _arm(self, cmd, done_states, timeout, guard_base=False):
        """Send an arm-server command and wait until its state file moves on to one of
        `done_states`. Stops the arm if the base moves while guard_base is set."""
        seq0 = self.io.arm_state().get('seq', 0)
        self.io.arm_cmd(cmd)
        end = self.clock() + timeout
        while self.clock() < end:
            if self.abort is not None and self.abort.is_set():
                self.io.arm_cmd('STOP')
                raise TaskFault('stop requested during arm ' + cmd)
            st = self.io.arm_state()
            if st.get('seq', 0) > seq0 and st.get('state') in done_states:
                return st
            if st.get('seq', 0) > seq0 and st.get('state') == 'FAULT':
                raise TaskFault('arm fault during %s: %s' % (cmd, st.get('detail')))
            if guard_base and self.io.base_moving():
                self.io.arm_cmd('STOP')
                raise TaskFault('base moved during arm ' + cmd)
            time.sleep(0.2)
        self.io.arm_cmd('STOP')
        raise TaskFault('arm %s timed out' % cmd)

    def _base_still(self):
        self.io.cancel_nav()
        self.io.stop_base()
        self._wait(lambda: self.io.base_stationary(self.p['stationary_s']), 10, 'base to stop')

    # ------------------------------------------------------------ run
    def run(self):
        steps = [('ARM_START', self.s_arm_start), ('ENROLL', self.s_enroll),
                 ('ARM_READY', self.s_arm_ready), ('SAVE_START', self.s_save_start),
                 ('FOLLOW', self.s_follow), ('STOP_FOLLOW', self.s_stop_follow),
                 ('SELECT_BAG', self.s_select_bag), ('ANNOUNCE', self.s_announce),
                 ('APPROACH', self.s_approach), ('PICKUP', self.s_pickup),
                 ] + ([('PLACE', self.s_place), ('RETURN', self.s_return)] if self.p.get('release_in_place')
                       else [('RETURN', self.s_return), ('PLACE', self.s_place)])
        try:
            for name, fn in steps:
                self._check()
                self._enter(name)
                fn()
            self._enter('DONE', ('bag released where it was picked up, robot back at the start'
                                if self.p.get('release_in_place') else 'bag delivered to the start')
                        if self.delivered else 'returned without the bag')
        except TaskFault as exc:
            self._fail(str(exc))
        except Exception as exc:          # a bug must still end safe
            self._fail('internal error: %r' % exc)
        self._carry_box(False)             # never leave the big footprint on
        return self.state

    def _fail(self, reason):
        self.fault = reason
        for fn in (self.io.follower_stop, self.io.cancel_nav, self.io.stop_base):
            try:
                fn()
            except Exception:
                pass
        # The arm keeps whatever it holds; no automatic release or re-homing.
        self._enter('FAULT', reason)
        self._say('fault')

    # ------------------------------------------------------------ states
    def s_arm_start(self):
        if self.mount is None:
            raise TaskFault('arm mount not calibrated: run the calibration first (never the nav URDF)')
        # 27 Nov (user): the arm stays folded at HOME ('HOMED') while following / driving;
        # it goes to READY only at the bag (s_pickup). IDLE (already at READY) is fine too.
        # 28 Nov: only START the arm server here; it homes while the operator is enrolled
        # (ENROLL), and ARM_READY waits for it afterwards.
        if self.io.arm_state().get('state') not in ARM_OK:
            self.io.arm_start()
            # 30 Nov (user): SEQUENTIAL - the moving arm blocks the D455 view, so the arm homes and
            # folds FIRST; only then is the operator enrolled
            self._say('arm_homing')
            self._wait(lambda: self.io.arm_state().get('state') in ARM_OK + ('FAULT',),
                       self.p['arm_start_timeout_s'], 'arm server to home')
            if self.io.arm_state().get('state') not in ARM_OK:
                raise TaskFault('arm server not ready: %s' % self.io.arm_state().get('detail'))

    def s_enroll(self):
        """28 Nov (user): wipe the old gallery and learn the operator again before every task."""
        if not self.io.enroll(self.abort):
            self._check()
            raise TaskFault('enrollment failed: the operator could not be learned')

    def s_arm_ready(self):
        self._wait(lambda: self.io.arm_state().get('state') in ARM_OK + ('FAULT',),
                   self.p['arm_start_timeout_s'], 'arm server to be ready')
        if self.io.arm_state().get('state') not in ARM_OK:
            raise TaskFault('arm server not ready: %s' % self.io.arm_state().get('detail'))

    def s_save_start(self):
        self.start_pose = self._wait(self.io.robot_pose, 10, 'robot pose on the map')
        self.t0 = self.clock()       # the 5-minute task clock starts when following starts

    def _bags_seen_now(self):
        """Trained paper_bag(s) in the D455 view, checked at most every arrive_bag_check_s.
        None = the IO cannot check (offline fakes): do not block. 30 Nov (user)."""
        fn = getattr(self.io, 'bags_visible', None)
        if fn is None:
            return None
        now = self.clock()
        if now - getattr(self, '_bag_check_t', -1e9) < self.p['arrive_bag_check_s']:
            return getattr(self, '_bag_check_n', 0)
        self._bag_check_t = now
        try:
            self._bag_check_n = int(fn(self.p['arrive_bag_conf'], self.p['arrive_bag_range_m']))
        except Exception as exc:
            self.log('[help_me_carry] bag check failed: %r' % exc)
            return None
        return self._bag_check_n

    def s_follow(self):
        self.io.follower_start()
        self._say('ready')
        holding_since = None
        lost = False
        bag_warned = False
        while True:
            self._check()
            if self.time_left() <= 0:
                raise TaskFault('time limit reached while following')
            if not self.io.follower_alive():
                raise TaskFault('follower stopped unexpectedly')
            text, rx = self.io.follow_status()
            fresh = rx is not None and self.clock() - rx < 1.5
            # follower's own status text (read only): '...; stopped, waiting for the same guest'
            if fresh and not lost and 'waiting for the same guest' in text:
                lost = True
                self._say('lost')
            elif fresh and lost and (text.startswith('following') or text.startswith('holding')):
                lost = False
                self._say('found')
            pose = self.io.robot_pose()
            if pose is not None:
                self._crumb(pose)
            if self.return_key is not None:          # nav test: only the key ends following
                if self.return_key.is_set():
                    self.log('[help_me_carry] return key pressed (%d breadcrumbs)' % len(self.crumbs))
                    return
                time.sleep(0.1)
                continue
            travelled = (math.hypot(pose.x - self.start_pose.x, pose.y - self.start_pose.y)
                         if pose is not None else 0.0)
            if (fresh and text.startswith('holding') and 'too close' not in text
                    and travelled >= self.p['min_follow_m']):
                holding_since = holding_since or self.clock()
                if self.clock() - holding_since >= self.p['arrive_hold_s']:
                    seen = self._bags_seen_now()
                    if seen is None or seen > 0:
                        mm = re.search(r'at ([0-9.]+) m', text or '')
                        self.operator_dist = float(mm.group(1)) if mm else None
                        self.log('[help_me_carry] operator stopped: %s%s'
                                 % (text, '' if seen is None else ' (%d trained bag(s) in view)' % seen))
                        return
                    if not bag_warned:
                        bag_warned = True
                        self.log('[help_me_carry] operator stopped but no trained bag in view: not at the car yet')
                        self._say('no_bags')
            else:
                holding_since = None
            time.sleep(0.1)

    def _crumb(self, pose):
        last = self.crumbs[-1] if self.crumbs else (self.start_pose.x, self.start_pose.y)
        if _dist((pose.x, pose.y), last) >= self.p['crumb_m']:
            self.crumbs.append((pose.x, pose.y))

    def s_stop_follow(self):
        self.io.follower_stop()
        self._base_still()

    def _standoff(self):
        """30 Nov (user): the follower stops ~1.5 m from the operator, who stands at the bags: back up to ~2 m so
        the D455 sees the whole person (pointing) and the whole bags, before looking for the bag."""
        d, want = self.operator_dist, self.p['select_standoff_m']
        if d is None or d >= want - 0.15:
            return
        back = min(self.p['select_standoff_max_back_m'], want - d)
        self.log('[help_me_carry] operator %.2f m away: backing up %.2f m to see the person and the bags' % (d, back))
        try:
            self.io.drive([('forward', -back)], self.abort)
            self._base_still()
        except Exception as exc:
            self._check()
            self.log('[help_me_carry] stand-off back-up failed: %r' % exc)

    def s_select_bag(self):
        self._standoff()
        self._say('point')
        t_start = self.clock()
        end = t_start + self.p['point_wait_s']
        last = None
        votes = {}
        asked_again = False
        while self.clock() < end:
            self._check()
            if not asked_again and self.clock() - t_start > self.p['point_wait_s'] / 2:
                asked_again = True
                self._say('point_again')
            sc = self.io.scene(self.p['point_sample_s'])
            # 27 Nov: remember the scene with the MOST bags (not just the last one: the operator
            # standing in front of a bag in the final frame gave 'no bag seen at the car')
            if sc.get('bags') and (last is None or len(sc['bags']) >= len(last.get('bags') or [])):
                last = sc
            # 2-D image pointing (primary). CONFIRMATION: the pointing at the SAME bag must stay
            # detected for confirm_point_s (2.5 s); any gap or a different bag restarts the clock.
            j = sc.get('pointed')
            info = sc.get('point_info') or {}
            now = self.clock()
            if j is not None:
                votes['last_hit'] = now
                if votes.get('bag') is not None and self._same_bag(votes['bag'], sc['bags'][j]):
                    held = now - votes['since']
                    if held >= self.p['confirm_point_s']:
                        self.bag = sc['bags'][j]
                        self.bags_seen = list(sc['bags'])
                        self.pointed = True
                        self.log('[help_me_carry] pointed bag %d of %d CONFIRMED after %.1f s '
                                 '(%s arm, %.0f deg off, image check)'
                                 % (j + 1, len(sc['bags']), held, info.get('side'), info.get('angle') or 0))
                        return
                else:
                    votes['bag'], votes['since'] = sc['bags'][j], now
                    self.log('[help_me_carry] pointing at bag %d seen: hold for %.1f s to confirm'
                             % (j + 1, self.p['confirm_point_s']))
                    if not votes.get('told'):
                        votes['told'] = True
                        self._say('hold_point')
            else:
                if not (votes.get('bag') is not None and now - votes.get('last_hit', now) <= self.p['point_gap_s']):
                    votes['bag'] = None           # a short gap keeps the confirmation running (30 Nov, user)
                if info.get('why'):
                    self.log('[help_me_carry] pointing: %s' % info['why'])
            # old 3-D ray: only when the 2-D check is not available (offline fakes)
            if 'point_info' not in sc and sc.get('bags') and sc.get('ray'):
                i, ang = choose_bag(sc['bags'], sc['ray'])
                if i is not None:
                    self.bag = sc['bags'][i]
                    self.bags_seen = list(sc['bags'])
                    self.pointed = True
                    self.log('[help_me_carry] pointed bag %d of %d (%.0f deg off the pointing line)'
                             % (i + 1, len(sc['bags']), ang))
                    return
        if last and last.get('bags'):
            i = nearest_bag(last['bags'], last.get('operator'))
            if i is None:
                i = 0
            self.bag = last['bags'][i]
            self.bags_seen = list(last['bags'])
            self.log('[help_me_carry] no clear pointing: taking the bag nearest the operator')
            self._say('no_point')
            return
        if not self._select_retried:
            # 29 Nov: a bag right in front of the robot is in the D455's blind zone (too close and
            # low for the mast camera). Back up (the drive checks behind with the LiDAR) and look
            # again once, like the far pickup does.
            self._select_retried = True
            self.log('[help_me_carry] no bag seen: backing up %.1f m and looking again' % self.p['select_back_m'])
            self.io.drive([('forward', -self.p['select_back_m'])], self.abort)
            self._base_still()
            return self.s_select_bag()
        raise TaskFault('no bag seen at the car')

    def _same_bag(self, a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1]) <= self.p['bag_refine_radius_m']

    def s_announce(self):
        where = describe_bag(self.bags_seen, self.bag, self.io.robot_pose())
        self.log('[help_me_carry] chosen bag at map (%.2f, %.2f) = %s' % (self.bag[0], self.bag[1], where))
        self._say('bag' if self.pointed else 'bag_nearest', where=where)

    def s_approach(self):
        """28 Nov (user): arrive PARALLEL to the bag's face.
          1) back up a little (room to manoeuvre; the D455 sees the whole bag)
          2) D455 fits the bag's front face (position + direction)
          3) go to a line-up point on the face normal (own drive if close, else Nav2)
          4) re-measure from there and correct the line-up
          5) drive straight in; the LiDAR stops us at the bag; small turn to face it
        Falls back to the old line-of-sight approach when the face cannot be measured."""
        if self.io.far_pickup_available():
            self.log('[help_me_carry] approach: done by the far pickup (D455 -> look spot -> arm camera)')
            return
        desired = self.mount.arm_to_base(ac.REFERENCE_MID[0], ac.REFERENCE_MID[1])
        front_stop = math.hypot(desired[0], desired[1]) - self.p['bag_half_depth_m']
        self._say('clear_path')
        # 1) back up
        if self.p['reverse_m'] > 0:
            if self.io.drive([('forward', -self.p['reverse_m'])], self.abort):
                self.log('[help_me_carry] backed up %.2f m to see the bag' % self.p['reverse_m'])
            else:
                self.log('[help_me_carry] could not back up (%s): continuing'
                         % (getattr(self.io, 'drive_fail', None) or 'unknown'))
            self._base_still()
        # 2) measure the face
        heading = self._measure_face(tries=3)
        if heading is None:
            self._approach_line_of_sight(desired, front_stop)
            return
        # 3) line up on the face normal
        robot = self._wait(self.io.robot_pose, 5, 'robot pose')
        pre = self._lineup_pose(desired, heading, robot)
        if math.hypot(pre.x - robot.x, pre.y - robot.y) > self.p['final_approach_max_m']:
            if not self.io.navigate(pre, self.p['nav_timeout_s'], self.abort):
                self.log('[help_me_carry] Nav2 could not reach the line-up pose: approaching from here')
        else:
            self._drive_to(robot, pre, None, 'line-up')
        self._base_still()
        # 4) re-measure from closer and correct
        bag_before = self.bag
        h2 = self._measure_face(tries=2)
        if h2 is not None:
            dh = abs(math.atan2(math.sin(h2 - heading), math.cos(h2 - heading)))
            if dh > math.radians(self.p['face_agree_deg']):
                # 28 Nov: from the new angle the fit can catch the bag's NARROW side (11 -> 90 deg
                # seen live). Keep the first measurement instead of driving around the bag.
                self.log('[help_me_carry] re-measured face disagrees by %.0f deg: keeping the first one'
                         % math.degrees(dh))
                self.bag = bag_before
            else:
                heading = h2
                robot = self._wait(self.io.robot_pose, 5, 'robot pose')
                pre = self._lineup_pose(desired, heading, robot)
                dxy = math.hypot(pre.x - robot.x, pre.y - robot.y)
                dyaw = abs(math.atan2(math.sin(pre.yaw - robot.yaw), math.cos(pre.yaw - robot.yaw)))
                if dxy > self.p['max_correction_m']:
                    self.log('[help_me_carry] line-up correction %.2f m too big: skipped' % dxy)
                elif dxy > 0.05 or dyaw > math.radians(4):
                    self.log('[help_me_carry] correcting line-up by %.2f m / %.0f deg' % (dxy, math.degrees(dyaw)))
                    self._drive_to(robot, pre, None, 'line-up correction')
                    self._base_still()
        # 5) straight in, LiDAR stop, small turn to face
        robot = self._wait(self.io.robot_pose, 5, 'robot pose')
        goal = pickup_goal(self.bag, robot, desired, heading=heading)
        self._drive_to(robot, goal, front_stop, 'final approach')
        fr = getattr(self.io, 'stopped_at_front', None)
        self.log('[help_me_carry] final approach done%s' % (
            ' (LiDAR: bag front at %.2f m, wanted %.2f m)' % (fr, front_stop) if fr else ' (full planned drive)'))
        self._base_still()
        self._turn_to_face(desired)

    def _measure_face(self, tries):
        """D455 face fit of the chosen bag -> approach heading (robot -> bag), or None."""
        for k in range(tries):
            self._check()
            face = self.io.bag_face(self.bag, 2.5)
            if face is not None:
                self.bag, normal_yaw = face
                heading = math.atan2(-math.sin(normal_yaw), -math.cos(normal_yaw))
                self.log('[help_me_carry] bag face measured: bag at (%.2f, %.2f), approach heading %.0f deg'
                         % (self.bag[0], self.bag[1], math.degrees(heading)))
                return heading
        self.log('[help_me_carry] bag face not measured after %d tries' % tries)
        return None

    def _lineup_pose(self, desired, heading, robot):
        goal = pickup_goal(self.bag, robot, desired, heading=heading)
        return Pose2D(goal.x - self.p['lineup_m'] * math.cos(heading),
                      goal.y - self.p['lineup_m'] * math.sin(heading), goal.yaw)

    def _approach_line_of_sight(self, desired, front_stop):
        """Old approach (no face measurement): Nav2 to a staging point, re-detect, drive in."""
        self.log('[help_me_carry] approaching along the line of sight')
        robot = self._wait(self.io.robot_pose, 5, 'robot pose')
        stage = staging_goal(self.bag, robot, self.p['staging_distance'])
        if math.hypot(stage.x - robot.x, stage.y - robot.y) > 0.10:
            if not self.io.navigate(stage, self.p['nav_timeout_s'], self.abort):
                raise TaskFault('Nav2 could not reach the bag staging pose')
            self._base_still()
        sc = self.io.scene(3.0)
        near = [b for b in sc.get('bags', []) if math.hypot(b[0] - self.bag[0], b[1] - self.bag[1])
                <= self.p['bag_refine_radius_m']]
        if near:
            self.bag = min(near, key=lambda b: math.hypot(b[0] - self.bag[0], b[1] - self.bag[1]))
        robot = self._wait(self.io.robot_pose, 5, 'robot pose')
        goal = pickup_goal(self.bag, robot, desired)
        self._drive_to(robot, goal, front_stop, 'final approach')
        fr = getattr(self.io, 'stopped_at_front', None)
        self.log('[help_me_carry] final approach done%s' % (
            ' (LiDAR: bag front at %.2f m, wanted %.2f m)' % (fr, front_stop) if fr else ' (full planned drive)'))
        self._base_still()
        self._turn_to_face(desired)

    def _turn_to_face(self, desired):
        """Turn in place so the D455 sees the bag where the arm wants it (left/right)."""
        bags = self.io.bags_base(1.5)
        if not bags:
            return
        bx, by = min(bags, key=lambda b: math.hypot(b[0] - desired[0], b[1] - desired[1]))
        err = math.atan2(by, bx) - math.atan2(desired[1], desired[0])
        err = math.atan2(math.sin(err), math.cos(err))
        if math.radians(2) < abs(err) < math.radians(30):
            self.log('[help_me_carry] turning %.1f deg to face the bag' % math.degrees(err))
            self.io.drive([('rotate', err)], self.abort)
            self._base_still()

    def _drive_to(self, robot, goal, front_stop, what):
        dx, dy = robot.inverse_apply(goal.x, goal.y)
        dyaw = math.atan2(math.sin(goal.yaw - robot.yaw), math.cos(goal.yaw - robot.yaw))
        if math.hypot(dx, dy) > self.p['max_drive_m']:
            raise TaskFault('%s too long (%.2f m)' % (what, math.hypot(dx, dy)))
        if not self.io.drive(diff_drive_segments(dx, dy, dyaw), self.abort, stop_at_front=front_stop):
            raise TaskFault('%s drive failed: %s' % (what, getattr(self.io, 'drive_fail', None) or 'unknown'))

    def _pickup_far(self):
        """29 Nov: pick the POINTED bag with the far pickup (two attempts). A failed attempt
        leaves the arm folded or at READY; the next one folds it first (READY before HOME)."""
        for attempt in (1, 2):
            self._base_still()
            st = self.io.far_pickup(self.bag, self.abort)
            self._check()
            if st.get('state') == 'HOLDING' and st.get('result') != 'miss':
                self.holding = True
                self.log('[help_me_carry] holding the bag (grip check: %s)' % st.get('result'))
                self._say('got_it')
                return
            self.log('[help_me_carry] far pickup attempt %d failed: %s'
                     % (attempt, (st.get('state'), st.get('result'), st.get('detail'))))
            if st.get('state') == 'HOLDING':          # closed on nothing: open + back to READY
                self._arm('RECOVER', ('IDLE',), 240)
            if attempt == 2 or self.time_left() < self.p['retry_min_time_left_s']:
                self.log('[help_me_carry] giving up the bag; folding the arm, returning to start')
                self._say('gave_up')
                if self.io.arm_state().get('state') != 'HOMED':
                    # never drive with the (empty) arm unfolded: HOME first
                    self._arm('HOME', ('HOMED',), self.p['ready_timeout_s'], guard_base=True)
                return
            self._say('retry')

    def s_pickup(self):
        if self.io.far_pickup_available():
            return self._pickup_far()
        for attempt in (1, 2):
            self._base_still()
            if attempt == 1:
                self._say('arm_moving')
                if self.io.arm_state().get('state') == 'HOMED':
                    # base is stopped next to the bag: only now unfold HOME -> READY
                    self._arm('READY', ('IDLE',), self.p['ready_timeout_s'], guard_base=True)
            st = self._arm('PICKUP', ('HOLDING', 'IDLE'), self.p['pickup_timeout_s'], guard_base=True)
            if st['state'] == 'HOLDING' and st.get('result') != 'miss':
                self.holding = True
                self.log('[help_me_carry] holding the bag (grip check: %s)' % st.get('result'))
                self._say('got_it')
                return
            why = st.get('result'), st.get('detail')
            self.log('[help_me_carry] pickup attempt %d failed: %s' % (attempt, why))
            if st['state'] == 'HOLDING':          # closed on nothing: open + back to READY
                self._arm('RECOVER', ('IDLE',), 240)
            if attempt == 2 or self.time_left() < self.p['retry_min_time_left_s']:
                self.log('[help_me_carry] giving up the bag; folding the arm, returning to start')
                self._say('gave_up')
                # 27 Nov: never drive with the (empty) arm unfolded: back to HOME first
                self._arm('HOME', ('HOMED',), self.p['ready_timeout_s'], guard_base=True)
                return
            self._say('retry')

    def _fold_arm(self):
        """30 Nov (user): travel with the arm CLOSED (HOME). After the release the arm is at READY
        (IDLE): fold it before the drive back. Never while holding a bag. A stuck arm must not
        strand the robot: a failure here is logged and the drive back goes on."""
        if self.holding:
            return
        try:
            if self.io.arm_state().get('state') != 'IDLE':
                return
            self._arm('HOME', ('HOMED',), 240, guard_base=True)
        except Exception as exc:                # any failure here must not strand the robot
            self._check()                       # a stop request still stops everything
            self.log('[help_me_carry] could not fold the arm before the drive back: %r' % exc)

    def _carry_box(self, on):
        """30 Nov (user): bigger Nav2 footprint while the bag is carried (arm sticks out in front)."""
        fn = getattr(self.io, 'set_carry_footprint', None)
        if fn is None or not self.p.get('carry_box') or on == self.box_on:
            return
        try:
            fn(on, self.p['carry_box_front_m'])
            self.box_on = on
            self.log('[help_me_carry] carry footprint %s' % ('ON (rectangle +%.2f m in front)' % self.p['carry_box_front_m'] if on else 'OFF (normal)'))
        except Exception as exc:
            self.log('[help_me_carry] carry footprint change failed: %r' % exc)

    def s_return(self):
        if self.holding:
            self._carry_box(True)
        self._fold_arm()
        self._say('returning' if self.holding else 'returning_empty')
        self.return_home()
        self._base_still()

    # ---- 28 Nov: return to the start (breadcrumbs, reverse-out, failure reasons)
    def return_home(self):
        t0 = self.clock()
        self.return_log = []
        here = self.io.robot_pose()
        if here is None:
            here = self._wait(self.io.robot_pose, 10, 'robot pose on the map')
        self._crumb(here)
        start = (self.start_pose.x, self.start_pose.y)
        self._clear_costmaps()
        fr = self.io.front_range()
        if fr is not None and fr < self.p['front_clear_m']:
            self.reverse_out('something %.2f m in front' % fr)
            here = self.io.robot_pose() or here
        goals = plan_return([start] + self.crumbs, (here.x, here.y), self.p['hop_m'])
        self.log('[help_me_carry] return: %.1f m to the start, %d goal(s) via %d breadcrumbs'
                 % (_dist((here.x, here.y), start), len(goals), len(self.crumbs)))
        for i, g in enumerate(goals):
            final = i == len(goals) - 1
            nxt = goals[i + 1] if not final else None
            yaw = self.start_pose.yaw if final else math.atan2(nxt[1] - g[1], nxt[0] - g[0])
            self._go(g, yaw, final)
        pose = self.io.robot_pose()
        off = _dist((pose.x, pose.y), start) if pose is not None else float('nan')
        self.log('[help_me_carry] RETURN SUMMARY: %.0f s, %.2f m from the start, %d goal(s), events: %s'
                 % (self.clock() - t0, off, len(goals), '; '.join(self.return_log) or 'none'))

    def _go(self, goal, yaw, final, depth=0):
        good = self.p['close_enough_m'] if final else self.p['waypoint_close_m']
        reason = 'unknown'
        for attempt in range(1, self.p['nav_attempts'] + 1):
            self._check()
            pose = self.io.robot_pose()
            d = _dist((pose.x, pose.y), goal) if pose is not None else self.p['hop_m']
            if attempt > 1 and d <= good:
                break
            timeout = self.p['nav_time_base_s'] + self.p['nav_time_per_m'] * d
            if self.io.navigate(Pose2D(goal[0], goal[1], yaw), timeout, self.abort):
                return
            self._check()
            reason = self.io.nav_failure() or 'unknown'
            pose = self.io.robot_pose()
            d = _dist((pose.x, pose.y), goal) if pose is not None else d
            note = 'goal (%.1f, %.1f) try %d: %s, %.2f m left' % (goal[0], goal[1], attempt, reason, d)
            self.return_log.append(note)
            self.log('[help_me_carry] ' + note)
            if reason == 'wheels':
                self._say('wheels')
                raise TaskFault('the wheels are not moving (odometry): check the wheel ESP32 USB')
            if d <= good:
                break
            if reason == 'off_map' and depth < 2:
                # goal still too far for the planner's map: go part of the way first
                step = min(self.p['hop_m'], d / 2)
                mid = (pose.x + (goal[0] - pose.x) * step / d, pose.y + (goal[1] - pose.y) * step / d)
                self._go(mid, yaw, False, depth + 1)
            elif reason in ('blocked', 'unknown', 'timeout'):
                self.reverse_out(reason)
            self._clear_costmaps()
        else:
            pose = self.io.robot_pose()
            d = _dist((pose.x, pose.y), goal) if pose is not None else float('inf')
            if d > good:
                raise TaskFault('could not get back to the start location (%s, %.1f m away)' % (reason, d)
                                if final else 'could not reach a return waypoint (%s)' % reason)
        self.log('[help_me_carry] close enough to (%.1f, %.1f): going on' % goal)

    def reverse_out(self, why):
        """Boxed in: ask people to make way, back straight out along the way we came (the
        drive checks the LiDAR behind and waits up to 8 s for a gap), then Nav2 has room."""
        m = self.p['reverse_out_m']
        if m <= 0:
            return False
        self.return_log.append('reverse-out (%s)' % why)
        for k in range(self.p['reverse_out_tries']):
            self._check()
            self._say('make_way')
            if self.io.drive([('forward', -m)], self.abort):
                self.log('[help_me_carry] reversed %.2f m (%s)' % (m, why))
                return True
            self.log('[help_me_carry] reverse-out %d/%d failed: %s'
                     % (k + 1, self.p['reverse_out_tries'], getattr(self.io, 'drive_fail', None)))
        return False

    def _clear_costmaps(self):
        try:
            self.io.clear_costmaps()
        except Exception as exc:
            self.log('[help_me_carry] costmap clear failed: %r' % exc)

    def run_nav_test(self, return_key):
        """28 Nov test mode: no arm, no bag. Save the start, follow (breadcrumbs), and when
        `return_key` is set drive back to the start."""
        self.return_key = return_key
        steps = [('SAVE_START', self.s_save_start), ('FOLLOW', self.s_follow),
                 ('STOP_FOLLOW', self.s_stop_follow), ('RETURN', self.s_return)]
        try:
            for name, fn in steps:
                self._check()
                self._enter(name)
                fn()
            self._enter('DONE', 'back at the start')
            self._say('back_start')
        except TaskFault as exc:
            self._fail(str(exc))
        except Exception as exc:
            self._fail('internal error: %r' % exc)
        return self.state

    def s_place(self):
        if not self.holding:
            return
        self._say('placing')
        self._arm('LOWER', ('LOWERED',), 200, guard_base=True)
        self._arm('RELEASE', ('IDLE',), 260, guard_base=True)
        self.holding = False
        self.delivered = True
        self._say('done')
        self._carry_box(False)
        self._fold_arm()                # 30 Nov (user): arm closed (HOME) once the bag is released
