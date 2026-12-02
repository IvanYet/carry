"""Bag-pickup mission state machine. No ROS imports: all I/O goes through `io`
(see `MissionIO` below), so the whole sequence runs against fakes in tests.

Safety rules built in (from the C21N handover and the user's integration brief):
* Only V6 auto pickup (approach -> 4-stage auto close -> test lift -> hold at A1=-0.700).
  V7 and its operator-trial bypass are never used.
* H (homing) at most once per task, never while the gripper may hold a bag.
* The base must be stationary before and during every arm motion; if it moves,
  C21STOP is sent (stops axes; never opens the gripper).
* Nothing here lowers or releases a bag. C21GRIP OK / C21SUPPORTED are operator-only.
* No automatic recovery motion after a fault: the mission stops in FAULT and waits.
* Gripper position is not force sensing, so CARRY_READY needs an operator grip
  confirmation unless explicitly disabled.
"""
import json
import math
import threading
import time

from . import arm_checks as ac
from .processes import ArmInitError, init_arm
from .geometry import ArmMount, diff_drive_segments, fine_correction, handle_yaw, pickup_goal, staging_goal

STATES = (
    'IDLE', 'TASK_INITIALIZATION', 'ARM_HOMED', 'NAVIGATE_TO_BAG', 'ALIGN_WITH_BAG',
    'CONFIRM_BASE_STATIONARY', 'ARM_READY', 'START_OR_VERIFY_ARM_NODES',
    'WAIT_FOR_FRESH_BAG_DETECTION', 'CONVERT_BAG_COORDINATES', 'RUN_PLAN_FRESH',
    'VALIDATE_PLAN', 'EXECUTE_PICKUP', 'VERIFY_GRIP_AND_LIFT', 'CARRY_READY',
    'CONTINUE_NAVIGATION', 'DONE', 'STOPPED_BEFORE_MOTION', 'FAULT',
)

DEFAULTS = dict(
    allow_base_motion=False,
    allow_arm_motion=False,
    require_operator_grip_confirmation=True,
    staging_distance=1.0,          # m from bag for the Nav2 leg (outside inflation)
    # Arm mount on the robot + where the bag must end up in base_footprint. UNSET (nan)
    # until measured on the real robot. Never take these from the nav URDF (wrong arm
    # dimensions). While unset, the base approach and the arm-camera base correction refuse.
    bag_in_base_x=float('nan'), bag_in_base_y=float('nan'),
    arm_mount_x=float('nan'), arm_mount_y=float('nan'), arm_mount_yaw=float('nan'),
    fine_align=True,
    fine_align_xy_tol=0.020,       # m
    fine_align_yaw_tol=math.radians(4.0),
    fine_align_max_step=0.15,      # m; larger means something is wrong -> FAULT
    fine_align_max_turn=math.radians(15.0),
    fine_align_iterations=2,
    stationary_seconds=1.5,
    nav_timeout=120.0,
    bag_detect_timeout=20.0,
    arm_connect_timeout=20.0,
    homing_timeout=120.0,
    ready_timeout=120.0,
    arm_nodes_timeout=60.0,
    detection_timeout=30.0,
    detection_samples=3,
    plan_timeout=240.0,
    plan_retries=1,
    move_ack_timeout=10.0,
    approach_timeout=120.0,
    close_timeout=60.0,
    lift_timeout=120.0,
    grip_confirm_timeout=600.0,
)


class MissionFault(Exception):
    pass


class MissionIO:
    """Interface the ROS node implements (and tests fake)."""
    bridge = None                       # processes.ArmBridge-like
    def start_arm_services(self): raise NotImplementedError
    def arm_services_status(self): raise NotImplementedError       # {name: alive}
    def arm_joint_samples(self): raise NotImplementedError         # [(mono_t, q6)]
    def arm_detection(self): raise NotImplementedError             # (base, cam, base_rx, cam_rx)
    def run_plan_fresh(self, timeout): raise NotImplementedError   # (text, returncode)
    def plan_path(self): raise NotImplementedError
    def robot_pose(self): raise NotImplementedError                # Pose2D in map or None
    def detect_bag_map(self, timeout): raise NotImplementedError   # (x, y) map or None
    def navigate(self, pose, timeout, abort): raise NotImplementedError  # True on success
    def cancel_nav(self): raise NotImplementedError
    def stop_base(self): raise NotImplementedError
    def base_stationary(self, seconds): raise NotImplementedError
    def base_moving(self): raise NotImplementedError
    def drive(self, segments, abort): raise NotImplementedError    # True on success
    def publish_status(self, state, detail): raise NotImplementedError
    def on_carry_ready(self): raise NotImplementedError


class Mission:
    def __init__(self, io, params=None, log=print):
        self.io = io
        self.p = dict(DEFAULTS)
        self.p.update(params or {})
        self.log = log
        self.abort = threading.Event()
        self.grip_confirmed = threading.Event()
        self.state = 'IDLE'
        self.trail = []
        self.fault = None
        self.homed_this_task = False
        self.plan_goal = None
        self.mount = ArmMount(self.p['arm_mount_x'], self.p['arm_mount_y'], self.p['arm_mount_yaw'])
        self.mount_measured = all(math.isfinite(self.p[k]) for k in
                                  ('arm_mount_x', 'arm_mount_y', 'arm_mount_yaw', 'bag_in_base_x', 'bag_in_base_y'))

    # ------------------------------------------------------------------ helpers
    def _enter(self, state, detail=''):
        self.state = state
        self.trail.append(state)
        self.log('[bag_pickup] %s %s' % (state, detail))
        self.io.publish_status(state, detail)

    def _check_abort(self):
        if self.abort.is_set():
            raise MissionFault('stop requested')

    def _q(self):
        s = self.io.arm_joint_samples()
        if not s or time.monotonic() - s[-1][0] > 0.5:
            return None
        return s[-1][1]

    def _wait(self, cond, timeout, what, poll=0.1):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_abort()
            v = cond()
            if v:
                return v
            time.sleep(poll)
        raise MissionFault('timeout waiting for ' + what)

    def _arm_step(self, cmd, ok, bad, timeout, guard_base=True):
        """Send `cmd`, wait for an `ok` event; stop axes on bad event, base motion or timeout."""
        b = self.io.bridge
        mark = b.mark()
        b.send(cmd)
        deadline = time.monotonic() + timeout
        while True:
            ev = b.wait_for(set(ok) | set(bad) | {'abort'}, mark, 0.25, self.abort)
            if ev is not None:
                if ev[2] in ok:
                    return ev
                self._stop_arm()
                raise MissionFault('%s: %s' % (cmd, ev[4]))
            if self.abort.is_set():
                self._stop_arm()
                raise MissionFault('stop requested during ' + cmd)
            if guard_base and self.io.base_moving():
                self._stop_arm()
                raise MissionFault('base moved during arm motion (%s)' % cmd)
            if not b.alive():
                raise MissionFault('arm bridge exited during ' + cmd)
            if time.monotonic() > deadline:
                self._stop_arm()
                raise MissionFault('timeout during ' + cmd)

    def _stop_arm(self):
        try:
            if self.io.bridge is not None and self.io.bridge.alive():
                self.io.bridge.send('C21STOP')
        except Exception as exc:  # report, never mask the original fault
            self.log('[bag_pickup] C21STOP failed: %s' % exc)

    # ------------------------------------------------------------------ run
    def run(self):
        order = [
            ('TASK_INITIALIZATION', self.s_init),
            ('ARM_HOMED', self.s_homed),
            ('NAVIGATE_TO_BAG', self.s_navigate),
            ('ALIGN_WITH_BAG', self.s_align),
            ('CONFIRM_BASE_STATIONARY', self.s_stationary),
            ('ARM_READY', self.s_ready),
            ('START_OR_VERIFY_ARM_NODES', self.s_nodes),
            ('WAIT_FOR_FRESH_BAG_DETECTION', self.s_detect),
            ('CONVERT_BAG_COORDINATES', self.s_convert),
            ('RUN_PLAN_FRESH', self.s_plan),
            ('VALIDATE_PLAN', self.s_validate),
            ('EXECUTE_PICKUP', self.s_execute),
            ('VERIFY_GRIP_AND_LIFT', self.s_verify),
            ('CARRY_READY', self.s_carry),
            ('CONTINUE_NAVIGATION', self.s_continue),
        ]
        try:
            for name, fn in order:
                self._check_abort()
                self._enter(name)
                if fn() == 'STOP_BEFORE_MOTION':
                    self._enter('STOPPED_BEFORE_MOTION',
                                'fresh plan ready; arm motion disabled (allow_arm_motion=false)')
                    return self.state
            self._enter('DONE')
        except MissionFault as exc:
            self._fail(str(exc))
        except Exception as exc:  # unexpected bug: still end safe
            self._fail('internal error: %r' % exc)
        return self.state

    def _fail(self, reason):
        self.fault = reason
        try:
            self.io.cancel_nav()
            self.io.stop_base()
        except Exception:
            pass
        # Arm: only stop axes. Never open, lower or re-home automatically.
        if self.state in ('EXECUTE_PICKUP', 'ARM_READY', 'ARM_HOMED', 'VERIFY_GRIP_AND_LIFT'):
            self._stop_arm()
        self._enter('FAULT', reason)

    # ------------------------------------------------------------------ states
    def s_init(self):
        self.io.start_arm_services()

    def s_homed(self):
        # User rule (26 Nov): J3 -> R once -> H; still J3 -> physical issue. UNHOMED -> H.
        # Homing at init happens regardless of the gripper reading (no bag at task start).
        b = self.io.bridge
        self._wait(lambda: not b.alive() or b.state is not None, self.p['arm_connect_timeout'],
                   'arm bridge feedback (is the arm ESP32 plugged in?)')
        if b.state != 'READY' and not self.p['allow_arm_motion']:
            raise MissionFault('arm is %s and allow_arm_motion is false (R/H not sent)' % b.state)
        if b.state != 'READY':
            if self.homed_this_task:
                raise MissionFault('arm lost homing during task; not re-homing automatically')
            self.homed_this_task = True
        try:
            init_arm(b, log=self.log, abort=self.abort,
                     connect_timeout=self.p['arm_connect_timeout'], home_timeout=self.p['homing_timeout'])
        except ArmInitError as exc:
            self._check_abort()
            raise MissionFault(str(exc))

    def s_navigate(self):
        if not self.p['allow_base_motion']:
            self.log('[bag_pickup] base motion disabled: assuming robot was placed at the bag')
            return
        bag = self.io.detect_bag_map(self.p['bag_detect_timeout'])
        if bag is None:
            raise MissionFault('no bag seen by the D455')
        robot = self.io.robot_pose()
        if robot is None:
            raise MissionFault('no map->base_footprint pose')
        goal = staging_goal(bag, robot, self.p['staging_distance'])
        if math.hypot(goal.x - robot.x, goal.y - robot.y) > 0.10:
            if not self.io.navigate(goal, self.p['nav_timeout'], self.abort):
                raise MissionFault('Nav2 could not reach the staging pose')
        self.io.cancel_nav()

    def s_align(self):
        if not self.p['allow_base_motion']:
            return
        bag = self.io.detect_bag_map(self.p['bag_detect_timeout'])
        robot = self.io.robot_pose()
        if bag is None or robot is None:
            raise MissionFault('bag or robot pose lost at staging pose')
        if not self.mount_measured:
            raise MissionFault('arm mount / bag_in_base not measured on the robot (nav URDF must not be used)')
        goal = pickup_goal(bag, robot, (self.p['bag_in_base_x'], self.p['bag_in_base_y']))
        dx, dy = robot.inverse_apply(goal.x, goal.y)
        dyaw = math.atan2(math.sin(goal.yaw - robot.yaw), math.cos(goal.yaw - robot.yaw))
        if math.hypot(dx, dy) > self.p['staging_distance'] + 0.3:
            raise MissionFault('final approach longer than expected (%.2f m)' % math.hypot(dx, dy))
        if not self.io.drive(diff_drive_segments(dx, dy, dyaw), self.abort):
            raise MissionFault('final approach drive failed or blocked')

    def s_stationary(self):
        self.io.cancel_nav()
        self.io.stop_base()
        self._wait(lambda: self.io.base_stationary(self.p['stationary_seconds']), 10.0,
                   'base to be stationary')

    def s_ready(self):
        q = self._wait(self._q, 5.0, 'arm joint feedback')
        if ac.at_ready(q) and ac.gripper_open(q):
            return
        if ac.gripper_may_hold_bag(q):
            raise MissionFault('gripper not OPEN at start; refusing C21READY (may hold a bag)')
        if not self.p['allow_arm_motion']:
            raise MissionFault('arm not at READY and allow_arm_motion is false')
        self._arm_step('C21READY', ('ready_done',), ('ready_blocked',), self.p['ready_timeout'])
        q = self._wait(self._q, 5.0, 'arm joint feedback')
        if not (ac.at_ready(q) and ac.gripper_open(q)):
            raise MissionFault('READY reported but joints disagree: %s' % q)

    def s_nodes(self):
        def ok():
            st = self.io.arm_services_status()
            return all(st.values()) and st
        try:
            self._wait(ok, self.p['arm_nodes_timeout'], 'arm camera/detector/converter/MoveIt')
        except MissionFault:
            raise MissionFault('arm services not running: %s' % self.io.arm_services_status())

    def _fresh_samples(self):
        samples, last_problems = [], ['no data']
        deadline = time.monotonic() + self.p['detection_timeout']
        last_rx = None
        while time.monotonic() < deadline:
            self._check_abort()
            base, cam, brx, crx = self.io.arm_detection()
            problems = ac.check_detection(base, cam, brx or 0, crx or 0)
            if not problems and brx != last_rx:
                last_rx = brx
                samples.append(base)
                samples = samples[-self.p['detection_samples']:]
                if len(samples) >= self.p['detection_samples'] and ac.consistent(samples):
                    return samples[-1]
            elif problems:
                last_problems = problems
                samples = []
            time.sleep(0.1)
        raise MissionFault('no fresh consistent bag-handle detection: ' + '; '.join(last_problems))

    def s_detect(self):
        if not (self.p['fine_align'] and self.p['allow_base_motion'] and self.mount_measured):
            # Arm-only check: the friend's own PLAN_FRESH decides reachability/yaw.
            self._fresh_samples()
            return
        for attempt in range(self.p['fine_align_iterations'] + 1):
            base = self._fresh_samples()
            L, R, mid = ac.contacts(base)
            m_xy = self.mount.arm_to_base(mid[0], mid[1])
            m_yaw = self.mount.arm_yaw_to_base(handle_yaw(L, R))
            d_xy = self.mount.arm_to_base(ac.REFERENCE_MID[0], ac.REFERENCE_MID[1])
            d_yaw = self.mount.arm_yaw_to_base(ac.REF_YAW)
            dx, dy, dyaw = fine_correction(m_xy, m_yaw, d_xy, d_yaw)
            err = 'offset %.3f m, yaw %.1f deg' % (math.hypot(dx, dy), math.degrees(dyaw))
            if math.hypot(dx, dy) <= self.p['fine_align_xy_tol'] and abs(dyaw) <= self.p['fine_align_yaw_tol']:
                self.log('[bag_pickup] bag inside pickup window (%s)' % err)
                return
            if not (self.p['fine_align'] and self.p['allow_base_motion']):
                # Leave the decision to PLAN_FRESH's own reachability/yaw checks.
                self.log('[bag_pickup] bag off reference by %s; no base correction allowed' % err)
                return
            if attempt == self.p['fine_align_iterations']:
                raise MissionFault('bag still outside pickup window after fine alignment: ' + err)
            if math.hypot(dx, dy) > self.p['fine_align_max_step'] or abs(dyaw) > self.p['fine_align_max_turn']:
                raise MissionFault('fine correction too large (%s); re-approach by hand' % err)
            self._enter('ALIGN_WITH_BAG', 'arm-camera fine correction ' + err)
            if not self.io.drive(diff_drive_segments(dx, dy, dyaw), self.abort):
                raise MissionFault('fine alignment drive failed')
            self._enter('CONFIRM_BASE_STATIONARY')
            self.s_stationary()
            self._enter('WAIT_FOR_FRESH_BAG_DETECTION')

    def s_convert(self):
        # The converter (v23_to_arm_base.py) did the camera->base_link conversion.
        # Re-check the pair is still fresh right before planning.
        base, cam, brx, crx = self.io.arm_detection()
        problems = ac.check_detection(base, cam, brx or 0, crx or 0)
        if problems:
            raise MissionFault('detection went stale before planning: ' + '; '.join(problems))
        L, R, mid = ac.contacts(base)
        yaw = handle_yaw(L, R)
        if abs(math.atan2(math.sin(yaw - ac.REF_YAW), math.cos(yaw - ac.REF_YAW))) > ac.MAX_YAW_DEV:
            raise MissionFault('handle yaw %.1f deg differs >8 deg from the validated reference; '
                               'PLAN_FRESH would refuse' % math.degrees(yaw))

    def s_plan(self):
        if not self.io.base_stationary(self.p['stationary_seconds']):
            raise MissionFault('base moved before planning')
        q = self._q()
        if not (ac.at_ready(q) and ac.gripper_open(q)):
            raise MissionFault('arm not at READY with gripper OPEN before planning')
        errors = []
        for attempt in range(self.p['plan_retries'] + 1):
            self._check_abort()
            self.plan_started = time.time()
            text, rc = self.io.run_plan_fresh(self.p['plan_timeout'])
            errors = ac.parse_plan_output(text, rc)
            if not errors:
                return
            self.log('[bag_pickup] PLAN_FRESH attempt %d failed: %s' % (attempt + 1, errors))
        raise MissionFault('PLAN_FRESH failed: ' + '; '.join(errors))

    def s_validate(self):
        path = self.io.plan_path()
        try:
            if path.stat().st_mtime < self.plan_started - 1:
                raise MissionFault('c21_fresh_plan.json is older than this planning run')
            doc = json.loads(path.read_text())
        except OSError as exc:
            raise MissionFault('fresh plan missing: %s' % exc)
        if doc.get('planning_revision') != 'C21N_FORWARD13_WRIST_FIRST_FULL_CYCLE_V1':
            raise MissionFault('unexpected plan revision %r' % doc.get('planning_revision'))
        if doc.get('full_cycle_model_valid') is not True:
            raise MissionFault('plan not full-cycle valid')
        try:
            self.plan_goal = [float(x) for x in doc['candidates'][0]['goal_q']]
        except (KeyError, IndexError, TypeError, ValueError):
            raise MissionFault('plan has no goal_q')
        if not self.p['allow_arm_motion']:
            return 'STOP_BEFORE_MOTION'

    def s_execute(self):
        if not self.io.base_stationary(self.p['stationary_seconds']):
            raise MissionFault('base not stationary at pickup')
        q = self._q()
        if not (ac.at_ready(q) and ac.gripper_open(q)):
            raise MissionFault('arm left READY after planning')
        b = self.io.bridge
        mark = b.mark()
        self._arm_step('C21MOVE', ('c21n_banner',), ('move_blocked', 'v7_trial', 'v7_hold'),
                       self.p['move_ack_timeout'])
        for ok, t in ((('approach_done',), self.p['approach_timeout']),
                      (('align_pass',), self.p['close_timeout']),
                      (('hold',), self.p['lift_timeout'] + self.p['close_timeout'])):
            self._wait_arm_event(ok, mark, t)

    def _wait_arm_event(self, ok, mark, timeout):
        b = self.io.bridge
        deadline = time.monotonic() + timeout
        while True:
            ev = b.wait_for(set(ok) | {'abort', 'move_blocked', 'v7_hold'}, mark, 0.25, self.abort)
            if ev is not None:
                if ev[2] in ok:
                    return ev
                self._stop_arm()
                raise MissionFault('pickup: ' + ev[4])
            if self.abort.is_set():
                self._stop_arm()
                raise MissionFault('stop requested during pickup')
            if self.io.base_moving():
                self._stop_arm()
                raise MissionFault('base moved during pickup')
            if not b.alive():
                raise MissionFault('arm bridge exited during pickup')
            if time.monotonic() > deadline:
                self._stop_arm()
                raise MissionFault('pickup timeout waiting for %s' % (ok,))

    def s_verify(self):
        # The hold message can arrive just before the next J feedback line: give the
        # encoder feedback a few seconds to confirm the pose instead of reading once.
        def held():
            q = self._q()
            return q is not None and ac.gripper_closed(q) and ac.at_v6_hold(q, self.plan_goal)
        try:
            self._wait(held, 3.0, 'hold pose')
        except MissionFault:
            self._check_abort()          # an operator stop must be reported as a stop
            q = self._q()
            raise MissionFault('arm/gripper not at the V6 lift hold (gripper 0.005 m, A1 -0.700): %s' % q)
        if self.p['require_operator_grip_confirmation']:
            self.io.publish_status('VERIFY_GRIP_AND_LIFT',
                                   'gripper closed and lifted; NOT force-sensed. '
                                   'Look at the bag, then call /bag_pickup/confirm_grip')
            self._wait(self.grip_confirmed.is_set, self.p['grip_confirm_timeout'],
                       'operator grip confirmation')

    def s_carry(self):
        q = self._wait(self._q, 5.0, 'arm joint feedback')
        if not (ac.gripper_closed(q) and ac.at_v6_hold(q, self.plan_goal)):
            raise MissionFault('arm/gripper changed before carry: %s' % q)

    def s_continue(self):
        self.io.on_carry_ready()
