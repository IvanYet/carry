"""Read-only checks on the existing C21N arm pipeline outputs. No ROS, no serial.

The numbers below are COPIED from Wei Heng's ACTIVE_C21N sources (capture_fresh.py,
plan_fresh_moveit.py, cycle_gate_c21g.py, home_ready_gate_c21g.py) so that the
orchestrator can refuse early with a clear reason. They are not new calibration:
capture_fresh.py / plan_fresh_moveit.py still apply their own checks afterwards.
"""
import math
import time

# home_ready_gate_c21g.READY, cycle_gate_c21 OPEN/GRASP, cycle_gate_c21g AUTO_LIFT_HOLD_A1
READY = (1.060, -0.350, 0.900, -1.500, -0.200)
READY_TOL = 0.030          # capture_fresh: max |q - READY|
GRIP_OPEN = 0.040
GRIP_CLOSED = 0.005
GRIP_TOL = 0.003
V6_HOLD_A1 = -0.700
V6_HOLD_A1_TOL = 0.014     # cycle_gate_c21g.confirm_grip
STATIONARY_RAD = 0.006     # capture_fresh drift limit

# capture_fresh.py
MIN_CONFIDENCE = 0.65   # lowered from the friend's 0.88 at user request, 26 Nov
MAX_RGB_DEPTH_DELTA_MS = 100.0
MAX_CAMERA_AGE_S = 10.0
CAMERA_FRAME = 'arm_camera_color_optical_frame'

# plan_fresh_moveit.py
REFERENCE_MID = (0.2613, 0.4856, -0.1382)
REF_YAW = math.atan2(.4658 - .5054, .2932 - .2294)
MAX_YAW_DEV = math.radians(8.0)

JOINT_NAMES = ('base_joint', 'joint_1', 'joint_2', 'joint_3', 'joint_4', 'left_finger_joint')

PLAN_SUCCESS_MARKERS = (
    'C21N FORWARD CORRECTION: +13.0mm',
    'FRESH IK',
    'MOVEIT FULL-CYCLE PASS',
    'FRESH PLAN SAVED',
)


def at_ready(q, tol=READY_TOL):
    return q is not None and max(abs(q[i] - READY[i]) for i in range(5)) <= tol


def gripper_open(q):
    return q is not None and abs(q[5] - GRIP_OPEN) <= GRIP_TOL


def gripper_closed(q):
    return q is not None and abs(q[5] - GRIP_CLOSED) <= GRIP_TOL


def gripper_may_hold_bag(q):
    """True unless the gripper clearly reports OPEN. Unknown counts as 'may hold'."""
    return q is None or q[5] < GRIP_OPEN - 0.005


def at_v6_hold(q, goal):
    """Same pose test as cycle_gate_c21g.confirm_grip (A1 at hold, others at plan goal)."""
    if q is None or goal is None:
        return False
    if abs(q[1] - V6_HOLD_A1) > V6_HOLD_A1_TOL:
        return False
    return max(abs(q[k] - goal[k]) for k in (0, 2, 3, 4)) <= 0.025


def stationary(samples, min_span_s=1.0, min_count=12):
    """samples: [(t, q)]. Mirrors capture_fresh (12 samples over >= 1 s, drift <= 6 mrad)."""
    if len(samples) < min_count:
        return False
    tail = samples[-min_count:]
    if tail[-1][0] - tail[0][0] < min_span_s:
        return False
    return all(max(q[i] for _, q in tail) - min(q[i] for _, q in tail) <= STATIONARY_RAD
               for i in range(5))


def check_detection(base, camera, base_rx, camera_rx, now_mono=None, now_unix=None,
                    max_rx_age=3.0):
    """Return a list of problems with the latest converter/detector pair ([] = OK).

    base   : dict from /arm_orbbec/contacts_base_readonly
    camera : dict from /task1/arm_camera/bag_grasp_candidates
    *_rx   : time.monotonic() when each was received.
    """
    now_mono = time.monotonic() if now_mono is None else now_mono
    now_unix = time.time() if now_unix is None else now_unix
    p = []
    if base is None or camera is None:
        return ['no converter/detector message received yet']
    if now_mono - base_rx > max_rx_age or now_mono - camera_rx > max_rx_age:
        p.append('stale arm-camera data (> %.0f s since last message)' % max_rx_age)
    if base.get('status') != 'BOTH_CONTACTS_MEASURED':
        p.append('converter status %r' % base.get('status'))
    if camera.get('status') != 'BOTH_CONTACTS_MEASURED':
        p.append('detector status %r' % camera.get('status'))
    if base.get('frame') != 'base_link':
        p.append('converter frame %r' % base.get('frame'))
    if camera.get('coordinate_frame') != CAMERA_FRAME:
        p.append('detector frame %r' % camera.get('coordinate_frame'))
    try:
        age = now_unix - float(camera['timestamp_unix'])
        if not 0 <= age <= MAX_CAMERA_AGE_S:
            p.append('detector timestamp age %.1f s' % age)
    except (KeyError, TypeError, ValueError):
        p.append('detector timestamp missing')
    try:
        # No bag-size limit (user, 26 Nov: competition bags differ). Only reject nonsense.
        sep = float(base.get('separation_m', 0))
        if not sep > 0:
            p.append('invalid handle separation %.3f m' % sep)
        if float(base.get('rim_confidence') or 0) < MIN_CONFIDENCE:
            p.append('confidence below %.2f' % MIN_CONFIDENCE)
        if float(base.get('rgb_cloud_delta_ms', 1000)) > MAX_RGB_DEPTH_DELTA_MS:
            p.append('RGB/depth desync')
    except (TypeError, ValueError):
        p.append('non-numeric converter fields')
    if base.get('left_method') != 'DIRECT_MEASUREMENT' or base.get('right_method') != 'DIRECT_MEASUREMENT':
        p.append('contacts not directly measured')
    if base.get('motion_authorized') or camera.get('motion_authorized'):
        p.append('unexpected motion_authorized=true in read-only data')
    return p


def contacts(base):
    """(left_xy, right_xy, mid_xyz) in arm base_link from a converter payload."""
    L = [float(v) for v in base['left_base_xyz_m']]
    R = [float(v) for v in base['right_base_xyz_m']]
    mid = tuple((L[i] + R[i]) / 2 for i in range(3))
    return (L[0], L[1]), (R[0], R[1]), mid


def consistent(samples, max_spread_m=0.010):
    """samples: list of converter payloads. True if the contact midpoints agree."""
    if len(samples) < 2:
        return False
    mids = [contacts(s)[2] for s in samples]
    return all(max(m[i] for m in mids) - min(m[i] for m in mids) <= max_spread_m for i in range(3))


def parse_plan_output(text, returncode):
    """Decide whether PLAN_FRESH.sh succeeded. Every marker AND exit code 0 required."""
    missing = [m for m in PLAN_SUCCESS_MARKERS if m not in text]
    errors = []
    if returncode != 0:
        errors.append('PLAN_FRESH.sh exit code %s' % returncode)
    if missing:
        errors.append('missing: ' + ', '.join(missing))
    for marker in ('CAPTURE BLOCKED', 'C21N SCENE BLOCKED', 'MODEL BLOCKED', 'Traceback'):
        if marker in text:
            errors.append('output contains %r' % marker)
    return errors
