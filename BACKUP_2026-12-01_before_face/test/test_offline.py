"""Offline tests: no ROS graph, no serial port, no motors.

Run:  cd navigation_ws/src/wei_heng_bag_pickup_orchestrator && python3 -m pytest -q test
"""
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from wei_heng_bag_pickup_orchestrator import arm_checks as ac  # noqa: E402
from wei_heng_bag_pickup_orchestrator.geometry import (  # noqa: E402
    ArmMount, Pose2D, diff_drive_segments, fine_correction, handle_yaw, pickup_goal, staging_goal, rot, wrap)
from wei_heng_bag_pickup_orchestrator.mission import Mission, MissionIO  # noqa: E402
from wei_heng_bag_pickup_orchestrator.processes import ArmBridge, classify  # noqa: E402

# Real converter/detector output captured on the friend's laptop (c21_live_detection.json).
REAL_BASE = {
    'status': 'BOTH_CONTACTS_MEASURED', 'frame': 'base_link',
    'left_base_xyz_m': [0.31409300649438987, 0.4778447795723352, -0.14114994840123168],
    'right_base_xyz_m': [0.37359369662316594, 0.43267417352589904, -0.1282640055332443],
    'left_method': 'DIRECT_MEASUREMENT', 'right_method': 'DIRECT_MEASUREMENT',
    'separation_m': 0.07581, 'rim_confidence': 1.0, 'plane_rmse_m': 0.0021,
    'rgb_cloud_delta_ms': 42.17, 'uses_latest_tf': True, 'camera_mount_calibrated': False,
    'arm_position_live': False, 'motion_authorized': False}
REAL_CAM = {'status': 'BOTH_CONTACTS_MEASURED', 'rgb_cloud_delta_ms': 10.42, 'motion_authorized': False,
            'coordinate_frame': 'arm_camera_color_optical_frame', 'auto_rim_confidence': 1.0}


def reference_base():
    """Converter payload with contacts exactly at the validated reference."""
    half = 0.0379
    d = (math.cos(ac.REF_YAW) * half, math.sin(ac.REF_YAW) * half)
    m = ac.REFERENCE_MID
    b = dict(REAL_BASE)
    b['left_base_xyz_m'] = [m[0] - d[0], m[1] - d[1], m[2]]
    b['right_base_xyz_m'] = [m[0] + d[0], m[1] + d[1], m[2]]
    return b


# ---------------------------------------------------------------- geometry
# Made-up mount for maths tests only (NOT a robot value; real values must be measured).
TEST_MOUNT = ArmMount(0.12, -0.03, -0.9)
TEST_PARAMS = dict(arm_mount_x=0.12, arm_mount_y=-0.03, arm_mount_yaw=-0.9,
                   bag_in_base_x=0.6, bag_in_base_y=0.0)
def test_pickup_goal_puts_bag_where_asked():
    robot = Pose2D(0.3, -1.0, 0.4)
    bag = (2.0, 1.5)
    g = pickup_goal(bag, robot, (0.65, 0.04))
    bx, by = g.inverse_apply(*bag)
    assert abs(bx - 0.65) < 1e-9 and abs(by - 0.04) < 1e-9


def test_staging_goal_faces_bag_at_distance():
    g = staging_goal((3.0, 0.0), Pose2D(0, 0, 2.0), 1.0)
    assert abs(g.x - 2.0) < 1e-9 and abs(g.y) < 1e-9 and abs(g.yaw) < 1e-9


def simulate(segments):
    pose = Pose2D(0, 0, 0)
    for kind, a in segments:
        if kind == 'rotate':
            pose = Pose2D(pose.x, pose.y, wrap(pose.yaw + a))
        else:
            x, y = pose.apply(a, 0)
            pose = Pose2D(x, y, pose.yaw)
    return pose


@pytest.mark.parametrize('dx,dy,dyaw', [(0.05, 0.02, 0.05), (-0.04, 0.01, -0.03), (0.0, 0.0, 0.06), (0.1, -0.08, 0.2)])
def test_fine_correction_moves_bag_onto_reference(dx, dy, dyaw):
    mount = TEST_MOUNT
    d_xy = mount.arm_to_base(*ac.REFERENCE_MID[:2])
    d_yaw = mount.arm_yaw_to_base(ac.REF_YAW)
    # Robot is off by (dx, dy, dyaw) from the ideal pose -> what the arm camera sees:
    off = Pose2D(dx, dy, dyaw)
    m_xy = off.inverse_apply(*d_xy)
    m_yaw = wrap(d_yaw - dyaw)
    cx, cy, cyaw = fine_correction(m_xy, m_yaw, d_xy, d_yaw)
    end = simulate(diff_drive_segments(cx, cy, cyaw))
    # After the correction the bag must be at the desired base-frame pose.
    seen = Pose2D(end.x, end.y, end.yaw).inverse_apply(*m_xy)
    assert abs(seen[0] - d_xy[0]) < 1e-6 and abs(seen[1] - d_xy[1]) < 1e-6
    assert abs(wrap(m_yaw - end.yaw - d_yaw)) < 1e-6


# ---------------------------------------------------------------- arm checks
def test_real_detection_passes_when_fresh():
    now = time.time()
    cam = dict(REAL_CAM, timestamp_unix=now - 1)
    assert ac.check_detection(REAL_BASE, cam, 10.0, 10.0, now_mono=10.5, now_unix=now) == []


@pytest.mark.parametrize('field,value,needle', [
    ('rim_confidence', 0.60, 'confidence'),
    ('separation_m', 0.0, 'separation'),
    ('left_method', 'INTERPOLATED', 'directly'),
    ('status', 'ONE_CONTACT', 'converter status'),
    ('rgb_cloud_delta_ms', 150, 'desync'),
])
def test_detection_rejections(field, value, needle):
    now = time.time()
    base = dict(REAL_BASE, **{field: value})
    cam = dict(REAL_CAM, timestamp_unix=now)
    problems = ac.check_detection(base, cam, 1.0, 1.0, now_mono=1.1, now_unix=now)
    assert any(needle in p for p in problems), problems


def test_stale_detection_rejected():
    now = time.time()
    cam = dict(REAL_CAM, timestamp_unix=now - 30)
    p = ac.check_detection(REAL_BASE, cam, 1.0, 1.0, now_mono=9.0, now_unix=now)
    assert any('stale' in x for x in p) and any('age' in x for x in p)


def test_plan_output_parsing():
    good = '\n'.join(ac.PLAN_SUCCESS_MARKERS)
    assert ac.parse_plan_output(good, 0) == []
    assert ac.parse_plan_output(good, 1)
    assert ac.parse_plan_output(good + '\nCAPTURE BLOCKED: stale camera data', 0)
    assert ac.parse_plan_output('MOVEIT FULL-CYCLE PASS', 0)


def test_event_classification_uses_real_strings():
    assert classify('[C21C] V6 AUTO LIFT HOLD: A1 target -0.700rad. Grip is NOT force-sensed. ')[0][0] == 'hold'
    assert classify('[ESP32 STATE] UNHOMED -> READY')[0] == ('state', 'READY')
    assert classify('[C21C] C21 ABORT: arm departed; X sent')[0][0] == 'abort'


# ---------------------------------------------------------------- bridge + mission
@pytest.fixture
def arm_dir(tmp_path):
    (tmp_path / 'RUN_CYCLE.sh').write_text('exec python3 -u "%s"\n' % (HERE / 'fake_bridge.py'))
    (tmp_path / 'PLAN_FRESH.sh').write_text('exit 0\n')
    return tmp_path


def make_bridge(arm_dir, tmp_path, **env):
    for k in ('FAKE_STATE', 'FAKE_POSE', 'FAKE_GRIP', 'FAKE_ABORT', 'FAKE_R_FAILS'):
        os.environ.pop(k, None)
    os.environ.update(env)
    os.environ['FAKE_CMDLOG'] = str(tmp_path / 'cmds.txt')
    return ArmBridge(arm_dir, '/dev/nonexistent_fake_port', tmp_path / 'logs')


def commands(tmp_path):
    p = tmp_path / 'cmds.txt'
    # '?' = firmware info request, sent first at start-up to absorb the garbled first command
    # after a fresh plug (27 Nov); it never moves anything, so tests ignore it.
    return [c for c in p.read_text().split('\n')[:-1] if c != '?'] if p.exists() else []


def test_bridge_refuses_v7():
    with pytest.raises(ValueError):
        ArmBridge('/tmp', '/dev/null', '/tmp', postlift_mode='V7')


def test_bridge_whitelist(arm_dir, tmp_path):
    b = make_bridge(arm_dir, tmp_path)
    with pytest.raises(ValueError):
        b.send('C21SUPPORTED')          # release is operator-only
    with pytest.raises(ValueError):
        b.send('A 0 1.2')               # no raw joint moves


class FakeIO(MissionIO):
    def __init__(self, bridge, tmp_path, plan_ok=True, detection='reference', base_moves_at=None):
        self.bridge = bridge
        self.tmp = tmp_path
        self.plan_ok = plan_ok
        self.detection = detection
        self.base_moves_at = base_moves_at
        self.samples = []
        self.statuses = []
        self.drives = []
        self.carry = False
        self.lock = threading.Lock()

    def start_arm_services(self):
        self.bridge.start()
        self.bridge.proc.add_listener(self._on_line)

    def _on_line(self, line):
        f = line.split()
        if len(f) == 8 and f[0] == 'J':
            with self.lock:
                self.samples.append((time.monotonic(), [float(x) for x in f[2:]]))
                self.samples = self.samples[-60:]

    def arm_services_status(self):
        return {'arm_bridge': self.bridge.alive(), 'arm_camera': True, 'moveit_step37': True}

    def arm_joint_samples(self):
        with self.lock:
            return list(self.samples)

    def arm_detection(self):
        now = time.monotonic()
        if self.detection == 'none':
            return None, None, None, None
        base = reference_base() if self.detection == 'reference' else dict(REAL_BASE)
        cam = dict(REAL_CAM, timestamp_unix=time.time() - (60 if self.detection == 'stale' else 0.5))
        return base, cam, now - 0.05 + (time.monotonic() % 1) * 1e-3, now - 0.05

    def run_plan_fresh(self, timeout):
        if not self.plan_ok:
            return 'CAPTURE BLOCKED: stale camera data', 2
        doc = {'planning_revision': 'C21N_FORWARD13_WRIST_FIRST_FULL_CYCLE_V1', 'full_cycle_model_valid': True,
               'candidates': [{'goal_q': [1.0736, -1.2, 0.9305, -0.6044, 1.6013]}]}
        self.plan_path().write_text(json.dumps(doc))
        return '\n'.join(ac.PLAN_SUCCESS_MARKERS), 0

    def plan_path(self):
        return self.tmp / 'c21_fresh_plan.json'

    pose = Pose2D(0, 0, 0)

    def robot_pose(self):
        return self.pose

    def detect_bag_map(self, timeout):
        return (2.0, 0.1)

    def navigate(self, pose, timeout, abort):
        self.pose = pose
        return True

    def cancel_nav(self):
        pass

    def stop_base(self):
        pass

    def base_stationary(self, seconds):
        return True

    def base_moving(self):
        return self.base_moves_at is not None and any(
            'V6 APPROACH COMPLETE' in l for l in self.bridge.tail(200)) and self.base_moves_at == 'approach'

    def drive(self, segments, abort):
        self.drives.append(segments)
        return True

    def publish_status(self, state, detail):
        self.statuses.append((state, detail))

    def on_carry_ready(self):
        self.carry = True


FAST = dict(stationary_seconds=0.1, detection_samples=2, grip_confirm_timeout=10.0,
            approach_timeout=10.0, close_timeout=10.0, lift_timeout=10.0, homing_timeout=10.0,
            ready_timeout=10.0, arm_connect_timeout=10.0, plan_retries=0)


def run_mission(io, confirm=True, **params):
    m = Mission(io, dict(FAST, **params), log=lambda *_: None)
    if confirm:
        def confirmer():
            while m.state not in ('DONE', 'FAULT'):
                if m.state == 'VERIFY_GRIP_AND_LIFT':
                    m.grip_confirmed.set()
                time.sleep(0.05)
        threading.Thread(target=confirmer, daemon=True).start()
    try:
        m.run()
    finally:
        io.bridge.stop()
    return m


def test_dry_run_stops_before_any_motion(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path), tmp_path)
    m = run_mission(io)
    assert m.state == 'STOPPED_BEFORE_MOTION', m.fault
    assert m.trail[:11] == ['TASK_INITIALIZATION', 'ARM_HOMED', 'NAVIGATE_TO_BAG', 'ALIGN_WITH_BAG',
                            'CONFIRM_BASE_STATIONARY', 'ARM_READY', 'START_OR_VERIFY_ARM_NODES',
                            'WAIT_FOR_FRESH_BAG_DETECTION', 'CONVERT_BAG_COORDINATES',
                            'RUN_PLAN_FRESH', 'VALIDATE_PLAN']
    assert set(commands(tmp_path)) <= {'C21STOP'}      # only the shutdown stop
    assert io.drives == []


def test_full_autonomous_pickup(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path, FAKE_STATE='UNHOMED', FAKE_POSE='HOME'), tmp_path)
    m = run_mission(io, allow_arm_motion=True, allow_base_motion=True, **TEST_PARAMS)
    assert m.state == 'DONE', m.fault
    cmds = [c for c in commands(tmp_path) if c != 'C21STOP']
    assert cmds == ['H', 'C21READY', 'C21MOVE'], cmds
    assert io.carry and m.trail[-3:] == ['CARRY_READY', 'CONTINUE_NAVIGATION', 'DONE']
    assert len(io.drives) == 1                     # final approach only (bag already on reference)


def test_no_carry_ready_without_operator_confirmation(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path), tmp_path)
    m = run_mission(io, confirm=False, allow_arm_motion=True, grip_confirm_timeout=1.0)
    assert m.state == 'FAULT' and 'grip confirmation' in m.fault
    assert not io.carry
    assert 'C21GRIP OK' not in commands(tmp_path) and 'C21SUPPORTED' not in commands(tmp_path)


def test_homes_at_init_even_if_gripper_reads_closed(arm_dir, tmp_path):
    # User rule 26 Nov: homing at initialization happens regardless of the gripper reading.
    io = FakeIO(make_bridge(arm_dir, tmp_path, FAKE_STATE='UNHOMED', FAKE_POSE='HOME', FAKE_GRIP='0.005'), tmp_path)
    m = run_mission(io, allow_arm_motion=True)
    assert 'H' in commands(tmp_path) and m.homed_this_task


def test_j3_fault_sends_r_once_then_homes(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path, FAKE_STATE='FAULT', FAKE_POSE='HOME', FAKE_GRIP='0.000'), tmp_path)
    m = run_mission(io, allow_arm_motion=True)
    assert m.state == 'DONE', m.fault
    assert [c for c in commands(tmp_path) if c != 'C21STOP'][:3] == ['R', 'H', 'C21READY']


def test_j3_fault_that_stays_is_physical_issue(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path, FAKE_STATE='FAULT', FAKE_POSE='HOME', FAKE_R_FAILS='1'), tmp_path)
    m = run_mission(io, allow_arm_motion=True)
    assert m.state == 'FAULT' and 'PHYSICAL ISSUE' in m.fault
    assert [c for c in commands(tmp_path) if c != 'C21STOP'] == ['R']      # one R, no H


def test_j3_fault_with_arm_motion_off_sends_nothing(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path, FAKE_STATE='FAULT'), tmp_path)
    m = run_mission(io)
    assert m.state == 'FAULT' and 'allow_arm_motion' in m.fault
    assert set(commands(tmp_path)) <= {'C21STOP'}


def test_arm_abort_stops_and_faults(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path, FAKE_ABORT='CLOSE'), tmp_path)
    m = run_mission(io, allow_arm_motion=True)
    assert m.state == 'FAULT' and 'C21 ABORT' in m.fault
    assert 'C21STOP' in commands(tmp_path) and not io.carry


def test_base_motion_during_pickup_stops_arm(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path), tmp_path, base_moves_at='approach')
    m = run_mission(io, allow_arm_motion=True)
    assert m.state == 'FAULT' and 'base moved' in m.fault
    c = commands(tmp_path)
    assert c.index('C21STOP') > c.index('C21MOVE')


def test_failed_plan_never_moves_arm(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path), tmp_path, plan_ok=False)
    m = run_mission(io, allow_arm_motion=True)
    assert m.state == 'FAULT' and 'PLAN_FRESH failed' in m.fault
    assert 'C21MOVE' not in commands(tmp_path)


def test_stale_detection_never_plans(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path), tmp_path, detection='stale')
    m = run_mission(io, allow_arm_motion=True, detection_timeout=1.0)
    assert m.state == 'FAULT' and 'no fresh consistent' in m.fault
    assert 'RUN_PLAN_FRESH' not in m.trail


def test_blocked_c21move_faults(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path, FAKE_ABORT='BLOCKED'), tmp_path)
    m = run_mission(io, allow_arm_motion=True)
    assert m.state == 'FAULT' and 'BLOCKED' in m.fault


def test_off_reference_bag_triggers_fine_alignment(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path), tmp_path, detection='real')
    m = run_mission(io, allow_base_motion=True, **TEST_PARAMS)  # arm motion off -> stops after planning
    # Real Nov-23 bag sits ~8 cm from the reference: the robot tries to correct, the fake
    # detection does not change, so after the allowed iterations it must give up safely.
    assert m.state == 'FAULT' and 'pickup window' in m.fault
    assert len(io.drives) == 1 + 2


def test_stop_request_aborts(arm_dir, tmp_path):
    io = FakeIO(make_bridge(arm_dir, tmp_path), tmp_path)
    m = Mission(io, dict(FAST, allow_arm_motion=True, grip_confirm_timeout=30), log=lambda *_: None)
    t = threading.Thread(target=m.run)
    t.start()
    deadline = time.time() + 15
    while m.state != 'VERIFY_GRIP_AND_LIFT' and time.time() < deadline:
        time.sleep(0.05)
    m.abort.set()
    t.join(5)
    io.bridge.stop()
    assert m.state == 'FAULT' and 'stop requested' in m.fault, (m.trail, m.fault)
    assert not io.carry


def test_base_approach_refuses_without_measured_mount(arm_dir, tmp_path):
    # Default config has NO arm mount (nav URDF must not be used): base approach refuses.
    io = FakeIO(make_bridge(arm_dir, tmp_path), tmp_path)
    m = run_mission(io, allow_arm_motion=True, allow_base_motion=True)
    assert m.state == 'FAULT' and 'not measured' in m.fault and io.drives == []


def test_arm_only_runs_without_mount(arm_dir, tmp_path):
    # Arm-only (no base motion) never needs the mount and reaches the pickup.
    io = FakeIO(make_bridge(arm_dir, tmp_path), tmp_path, detection='real')
    m = run_mission(io, allow_arm_motion=True)
    assert m.state == 'DONE', m.fault


def test_any_bag_size_accepted():
    # 26 Nov: the 0.060-0.095 m handle-gap limit is gone; a bigger bag (0.100 m) passes.
    now = time.time()
    base = dict(REAL_BASE, separation_m=0.100)
    cam = dict(REAL_CAM, timestamp_unix=now)
    assert ac.check_detection(base, cam, 1.0, 1.0, now_mono=1.1, now_unix=now) == []
