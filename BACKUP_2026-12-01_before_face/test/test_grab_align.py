"""28 Nov: wheel alignment for the grab (turn + drive so the bag sits on the friend's reference
grasp spot; the arm's base joint A0 then hardly moves). Offline, no ROS."""
import math
import sys
import threading
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from wei_heng_bag_pickup_orchestrator import arm_checks as ac  # noqa: E402
from wei_heng_bag_pickup_orchestrator.geometry import ArmMount, Pose2D, base_move_to_reference, wrap  # noqa: E402

MOUNT = ArmMount(0.13, 0.0, -1.0524)          # hand-measured mount (27 Nov)
REF = ac.REFERENCE_MID[:2]


def _bag_before(turn, fwd):
    """Bag (arm frame) that the move (turn, then forward) brings exactly onto REF."""
    r = MOUNT.arm_to_base(*REF)
    m = Pose2D(0.0, 0.0, turn).apply(r[0] + fwd, r[1])          # undo the move
    return Pose2D(MOUNT.x, MOUNT.y, MOUNT.yaw).inverse_apply(*m)


@pytest.mark.parametrize('turn,fwd', [(0.10, 0.05), (-0.20, -0.08), (0.0, 0.12), (0.30, 0.0), (-0.05, -0.02)])
def test_alignment_recovers_the_move(turn, fwd):
    t, f, err = base_move_to_reference(_bag_before(turn, fwd), REF, MOUNT)
    assert abs(wrap(t - turn)) < 1e-9 and abs(f - fwd) < 1e-9 and err > 0


def test_bag_already_on_the_spot_needs_nothing():
    t, f, err = base_move_to_reference(REF, REF, MOUNT)
    assert abs(t) < 1e-9 and abs(f) < 1e-9 and err < 1e-9


def test_bag_beside_the_robot_has_no_solution():
    # reference spot is ~1.3 cm left of straight ahead: only a bag closer than that to the robot
    # centre has no turn+drive solution (big-but-valid moves are refused by grab_test's limits)
    beside = Pose2D(MOUNT.x, MOUNT.y, MOUNT.yaw).inverse_apply(0.0, 0.005)
    assert base_move_to_reference(beside, REF, MOUNT) is None


# ---- closed loop on a simulated robot (wheels slip 15 %, base cannot turn < 1 deg) -----------

class SimIO:
    """Robot on a floor with a bag; arm server answering MEASURE / PICKUP / LOWER / RELEASE."""
    def __init__(self, bag_world):
        self.pose = Pose2D(0.0, 0.0, 0.0)
        self.bag = bag_world
        self.st = {'seq': 1, 'state': 'IDLE'}
        self.drives, self.said = [], []

    def _set(self, **kw):
        self.st = dict(seq=self.st['seq'] + 1, **kw)

    def arm_state(self):
        return dict(self.st)

    def arm_start(self):
        pass

    def arm_cmd(self, cmd):
        s = self.st['state']
        if cmd == 'MEASURE':
            b = self.pose.inverse_apply(*self.bag)                          # base_footprint
            a = Pose2D(MOUNT.x, MOUNT.y, MOUNT.yaw).inverse_apply(*b)       # arm base_link
            self._set(state=s, last='MEASURE', result='ok', mid=[a[0], a[1], -0.14], samples=10)
        elif cmd == 'PICKUP':
            b = self.pose.inverse_apply(*self.bag)
            r = MOUNT.arm_to_base(*REF)
            self.pick_error = math.hypot(b[0] - r[0], b[1] - r[1])
            self._set(state='HOLDING', result='likely_held')
        elif cmd == 'LOWER':
            self._set(state='LOWERED', result='ok')
        elif cmd == 'RELEASE':
            self._set(state='IDLE', result='ok')

    def drive(self, segs, abort, stop_at_front=None):
        self.drives.append(segs)
        x, y, yaw = self.pose.x, self.pose.y, self.pose.yaw
        for kind, a in segs:
            a *= 0.85                                                         # wheels fall short
            if kind == 'rotate':
                yaw += a
            else:
                x, y = x + a * math.cos(yaw), y + a * math.sin(yaw)
        self.pose = Pose2D(x, y, yaw)
        return True

    def base_stationary(self, s):
        return True

    def announce(self, text):
        self.said.append(text)


def test_closed_loop_brings_the_bag_onto_the_reference_spot(monkeypatch):
    from wei_heng_bag_pickup_orchestrator import help_me_carry_task as H
    monkeypatch.setattr(H, 'load_mount', lambda: MOUNT)
    monkeypatch.setattr(H, 'say', lambda *_: None)
    monkeypatch.setitem(H.GRAB, 'settle_s', 0.0)
    r = MOUNT.arm_to_base(*REF)
    io = SimIO(bag_world=Pose2D(0, 0, 0.15).apply(r[0] + 0.10, r[1]))     # 10 cm far, 8.6 deg off
    assert H.grab_test(io, threading.Event()) == 0
    assert io.pick_error <= H.GRAB['tol_m'] + 1e-9
    assert 2 <= len(io.drives) <= H.GRAB['rounds']
    assert 'I am lining up with the bag.' in io.said


def test_too_big_correction_refuses_instead_of_driving(monkeypatch):
    from wei_heng_bag_pickup_orchestrator import help_me_carry_task as H
    monkeypatch.setattr(H, 'load_mount', lambda: MOUNT)
    monkeypatch.setattr(H, 'say', lambda *_: None)
    r = MOUNT.arm_to_base(*REF)
    io = SimIO(bag_world=Pose2D(0, 0, 0.9).apply(r[0], r[1]))              # 52 deg off to the side
    assert H.grab_test(io, threading.Event()) == 1
    assert io.drives == []


def test_release_waits_for_the_arm_to_settle(monkeypatch):
    """28 Nov 22:58: C21SUPPORTED right after LOWERING DONE got 'BLOCKED: robot not stationary
    yet' and the server then waited 240 s. Now it retries until the bridge accepts."""
    from wei_heng_bag_pickup_orchestrator import arm_server as S
    monkeypatch.setattr(S, 'SETTLE_WAIT_S', 0.0)
    monkeypatch.setattr(S.time, 'sleep', lambda s: None)
    monkeypatch.setattr(S, 'say', lambda *_: None)

    class B:
        def __init__(self, answers):
            self.answers, self.sent = list(answers), []

        def mark(self):
            return len(self.sent)

        def send(self, cmd, operator=False):
            self.sent.append(cmd)

        def wait_for(self, names, mark, timeout, stop):
            kind, text = self.answers.pop(0)
            return (0, 0, kind, None, text)
    b = B([('blocked', 'robot not stationary yet')] * 2 + [('complete', 'C21 COMPLETE: bag released')])
    ev = S.send_settled(b, 'C21SUPPORTED', {'complete', 'abort'}, 240, threading.Event())
    assert ev[2] == 'complete' and b.sent == ['C21SUPPORTED'] * 3
    b = B([('blocked', 'not at original floor-level pickup position')])
    ev = S.send_settled(b, 'C21SUPPORTED', {'complete', 'abort'}, 240, threading.Event())
    assert ev[2] == 'blocked' and len(b.sent) == 1                 # a real refusal: reported at once


# ---- 29 Nov: realistic far grab (D455 -> drive -> arm camera -> blind nudge -> shifted reading) --

def test_shifted_reading_lands_on_the_reference_after_the_move():
    from wei_heng_bag_pickup_orchestrator.geometry import arm_point_after_move
    for turn, fwd in [(0.1, 0.05), (-0.2, -0.08), (0.0, 0.12)]:
        bag = list(_bag_before(turn, fwd)) + [-0.14]
        t, f, _ = base_move_to_reference(bag[:2], REF, MOUNT)
        after = arm_point_after_move(bag, t, f, MOUNT)
        assert math.hypot(after[0] - REF[0], after[1] - REF[1]) < 1e-9 and after[2] == -0.14


def test_move_between_odometry_poses():
    from wei_heng_bag_pickup_orchestrator.geometry import move_between
    p0 = Pose2D(1.0, 2.0, 0.3)
    p1 = Pose2D(*Pose2D(1.0, 2.0, 0.3 + 0.2).apply(0.15, 0.0), 0.5)     # turn 0.2 then 15 cm
    t, f = move_between(p0, p1)
    assert abs(t - 0.2) < 1e-9 and abs(f - 0.15) < 1e-9


class FarSim(SimIO):
    """SimIO + D455 bag positions (with a 4 cm error) + odometry pose + reading files."""
    def __init__(self, bag_world, tmp):
        super().__init__(bag_world)
        self.tmp = tmp
        self.st = {'seq': 1, 'state': 'HOMED'}
        from types import SimpleNamespace
        self.rio = SimpleNamespace(nav=SimpleNamespace(pose_in=lambda frame: self.pose))

    def bags_in(self, frame, timeout=1.5):
        self.d455_looked = True
        b = self.pose.inverse_apply(*self.bag)
        return [(b[0] + 0.04, b[1] - 0.02)]                                  # D455 is coarse

    def arm_cmd(self, cmd):
        import json
        if cmd == 'READY':
            self._set(state='IDLE', result='ok')
            return
        if cmd == 'RECOVER':
            self.recovered = True
            self._set(state='IDLE', result='ok', q=[1.06, -0.35, 0.90, -1.50, -0.20, 0.04])
            return
        if cmd == 'HOME':
            self.homed_before_d455 = not getattr(self, 'd455_looked', False)
            self._set(state='HOMED', result='ok', q=[0.05, 0.30, -1.20, 1.26, -1.52, 0.04])
            return
        if cmd == 'MEASURE':
            b = self.pose.inverse_apply(*self.bag)
            if b[0] < 0.75:                                                  # too close for the arm camera
                self._set(state='IDLE', last='MEASURE', result='fail', detail='no detection')
                return
            a = Pose2D(MOUNT.x, MOUNT.y, MOUNT.yaw).inverse_apply(*b)
            # handle line = the friend's reference direction (REF_YAW -31.8 deg): the bag is square
            reading = {'base': {'left_base_xyz_m': [a[0] - 0.0319, a[1] + 0.0198, -0.14],
                                'right_base_xyz_m': [a[0] + 0.0319, a[1] - 0.0198, -0.14]},
                       'camera': {}, 'saved_unix': 0, 'samples': 12}
            rf = self.tmp / 'measure_reading.json'
            rf.write_text(json.dumps(reading))
            self._set(state='IDLE', last='MEASURE', result='ok', mid=[a[0], a[1], -0.14],
                      samples=12, reading_file=str(rf))
            return
        if cmd == 'PICKUP_SAVED':
            r = json.loads((self.tmp / 'pickup_reading.json').read_text())['base']
            mid = [(r['left_base_xyz_m'][i] + r['right_base_xyz_m'][i]) / 2 for i in range(2)]
            b = self.pose.inverse_apply(*self.bag)
            truth = Pose2D(MOUNT.x, MOUNT.y, MOUNT.yaw).inverse_apply(*b)
            self.reading_error = math.hypot(mid[0] - truth[0], mid[1] - truth[1])
            told = MOUNT.arm_to_base(*mid)
            refb = MOUNT.arm_to_base(*REF)
            self.told_from_ref = math.hypot(told[0] - refb[0], told[1] - refb[1])
            tb = json.loads((self.tmp / 'pickup_reading.json').read_text())['true_base']
            tmid = [(tb['left_base_xyz_m'][i] + tb['right_base_xyz_m'][i]) / 2 for i in range(2)]
            self.true_error = math.hypot(tmid[0] - truth[0], tmid[1] - truth[1])
            ref = MOUNT.arm_to_base(*REF)
            from wei_heng_bag_pickup_orchestrator.help_me_carry_task import FAR
            self.pick_error = math.hypot(b[0] - ref[0] - FAR['grasp_offset_m'], b[1] - ref[1])
            self.bag_dist_from_ref = b[0] - ref[0]
            self._set(state='HOLDING', result='likely_held')
            return
        super().arm_cmd(cmd)

    def base_stationary(self, s):
        return True


def test_far_grab_full_chain(monkeypatch, tmp_path):
    from wei_heng_bag_pickup_orchestrator import help_me_carry_task as H
    monkeypatch.setattr(H, 'load_mount', lambda: MOUNT)
    monkeypatch.setattr(H, 'say', lambda *_: None)
    monkeypatch.setattr(H, 'LOG_DIR', tmp_path)
    monkeypatch.setattr(H.time, 'sleep', lambda s: None)
    io = FarSim(bag_world=Pose2D(0, 0, 0.1).apply(1.5, 0.0), tmp=tmp_path)  # 1.5 m ahead, slightly left
    assert H.grab_test_far(io, threading.Event()) == 0
    x = H.FAR['grasp_offset_m']
    assert io.true_error < 1e-6               # true_base (grip check) = where the bag really is
    assert abs(io.reading_error - x) < 0.005  # 29 Nov: the planner is told X closer (X left out)
    assert io.told_from_ref < 0.04            # planner sees ~the reference spot: the validated motion
    assert len(io.drives) >= 2                # (centring turn) look spot drive, then the blind final nudge
    assert io.homed_before_d455               # arm folded out of the D455's view before it looked
    assert getattr(io, 'recovered', False)    # 29 Nov (user): READY first, then HOME
    off = H.FAR['grasp_offset_m']             # 29 Nov (user): parked this much further out
    assert off - 0.01 < io.bag_dist_from_ref < off + 0.03   # (sim wheels fall 15 % short)


def test_far_grab_backs_up_when_the_bag_is_in_the_blind_zone(monkeypatch, tmp_path):
    """29 Nov run 4: the bag was still right in front (released there) -> the D455 saw nothing.
    Now the robot backs up and looks again, then does the whole chain."""
    from wei_heng_bag_pickup_orchestrator import help_me_carry_task as H
    monkeypatch.setattr(H, 'load_mount', lambda: MOUNT)
    monkeypatch.setattr(H, 'say', lambda *_: None)
    monkeypatch.setattr(H, 'LOG_DIR', tmp_path)
    monkeypatch.setattr(H.time, 'sleep', lambda s: None)

    class Blind(FarSim):
        def bags_in(self, frame, timeout=1.5):
            b = self.pose.inverse_apply(*self.bag)
            return [] if b[0] < 0.9 else super().bags_in(frame, timeout)    # D455 blind zone
    io = Blind(bag_world=(0.75, 0.0), tmp=tmp_path)
    assert H.grab_test_far(io, threading.Event()) == 0
    assert io.drives[0] == [('forward', -H.FAR['find_back_step_m'])]   # 30 Nov: small steps, not one fixed reverse
    assert any('moving back' in s for s in io.said)


def test_far_pickup_takes_the_pointed_bag_not_the_one_straight_ahead(monkeypatch, tmp_path):
    """29 Nov: two bags at the car. The mission passes the POINTED one; the D455 must pick the
    bag nearest to it (within 0.6 m), never the decoy straight ahead."""
    from wei_heng_bag_pickup_orchestrator import help_me_carry_task as H
    monkeypatch.setattr(H, 'load_mount', lambda: MOUNT)
    monkeypatch.setattr(H, 'say', lambda *_: None)
    monkeypatch.setattr(H, 'LOG_DIR', tmp_path)
    monkeypatch.setattr(H.time, 'sleep', lambda s: None)
    target_world = (1.6, 0.55)                       # pointed bag, to the left
    decoy_world = (1.6, 0.0)                         # straight ahead (what the old code would take)

    class Two(FarSim):
        def bags_in(self, frame, timeout=1.5):
            self.d455_looked = True
            return [(b[0] + 0.04, b[1] - 0.02) for b in
                    (self.pose.inverse_apply(*decoy_world), self.pose.inverse_apply(*self.bag))]
    io = Two(bag_world=target_world, tmp=tmp_path)
    exp = io.pose.inverse_apply(*target_world)
    st = H.far_pickup(io, threading.Event(), expect_base_xy=exp)
    assert st['state'] == 'HOLDING', st
    first = io.drives[0]
    assert first[0][0] == 'rotate' and first[0][1] > 0.25     # turned ~19 deg towards the pointed bag
    # without an expectation the same scene would drive at the decoy (small turn)
    io2 = Two(bag_world=target_world, tmp=tmp_path)
    H.far_pickup(io2, threading.Event())
    assert abs(io2.drives[0][0][1]) < 0.1 if io2.drives and io2.drives[0][0][0] == 'rotate' else True


def test_far_pickup_refuses_when_the_pointed_bag_is_not_seen(monkeypatch, tmp_path):
    from wei_heng_bag_pickup_orchestrator import help_me_carry_task as H
    monkeypatch.setattr(H, 'load_mount', lambda: MOUNT)
    monkeypatch.setattr(H, 'say', lambda *_: None)
    monkeypatch.setattr(H, 'LOG_DIR', tmp_path)
    monkeypatch.setattr(H.time, 'sleep', lambda s: None)

    class OnlyDecoy(FarSim):
        def bags_in(self, frame, timeout=1.5):
            self.d455_looked = True
            return [(2.0, 0.0)]                       # a different bag, 2 m ahead
    io = OnlyDecoy(bag_world=(1.6, 0.9), tmp=tmp_path)
    st = H.far_pickup(io, threading.Event(), expect_base_xy=(1.6, 0.9))
    assert st['state'] == 'FAILED' and 'not seen' in st['detail']
    assert all(seg[0][0] == 'forward' and seg[0][1] < 0 for seg in io.drives)   # only backed up, never drove at the decoy


# ---- 29 Nov (user): align first (face the bag square-on), then the usual far-pickup chain ----

class AlignSim(FarSim):
    """FarSim with an exact drive, a map pose, and a D455 face fit: the bag's face points along
    `face_heading` (world); the normal points towards the robot."""
    def __init__(self, bag_world, tmp, face_heading, face=True):
        super().__init__(bag_world=bag_world, tmp=tmp)
        self.face_heading, self.face_ok = face_heading, face
        self.faces = 0

    def robot_pose(self):
        return self.pose

    def bag_face(self, near_xy, timeout=2.5):
        self.faces += 1
        if not self.face_ok:
            return None
        return self.bag, math.atan2(math.sin(self.face_heading + math.pi), math.cos(self.face_heading + math.pi))

    def drive(self, segs, abort, stop_at_front=None):               # exact wheels
        self.drives.append(segs)
        x, y, yaw = self.pose.x, self.pose.y, self.pose.yaw
        for kind, a in segs:
            if kind == 'rotate':
                yaw += a
            else:
                x, y = x + a * math.cos(yaw), y + a * math.sin(yaw)
        self.pose = Pose2D(x, y, yaw)
        return True


def _align_env(monkeypatch, tmp_path):
    from wei_heng_bag_pickup_orchestrator import help_me_carry_task as H
    monkeypatch.setattr(H, 'load_mount', lambda: MOUNT)
    monkeypatch.setattr(H, 'say', lambda *_: None)
    monkeypatch.setattr(H, 'LOG_DIR', tmp_path)
    monkeypatch.setattr(H.time, 'sleep', lambda s: None)
    return H


def test_far_pickup_faces_a_turned_bag_square_on(monkeypatch, tmp_path):
    H = _align_env(monkeypatch, tmp_path)
    io = AlignSim(bag_world=(1.9, 0.3), tmp=tmp_path, face_heading=0.55)    # face turned ~31 deg
    st = H.far_pickup(io, threading.Event())
    assert st['state'] == 'HOLDING', st
    assert abs(io.pose.yaw - 0.55) < 0.10            # the robot ends up FACING the bag's face direction
    assert len(io.drives) >= 3                         # line-up drive + look spot + final nudge


def test_far_pickup_without_a_face_fit_behaves_as_before(monkeypatch, tmp_path):
    H = _align_env(monkeypatch, tmp_path)
    io = AlignSim(bag_world=(1.9, 0.3), tmp=tmp_path, face_heading=0.55, face=False)
    st = H.far_pickup(io, threading.Event())
    assert st['state'] == 'HOLDING', st
    assert io.faces == 3 and not any(len(d) == 3 for d in io.drives)   # 30 Nov: 3 looks (backing off 0.2 m between), no line-up drive


def test_far_pickup_skips_the_line_up_when_already_square(monkeypatch, tmp_path):
    H = _align_env(monkeypatch, tmp_path)
    bearing = math.atan2(0.3, 1.9)
    io = AlignSim(bag_world=(1.9, 0.3), tmp=tmp_path, face_heading=bearing + 0.03)   # 1.7 deg off (skip below 3 deg)
    st = H.far_pickup(io, threading.Event())
    assert st['state'] == 'HOLDING', st
    assert not any(len(d) == 3 for d in io.drives)   # no 3-part line-up drive


def test_far_pickup_ignores_a_face_that_looks_sideways(monkeypatch, tmp_path):
    H = _align_env(monkeypatch, tmp_path)
    bearing = math.atan2(0.3, 1.9)
    io = AlignSim(bag_world=(1.9, 0.3), tmp=tmp_path, face_heading=bearing + 1.4)    # 80 deg: the side
    st = H.far_pickup(io, threading.Event())
    assert st['state'] == 'HOLDING', st
    assert not any(len(d) == 3 for d in io.drives)   # no 3-part line-up drive   # no driving around to the side
