"""Offline tests for the 27 Nov swing search (no serial, no motors)."""
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from wei_heng_bag_pickup_orchestrator import arm_bringup_test as T  # noqa: E402


class Bridge:
    """Each A command 'moves' for move_s seconds then reports reached; X stops it."""
    def __init__(self, q, move_s=1.5):
        self.q, self.move_s, self.cmds, self.ev = q, move_s, [], []
        self.moving = None

    def mark(self):
        return len(self.ev)

    def send(self, cmd, recovery=False, operator=False):
        self.cmds.append(cmd)
        if cmd.startswith('A '):
            _, j, t = cmd.split()
            self.moving = (int(j), float(t), time.monotonic())
        elif cmd == 'X' and self.moving:
            self.moving = None
            self.ev.append((0, 0, 'manual_abort', None, 'MANUAL A ABORT'))

    def wait_for(self, kinds, mark, timeout, stop):
        end = time.monotonic() + timeout
        while True:
            if self.moving and time.monotonic() - self.moving[2] >= self.move_s:
                j, t, _ = self.moving
                self.q[j] = t
                self.moving = None
                self.ev.append((0, 0, 'manual_reached', None, 'A%d reached' % j))
            for e in self.ev[mark:]:
                if e[2] in kinds:
                    return e
            if time.monotonic() >= end:
                return None
            time.sleep(0.02)


class Arm:
    def __init__(self):
        self.cam, self.cam_rx, self.base, self.base_rx = None, 0, {'status': 'x'}, 0

    def show(self, status):
        self.cam, self.cam_rx = {'status': status}, time.monotonic()


def make_fakes(monkeypatch, measurable):
    """measurable(q) -> True when the still check should succeed."""
    q = [1.06, -0.35, 0.9, -1.5, -0.2, 0.04]
    br = Bridge(q)
    arm = Arm()
    monkeypatch.setattr(T, 'say', lambda *_: None)
    monkeypatch.setattr(T, 'fresh_detection', lambda a, since, timeout, stop: [] if measurable(q) else ['no'])
    monkeypatch.setattr(T, 'move_axis', lambda b, qn, j, t, stop, timeout=75: q.__setitem__(j, t))
    return q, br, arm


def test_swing_stops_when_bag_appears_mid_swing(monkeypatch):
    q, br, arm = make_fakes(monkeypatch, lambda q: True)
    threading.Timer(0.7, lambda: arm.show('BOTH_CONTACTS_MEASURED')).start()
    assert T.swing_axis(br, arm, lambda: q, 0, 1.81, threading.Event()) is True
    assert 'X' in br.cmds and q[0] != 1.81          # stopped before the end of the swing


def test_swing_without_bag_reaches_the_end(monkeypatch):
    q, br, arm = make_fakes(monkeypatch, lambda q: False)
    assert T.swing_axis(br, arm, lambda: q, 4, 0.5, threading.Event()) is False
    assert q[4] == 0.5 and 'X' not in br.cmds


def test_glimpse_fixed_by_rolling_the_wrist(monkeypatch):
    """Bag in view but not square-on: only measurable after the wrist rolls +0.30."""
    q, br, arm = make_fakes(monkeypatch, lambda q: abs(q[4] - 0.10) < 1e-6)
    threading.Timer(0.7, lambda: arm.show('AUTO_RIM_UNCERTAIN')).start()
    # swing A0; the glimpse stops it, roll_align then rolls A4 -0.20 -> +0.10 and measures
    assert T.swing_axis(br, arm, lambda: q, 0, 1.81, threading.Event()) is True
    assert abs(q[4] - 0.10) < 1e-6


def test_search_plan_base_step_then_all_a3_a4_combinations():
    """User 28 Nov: move the base (A0) one small step, try ALL A3 x A4 combinations there,
    only then step the base again. Moves stay small (one return jump to the left side)."""
    from wei_heng_bag_pickup_orchestrator import arm_checks as ac
    plan = T.search_plan()
    q = list(ac.READY)
    visited, big_a0 = set(), 0
    col_poses = {}
    for j, t in plan:
        step = abs(t - q[j])
        if j == 0 and step > 0.121:
            big_a0 += 1
        if j == 3:
            assert step <= 0.121 + 1e-9
        if j == 4:
            assert step <= 0.301 + 1e-9
        q[j] = t
        col_poses.setdefault(round(q[0], 3), set()).add((round(q[3], 3), round(q[4], 3)))
    assert big_a0 == 1                                              # only the jump back to the left side
    want = {(round(a3, 3), round(a4, 3)) for a3 in T.SWING_A3_LEVELS for a4 in T.SEARCH_A4}
    assert len(col_poses) == 2 * T.SEARCH_A0_STEPS + 1
    for a0, poses in col_poses.items():
        assert want <= poses, a0                                    # every A3 x A4 combo at every base angle


def test_scan_runs_the_small_step_plan(monkeypatch):
    q, br, arm = make_fakes(monkeypatch, lambda q: False)
    seen = []
    monkeypatch.setattr(T, 'swing_axis', lambda b, a, qn, j, t, stop, timeout=75: seen.append((j, t)) or False)
    probs = T.scan_a3(br, arm, lambda: q, lambda *a: True, threading.Event())
    assert probs and 'bag not found' in probs[0]
    assert seen == T.search_plan()


# ---- 28 Nov: missed measurements during the search ---------------------------------------

class HistArm(Arm):
    """Listener fake WITH the 28 Nov history (detector frames + joint angles)."""
    def __init__(self):
        super().__init__()
        from collections import deque
        self.cam_hist, self.joints = deque(maxlen=300), deque(maxlen=200)

    def frame(self, status, conf=0.8, q=None):
        now = time.monotonic()
        c = {'status': status, 'auto_rim_confidence': conf}
        self.cam, self.cam_rx = c, now
        self.cam_hist.append((now, c))
        if q is not None:
            self.joints.append((now, list(q)))


def test_go_back_to_the_pose_where_the_bag_was_measured(monkeypatch):
    """The arm coasts past the good view: it must return to the recorded joint angle."""
    q, br, _ = make_fakes(monkeypatch, lambda q: abs(q[0] - 1.30) < 0.01)
    arm = HistArm()
    seen_at = [1.30, -0.35, 0.9, -1.5, -0.2, 0.04]
    threading.Timer(0.6, lambda: arm.frame(T.MEASURED, q=seen_at)).start()
    assert T.swing_axis(br, arm, lambda: q, 0, 1.81, threading.Event()) is True
    assert 'X' in br.cmds and abs(q[0] - 1.30) < 1e-9


def test_bag_measured_while_waiting_still_between_moves(monkeypatch):
    """16:00:32: 1.7 s of measurements while the bridge refused the next move (not still yet).
    That still pause must count: confirmed there, no move at all."""
    q, br, _ = make_fakes(monkeypatch, lambda q: True)
    arm = HistArm()

    class Blocking(Bridge):
        def send(self, cmd, recovery=False, operator=False):
            if cmd.startswith('A ') and not any(c.startswith('A ') for c in self.cmds):
                self.cmds.append(cmd)
                arm.frame(T.MEASURED)
                self.ev.append((0, 0, 'manual_blocked', None, 'not stationary yet'))
                return
            super().send(cmd, recovery, operator)
    br = Blocking(q)
    assert T.swing_axis(br, arm, lambda: q, 3, -1.38, threading.Event()) is True
    assert q[3] == -1.5 and len([c for c in br.cmds if c.startswith('A ')]) == 1


def test_unconfirmed_sightings_limited_then_move_finishes(monkeypatch):
    """Detector keeps reporting measured frames that never confirm (e.g. converter refuses):
    stop at most MAX_SIGHTING_TRIES times, then finish the move instead of looping forever."""
    q, br, _ = make_fakes(monkeypatch, lambda q: False)
    arm = HistArm()
    done = threading.Event()

    def feed():
        while not done.is_set():
            arm.frame(T.MEASURED)
            time.sleep(0.05)
    threading.Thread(target=feed, daemon=True).start()
    try:
        assert T.swing_axis(br, arm, lambda: q, 0, 1.18, threading.Event()) is False
    finally:
        done.set()
    assert br.cmds.count('X') == T.MAX_SIGHTING_TRIES and q[0] == 1.18


def test_cam_hits_uses_history_confidence_and_window():
    arm = HistArm()
    t0 = time.monotonic()
    arm.frame(T.MEASURED, conf=0.80)
    arm.frame(T.MEASURED, conf=0.50)              # below MIN_CONFIDENCE 0.65
    arm.frame('NO_BAG_RGB')                       # latest message is a flicker
    assert len(T.cam_hits(arm, t0 - 1)) == 1
    assert T.cam_hits(arm, time.monotonic()) == []
    assert T.q_at(arm, t0) is None                # no joint samples


def test_fresh_detection_takes_measured_frame_behind_a_flicker(monkeypatch):
    arm = HistArm()
    since = time.monotonic() - 0.01
    arm.frame(T.MEASURED)
    arm.frame('NO_BAG_RGB')
    arm.base, arm.base_rx = {'status': T.MEASURED}, time.monotonic()
    monkeypatch.setattr(T.ac, 'check_detection',
                        lambda b, c, brx, crx: [] if c['status'] == T.MEASURED else ['flicker'])
    assert T.fresh_detection(arm, since, 0.5, threading.Event()) == []


# ---- 28 Nov (2): bridge auto-restart on stale feedback, plan from the confirmed reading ----

class HealBridge(Bridge):
    """Fake bridge that can 'die' (stale) and be restarted."""
    def __init__(self, q, **kw):
        super().__init__(q, **kw)
        self.restarts, self.up, self.state = 0, True, 'READY'

    def alive(self):
        return self.up

    def stop(self):
        self.up = False

    def start(self):
        self.up, self.restarts = True, self.restarts + 1


def _fast_heal(monkeypatch):
    monkeypatch.setattr(T, 'HEAL_FEEDBACK_S', 1.0)
    real_sleep = time.sleep
    monkeypatch.setattr(T.time, 'sleep', lambda s: real_sleep(min(s, 0.05)))


def test_move_axis_restarts_bridge_on_stale_feedback_and_retries(monkeypatch):
    _fast_heal(monkeypatch)
    monkeypatch.setattr(T, 'say', lambda *_: None)
    q = [1.06, -0.35, 0.9, -1.5, -0.2, 0.04]
    br = HealBridge(q, move_s=0.2)
    first = {'done': False}
    real_send = br.send

    def send(cmd, recovery=False, operator=False):
        if cmd.startswith('A 0') and not first['done']:
            first['done'] = True
            br.cmds.append(cmd)
            br.ev.append((0, 0, 'manual_abort', None, 'MANUAL A ABORT: stale or invalid J2 feedback; X sent'))
            return
        real_send(cmd, recovery, operator)
    br.send = send
    out = T.move_axis(br, lambda: q, 0, 0.85, threading.Event())
    assert br.restarts == 1 and abs(out[0] - 0.85) < 1e-9


def test_swing_restarts_bridge_on_stale_and_keeps_searching(monkeypatch):
    _fast_heal(monkeypatch)
    q, br0, arm = make_fakes(monkeypatch, lambda q: False)
    br = HealBridge(q)
    real_send = br.send

    def send(cmd, recovery=False, operator=False):
        real_send(cmd, recovery, operator)
        if cmd.startswith('A ') and br.restarts == 0:
            br.moving = None
            br.ev.append((0, 0, 'manual_abort', None, 'MANUAL A ABORT: stale or invalid J2 feedback; X sent'))
    br.send = send
    assert T.swing_axis(br, arm, lambda: q, 0, 0.85, threading.Event()) is False
    assert br.restarts == 1


def test_collect_reading_takes_median_of_converter_results():
    arm = HistArm()
    from collections import deque
    arm.base_hist = deque()
    since = time.monotonic() - 0.01
    for dx in (0.000, 0.002, 0.050):                   # one outlier
        b = {'status': T.MEASURED, 'frame': 'base_link', 'left_method': 'DIRECT_MEASUREMENT',
             'right_method': 'DIRECT_MEASUREMENT', 'rim_confidence': 0.8, 'rgb_cloud_delta_ms': 5,
             'separation_m': 0.1, 'left_base_xyz_m': [0.30 + dx, 0.60, -0.08],
             'right_base_xyz_m': [0.40 + dx, 0.60, -0.08]}
        arm.base_hist.append((time.monotonic(), b))
    arm.base = b
    arm.frame(T.MEASURED)
    r = T.collect_reading(arm, since, threading.Event(), window=0.01)
    assert r['samples'] == 3 and abs(r['base']['left_base_xyz_m'][0] - 0.302) < 1e-9
    assert r['camera']['status'] == T.MEASURED and abs(r['base']['separation_m'] - 0.1) < 1e-6


def test_found_bag_saves_reading_and_returns_to_ready_tilt_without_facing_turn(monkeypatch):
    q, br, _ = make_fakes(monkeypatch, lambda q: True)
    arm = HistArm()
    q[3], q[4] = -1.38, 0.10                          # found mid-search, away from READY tilt
    reading = {'base': {'left_base_xyz_m': [0.2, 0.62, -0.08], 'right_base_xyz_m': [0.3, 0.6, -0.08]},
               'camera': {'status': T.MEASURED}, 'saved_unix': time.time(), 'samples': 7}
    monkeypatch.setattr(T, 'collect_reading', lambda a, since, stop, window=1.0: reading)
    monkeypatch.setattr(T, 'swing_axis', lambda *a, **k: True)
    arm.base = reading['base']
    moves = []
    monkeypatch.setattr(T, 'move_axis', lambda b, qn, j, t, stop, timeout=75: moves.append((j, t)) or q.__setitem__(j, t))
    steps = []
    assert T.scan_a3(br, arm, lambda: q, lambda *a: steps.append(a), threading.Event()) == []
    assert arm.saved_reading is reading
    assert [j for j, _ in moves] == [4, 3]             # wrist + reach back to READY; A0 NOT turned
    assert q[0] == 1.06


def test_run_plan_fresh_passes_saved_reading(monkeypatch, tmp_path):
    seen = {}

    class R:
        returncode, stdout = 0, b'FRESH PLAN SAVED'
    def run(cmd, cwd, env, stdout, stderr, timeout):
        seen['env'] = env
        return R()
    monkeypatch.setattr(T.subprocess, 'run', run)
    monkeypatch.setattr(T, 'say', lambda *_: None)
    monkeypatch.setattr(T.ac, 'parse_plan_output', lambda text, rc: [])
    T.run_plan_fresh(tmp_path, tmp_path, lambda *a: True, saved={'base': {}, 'camera': {}, 'saved_unix': 1})
    p = seen['env']['C21_SAVED_DETECTION']
    assert p.startswith(str(tmp_path)) and Path(p).exists()
    T.run_plan_fresh(tmp_path, tmp_path, lambda *a: True)
    assert 'C21_SAVED_DETECTION' not in seen['env']


def test_go_ready_accepts_a0_stall_near_ready(monkeypatch):
    """28 Nov 16:36: C21READY aborted 'A0 no encoder progress' at 1.010 (READY 1.060) and the
    test waited 120 s, then failed. Now: recognised at once, A0 that close is accepted."""
    _fast_heal(monkeypatch)
    steps = []
    q = [0.759, -0.35, 0.9, -1.5, -0.2, 0.04]
    br = HealBridge(q)

    def send(cmd, recovery=False, operator=False):
        br.cmds.append(cmd)
        if cmd == 'C21SYNCOPEN':
            br.ev.append((len(br.ev) + 1, 0, 'home_done', None, 'HOMING + GSYNC COMPLETE'))
        elif cmd == 'C21READY':
            q[0] = 1.0096
            br.ev.append((len(br.ev) + 1, 0, 'ready_aborted', None, 'RETURN ABORTED: A0 no encoder progress'))
    br.send = send
    br.mark = lambda: len(br.ev)

    def wait_for(kinds, mark, timeout, stop):
        for e in br.ev[mark:]:
            if e[2] in kinds:
                return e
        return None
    br.wait_for = wait_for
    t0 = time.monotonic()
    assert T.go_ready(br, lambda: q, lambda *a: steps.append(a) or a[1], threading.Event()) is True
    assert time.monotonic() - t0 < 20 and br.cmds.count('C21READY') == 1
    assert T.ready_tilt_ok([1.20, -0.35, 0.9, -1.5, -0.2, 0.04]) is False   # 0.14 off: not accepted
