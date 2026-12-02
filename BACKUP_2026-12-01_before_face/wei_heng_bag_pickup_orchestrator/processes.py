"""Start, watch and stop the existing arm programs without changing them.

* `ManagedProcess`: any long-running command in its own process group, own env
  (ROS_DOMAIN_ID 0 or 37, PYTHONNOUSERSITE=1), output captured to a log file.
* `ArmBridge`: Wei Heng's serial bridge (RUN_CYCLE.sh). It only reads commands when
  stdin is a TTY, so we give it a pseudo-terminal and type commands into it, exactly
  as the operator used to. Its printed lines are parsed into events.
"""
import collections
import os
import pty
import re
import signal
import subprocess
import termios
import threading
import time
from pathlib import Path


def arm_env(domain, extra=None, user_site=False):
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = str(domain)
    # ~/.local NumPy 2.2 breaks system SciPy used by the arm planner (seen 25 Nov).
    # Exception: the V2.3 detector needs ultralytics, which lives only in ~/.local,
    # and it does not import SciPy (checked 26 Nov) -> user_site=True for it.
    if user_site:
        env.pop('PYTHONNOUSERSITE', None)
    else:
        env['PYTHONNOUSERSITE'] = '1'
    env.pop('ROS_LOCALHOST_ONLY', None)
    # Arm stack runs on ROS's default middleware (FastDDS), as on the friend's laptop.
    # The nav setup's CycloneDDS loopback config drops the arm camera's big best-effort
    # point clouds (detector got 0 frames, 26 Nov); nav config stays untouched.
    env.pop('RMW_IMPLEMENTATION', None)
    env.pop('CYCLONEDDS_URI', None)
    env.update(extra or {})
    return env


def port_owners(port):
    """PIDs (other than ours) that have `port` open. Linux /proc scan, no extra tools."""
    try:
        target = os.path.realpath(port)
    except OSError:
        return []
    owners = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        if int(pid) == os.getpid():
            continue
        fd_dir = '/proc/%s/fd' % pid
        try:
            for fd in os.listdir(fd_dir):
                try:
                    if os.path.realpath(os.path.join(fd_dir, fd)) == target:
                        owners.append(int(pid))
                        break
                except OSError:
                    pass
        except OSError:
            pass
    return owners


class ManagedProcess:
    def __init__(self, name, cmd, cwd=None, env=None, log_dir=None, stdin=None):
        self.name, self.cmd, self.cwd, self.env = name, cmd, cwd, env
        self.log_dir = Path(log_dir or '/tmp')
        self.stdin = subprocess.DEVNULL if stdin is None else stdin
        self.proc = None
        self.started_at = None
        self.lines = collections.deque(maxlen=400)
        self._listeners = []
        self._lock = threading.Lock()

    def add_listener(self, fn):
        self._listeners.append(fn)

    def start(self):
        if self.alive():
            return
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.log_path = self.log_dir / ('%s_%s.log' % (self.name, time.strftime('%Y%m%d_%H%M%S')))
        self.proc = subprocess.Popen(
            self.cmd, cwd=self.cwd, env=self.env, stdin=self.stdin,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True)
        self.started_at = time.monotonic()
        threading.Thread(target=self._pump, daemon=True, name='pump-' + self.name).start()

    def _pump(self):
        with open(self.log_path, 'a', encoding='utf-8', errors='replace') as log:
            for raw in iter(self.proc.stdout.readline, b''):
                line = raw.decode('utf-8', 'replace').rstrip('\r\n')
                log.write(line + '\n')
                log.flush()
                with self._lock:
                    self.lines.append(line)
                for fn in self._listeners:
                    try:
                        fn(line)
                    except Exception:  # a listener bug must not kill the pump
                        pass

    def alive(self):
        return self.proc is not None and self.proc.poll() is None

    def stop(self, timeout=8.0):
        """SIGINT the whole group (like Ctrl+C in the old terminal), then escalate."""
        if not self.alive():
            return
        for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(self.proc.pid, sig)
            except ProcessLookupError:
                return
            try:
                self.proc.wait(wait)
                return
            except subprocess.TimeoutExpired:
                continue

    def tail(self, n=20):
        with self._lock:
            return list(self.lines)[-n:]


# Lines printed by arm_serial_ros_c20k.py / cycle_gate_c21*.py / home_ready_gate_c21g.py /
# posthome_gsync_c21d.py (ACTIVE_C21N, 22-23 Nov). Matched as substrings.
EVENT_PATTERNS = [
    ('connected', re.compile(r'^\[CONNECTED\]')),
    ('state', re.compile(r'^\[ESP32 STATE\] \S+ -> (UNHOMED|HOMING|READY|FAULT)')),
    ('home_done', re.compile(r'HOMING \+ (AUTO )?GSYNC COMPLETE')),
    ('home_failed', re.compile(r'AUTO GSYNC FAILED|H BLOCKED')),
    ('ready_done', re.compile(r'RETURN READY COMPLETE')),
    ('ready_blocked', re.compile(r'C21READY BLOCKED')),
    # 28 Nov: 'RETURN ABORTED: A0 no encoder progress' was not recognised -> 120 s wait for nothing
    ('ready_aborted', re.compile(r'RETURN ABORTED')),
    ('c21n_banner', re.compile(r'\[C21N\] ACTIVE \+13mm FORWARD / LEFT 15mm')),
    ('move_blocked', re.compile(r'C21START BLOCKED|C21MOVE BLOCKED|BLOCKED: C21 approach/cycle already running')),
    ('approach_done', re.compile(r'V6 APPROACH COMPLETE')),
    ('align_pass', re.compile(r'V6 AUTO ALIGNMENT PASS')),
    ('hold', re.compile(r'V6 AUTO LIFT HOLD')),
    ('v7_hold', re.compile(r'V7 LIFTED HOLD COMPLETE')),
    ('v7_trial', re.compile(r'V7 OPERATOR TRIAL')),
    ('abort', re.compile(r'C21 ABORT:')),
    ('manual_blocked', re.compile(r'A BLOCKED|C21SYNCOPEN BLOCKED|R BLOCKED')),
    ('manual_abort', re.compile(r'MANUAL A ABORT')),
    ('manual_reached', re.compile(r'A\d reached .*stationary confirmation complete')),
    ('manual_noop', re.compile(r'A already at desired target')),
    ('lower_done', re.compile(r'LOWERING DONE')),
    ('complete', re.compile(r'C21 COMPLETE: bag released')),
    ('serial_error', re.compile(r'SerialException|Close other port owners|Permission denied')),
    # 28 Nov: the bridge's own refusals ('[C21C] BLOCKED: robot not stationary yet', ...) so
    # operator commands are retried / reported instead of waited on for minutes
    ('blocked', re.compile(r'\] BLOCKED: (.*)')),
]


def classify(line):
    out = []
    for name, rx in EVENT_PATTERNS:
        m = rx.search(line)
        if m:
            out.append((name, m.group(1) if m.groups() else None))
    return out


# What the orchestrator itself may type. Bag-lowering/release (C21GRIP OK, C21SUPPORTED)
# are ONLY sent on an explicit operator request, never by the state machine.
AUTO_COMMANDS = {'H', 'R', 'C21READY', 'C21MOVE', 'C21STATUS', 'C21STOP', 'X', '?'}
OPERATOR_COMMANDS = AUTO_COMMANDS | {'C21GRIP OK', 'C21SUPPORTED', 'E'}
# Recovery to READY after a failed pickup (friend's own guarded commands; bridge re-checks).
RECOVERY_COMMANDS = {'C21SYNCOPEN'}
MANUAL_AXIS = re.compile(r'^A [0-4] -?\d+(\.\d+)?$')


class ArmBridge:
    """The single serial owner. Refuses to start if another process holds the port."""

    def __init__(self, active_dir, port, log_dir, postlift_mode='V6', launcher='RUN_CYCLE.sh'):
        if postlift_mode.upper() != 'V6':
            # V7 is offline-tested only; the operator-trial bypass must never run unattended.
            raise ValueError('only C21_POSTLIFT_MODE=V6 is allowed under orchestration')
        self.active_dir = Path(active_dir)
        self.port = port
        self.master_fd = None
        env = arm_env(0, {'C21_POSTLIFT_MODE': 'V6'})
        env.pop('C21_V7_OPERATOR_TRIAL', None)
        self._env = env
        self._log_dir = log_dir
        self._launcher = launcher
        self.proc = None
        self.events = collections.deque(maxlen=500)
        self.state = None
        self._cond = threading.Condition()
        self._seq = 0

    def start(self):
        if self.proc is not None and self.proc.alive():
            return
        owners = port_owners(self.port) if os.path.exists(self.port) else []
        if owners:
            raise RuntimeError('serial port %s already open by PID %s; stop it first (one bridge only)'
                               % (self.port, owners))
        master, slave = pty.openpty()
        # Canonical line mode (the bridge uses readline) but no echo: nobody reads the
        # master side, so echoed text would only pile up in the kernel buffer.
        attrs = termios.tcgetattr(slave)
        attrs[3] &= ~termios.ECHO
        termios.tcsetattr(slave, termios.TCSANOW, attrs)
        self.master_fd = master
        self.proc = ManagedProcess('arm_bridge', ['bash', str(self.active_dir / self._launcher)],
                                   cwd=str(self.active_dir), env=self._env,
                                   log_dir=self._log_dir, stdin=slave)
        self.proc.add_listener(self._on_line)
        self.proc.start()
        os.close(slave)

    def _on_line(self, line):
        for name, arg in classify(line):
            with self._cond:
                self._seq += 1
                if name == 'state':
                    self.state = arg
                self.events.append((self._seq, time.monotonic(), name, arg, line))
                self._cond.notify_all()

    def mark(self):
        with self._cond:
            return self._seq

    def wait_for(self, names, since, timeout, abort=None):
        """Wait for the first event in `names` newer than `since`. Returns the event or None."""
        deadline = time.monotonic() + timeout
        with self._cond:
            while True:
                for ev in self.events:
                    if ev[0] > since and ev[2] in names:
                        return ev
                left = deadline - time.monotonic()
                if left <= 0 or (abort is not None and abort.is_set()) or not self.alive():
                    return None
                self._cond.wait(min(left, 0.2))

    def send(self, cmd, operator=False, recovery=False):
        cmd = cmd.strip().upper()
        allowed = OPERATOR_COMMANDS if operator else AUTO_COMMANDS
        if recovery and (cmd in RECOVERY_COMMANDS or MANUAL_AXIS.match(cmd)):
            allowed = {cmd}
        if cmd not in allowed:
            raise ValueError('command %r not allowed here' % cmd)
        if not self.alive():
            raise RuntimeError('arm bridge not running')
        os.write(self.master_fd, (cmd + '\n').encode('ascii'))

    def alive(self):
        return self.proc is not None and self.proc.alive()

    def tail(self, n=20):
        return self.proc.tail(n) if self.proc else []

    def stop(self):
        if self.alive():
            try:
                self.send('C21STOP')
                time.sleep(0.3)
            except Exception:
                pass
            self.proc.stop()
        if self.master_fd is not None:
            try:
                os.close(self.master_fd)
            except OSError:
                pass
            self.master_fd = None


class ArmInitError(Exception):
    pass


def init_arm(bridge, log=print, abort=None, connect_timeout=20.0, home_timeout=240.0):
    """User rule (26 Nov): at initialization, J3 FAULT -> send R once -> H.
    If J3 is still there after that one R, stop: the arm has a physical problem.
    UNHOMED -> H. HOMING -> wait. Homing happens at most once here."""
    deadline = time.monotonic() + connect_timeout
    while bridge.state is None:
        if not bridge.alive():
            raise ArmInitError('arm bridge exited: ' + ' | '.join(bridge.tail(5)))
        if time.monotonic() > deadline:
            raise ArmInitError('no arm feedback (is the arm ESP32 plugged in and powered?)')
        time.sleep(0.1)
    # Opening the port resets the ESP32; a command sent during its boot is lost
    # ('F unknown command' seen 26 Nov 23:36). Let it finish booting first.
    time.sleep(2.0)
    # 27 Nov: after every fresh plug the FIRST command arrived garbled ('F unknown command
    # ' '/'J'/'2'), losing an R or H. Send the harmless info request first to absorb it.
    bridge.send('?')
    time.sleep(1.0)
    if bridge.state == 'FAULT':
        log('arm reports J3 FAULT at start: sending R once')
        mark = bridge.mark()
        bridge.send('R')
        ev = bridge.wait_for({'state'}, mark, 8.0, abort)
        if ev is None or ev[3] == 'FAULT':
            raise ArmInitError('arm still J3 FAULT after one R: PHYSICAL ISSUE, inspect the arm '
                               '(power, E-stop, wiring, jammed joint) before trying again')
        settle = bridge.mark()
        again = bridge.wait_for({'state'}, settle, 2.0, abort)
        if again is not None and again[3] == 'FAULT':
            raise ArmInitError('arm went back to J3 FAULT right after R: PHYSICAL ISSUE, inspect the arm')
        log('fault cleared, arm now %s' % bridge.state)
    if bridge.state == 'HOMING':
        ev = bridge.wait_for({'home_done', 'home_failed', 'state'}, bridge.mark(), home_timeout, abort)
    if bridge.state == 'UNHOMED':
        log('arm unhomed: sending H (homing moves the arm and opens the gripper)')
        mark = bridge.mark()
        bridge.send('H')
        started = bridge.wait_for({'state', 'home_done', 'home_failed', 'abort'}, mark, 8.0, abort)
        if started is None:
            # 27 Nov: the first command after a fresh plug can arrive garbled ('F unknown
            # command'), but the bridge still marks homing as in progress and BLOCKS a second
            # H. X (stop) clears that lock; then H once more.
            log('homing did not start (command garbled?): X to clear, then H once more')
            bridge.send('X')
            time.sleep(1.5)
            mark = bridge.mark()
            bridge.send('H')
        ev = bridge.wait_for({'home_done', 'home_failed', 'abort'}, mark, home_timeout, abort)
        if ev is None:
            raise ArmInitError('homing did not finish in %.0f s' % home_timeout)
        if ev[2] != 'home_done':
            # 27 Nov: homing itself finished (firmware READY = homed) but the friend's AUTO
            # GSYNC refused because a joint settled >0.005 rad afterwards. That is not a homing
            # fault: carry on; bring_up() re-runs the gripper sync (C21SYNCOPEN) next.
            if (bridge.state == 'READY' and 'joint position changed' in ev[4]):
                log('homing done; post-homing gripper sync refused (small settle): will re-sync')
                return
            raise ArmInitError('homing failed: ' + ev[4])
        if bridge.state == 'FAULT':
            raise ArmInitError('arm went to J3 FAULT during homing: PHYSICAL ISSUE')
        log('homing + gripper sync complete')
    if bridge.state != 'READY':
        raise ArmInitError('arm not homed after init (state %s)' % bridge.state)


def make_arm_services(cfg, log_dir):
    """The friend's long-running programs, exactly as his terminals 2-6 ran them.
    NOT included on purpose: preview_joint_states.py (publishes SIMULATED joints on the
    same topic the real bridge uses)."""
    src = '/opt/ros/humble/setup.bash'
    return {
        'arm_tf': ManagedProcess('arm_tf', ['bash', '-c',
            'source %s && exec ros2 run robot_state_publisher robot_state_publisher "$0" '
            '--ros-args -r /joint_states:=/arm_pose_preview/joint_states' % src, cfg['arm_tf_urdf']],
            env=arm_env(0), log_dir=log_dir),
        'arm_camera': ManagedProcess('arm_camera', ['bash', cfg['camera_script']],
                                     env=arm_env(0), log_dir=log_dir),
        'bag_detector_v23': ManagedProcess('bag_detector_v23', ['bash', 'run.sh'], cwd=cfg['detector_dir'],
                                           env=arm_env(0, {'BAG_RGB_MIRROR_TEST': '1'}, user_site=True),
                                           log_dir=log_dir),
        'v23_converter': ManagedProcess('v23_converter', ['bash', '-c',
            'source %s && exec python3 "$0"' % src, cfg['converter_script']],
            env=arm_env(0), log_dir=log_dir),
        'moveit_step37': ManagedProcess('moveit_step37', ['bash', '-c',
            'source %s && source "$0/install/setup.bash" && '
            'exec ros2 launch wei_heng_arm_moveit_config step37_offline.launch.py' % src, cfg['moveit_ws']],
            env=arm_env(37), log_dir=log_dir),
    }
