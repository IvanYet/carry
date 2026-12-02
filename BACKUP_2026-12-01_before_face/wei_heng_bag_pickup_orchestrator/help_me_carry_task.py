"""Help Me Carry task coordinator (RoboCup@Home 2025.1 order): follow -> pick the pointed
bag at the car -> carry it back to the start.

Runs on the robot's nav setup (source ros_env.sh: CycloneDDS, domain 42). It STARTS, STOPS
and READS the existing programs and never changes them:
  * follower  : ros2 launch task2_follow follow_guest.launch.py (tested follow-me, unchanged)
  * arm server: ros2 run wei_heng_bag_pickup_orchestrator arm_server (FastDDS, domain 0),
                driven through ~/.ros/bag_pickup_logs/arm_server_cmd / arm_server_state.json

Usage (Nav2 + SLAM + D455 already running via online_slam_nav.launch.py):
    ros2 run wei_heng_bag_pickup_orchestrator help_me_carry_task --guest guest_1
        (28 Nov: wipes the guest gallery, enrolls the operator by voice while the arm homes,
         runs the task, wipes the gallery again; --no-enroll keeps an existing gallery)
    ros2 run wei_heng_bag_pickup_orchestrator help_me_carry_task --calibrate
    ros2 run wei_heng_bag_pickup_orchestrator help_me_carry_task --nav-test --guest guest_1
    ros2 run wei_heng_bag_pickup_orchestrator help_me_carry_task --grab-test
        (28 Nov: isolated grab - bag placed by hand in front; the wheels line the bag up with the
         arm's reference grasp spot, then pick up, lower, release; needs the robot stack)
        (28 Nov test: enrolls you by voice first, follow, key r = return to the start; no arm,
         no bag; q = stop. The guest gallery is wiped when the test ends; --no-enroll keeps
         an existing gallery and skips enrollment)
Ctrl+C stops everything safely (follower stopped, Nav2 cancelled, arm axes stopped).
"""
import json
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PointStamped, Twist
from std_msgs.msg import String
from tf2_ros import TransformException

from .arm_server import CMD_PIPE, STATE_FILE
from .geometry import ArmMount, face_fit
from .orchestrator_node import NavSide, RosIO, PATH_DEFAULTS
from .pointing import point_2d, pointing_ray, solve_mount
from .processes import ManagedProcess
from .task_flow import TaskFlow, TaskIO, classify_nav_failure

HOME = Path.home()
TASK2 = Path(os.environ.get('TASK2_WITH_NAV_ROOT', HOME / 'Desktop/help me carry/task2_with_nav/task2_with_nav'))
MOUNT_FILE = HOME / '.ros/help_me_carry/arm_mount.json'
LOG_DIR = Path(PATH_DEFAULTS['log_dir'])
def _pkg_models():
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('wei_heng_bag_pickup_orchestrator')) / 'models'
    except Exception:
        return Path(__file__).resolve().parent.parent / 'models'


PKG_MODELS = _pkg_models()


WHEEL_WATCH_S = 5.0


def say(msg):
    print('[help_me_carry] ' + msg, flush=True)


def load_mount():
    try:
        d = json.loads(MOUNT_FILE.read_text())
        return ArmMount(float(d['x']), float(d['y']), float(d['yaw']))
    except (OSError, ValueError, KeyError):
        return None


class CoordinatorIO(TaskIO):
    COSTMAP_NODES = ('/local_costmap/local_costmap', '/global_costmap/global_costmap')
    BODY_HALF = 0.25                   # the robot body: +-0.25 m (Nav2 robot_radius 0.25)

    def set_carry_footprint(self, on, front_m=0.58):
        """30 Nov (user): on = both Nav2 costmaps get a RECTANGLE footprint reaching front_m past the front of the
        body (x from -0.25 to 0.25+front_m, y +-0.25); off = back to robot_radius 0.25 (the normal footprint)."""
        import subprocess
        for node in self.COSTMAP_NODES:
            if on:
                x = self.BODY_HALF + front_m
                poly = '[[-%.2f,-%.2f],[%.2f,-%.2f],[%.2f,%.2f],[-%.2f,%.2f]]' % (
                    self.BODY_HALF, self.BODY_HALF, x, self.BODY_HALF, x, self.BODY_HALF, self.BODY_HALF, self.BODY_HALF)
                cmd = ['ros2', 'param', 'set', node, 'footprint', poly]
            else:
                cmd = ['ros2', 'param', 'set', node, 'robot_radius', '0.25']
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
            say('footprint %s %s: %s' % ('ON' if on else 'OFF', node, (res.stdout + res.stderr).strip()[:100]))
            if res.returncode != 0 or 'successful' not in res.stdout.lower():
                raise RuntimeError('could not set the footprint on %s: %s' % (node, res.stdout + res.stderr))
    def __init__(self, nav, guest, follower_args, pose_model):
        self.nav = nav
        self.rio = RosIO(nav, None)       # reuse: Nav2 goals, docking drive, odom checks
        self.guest = guest
        self.follower_args = follower_args
        self.pose_model_path = pose_model
        self.follow_text, self.follow_rx = '', None
        nav.create_subscription(String, '/task2/follow_status', self._on_follow, 10)
        self.say_pub = nav.create_publisher(String, '/help_me_carry/say', 10)
        self.status_pub = nav.create_publisher(String, '/help_me_carry/state', 10)
        self.cancel_cli = nav.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.follower = None
        self.arm_proc = None
        self._pose = None
        self._bag = None
        self.last_bag_px = []
        self.voice = Voice()
        # 28 Nov: return-to-start support (failure reasons from Nav2's own log lines, costmap
        # clearing, dead-wheel watchdog). Read only: no Nav2 setting is changed.
        from collections import deque
        from rcl_interfaces.msg import Log
        from nav2_msgs.srv import ClearEntireCostmap
        self.rosout = deque(maxlen=400)
        self.cmd_hist = deque(maxlen=400)
        self.nav_reason = None
        nav.create_subscription(Log, '/rosout', self._on_rosout, 100)
        nav.create_subscription(Twist, '/cmd_vel', self._on_cmd, 20)
        self.clear_clis = [nav.create_client(ClearEntireCostmap, n) for n in
                           ('/global_costmap/clear_entirely_global_costmap',
                            '/local_costmap/clear_entirely_local_costmap')]
        self._ClearReq = ClearEntireCostmap.Request

    # ---- arm server (file + pipe interface)
    def arm_start(self):
        st = LOG_DIR / STATE_FILE
        if st.exists():
            st.unlink()             # never trust a state file from an earlier run
        # 28 Nov: start it with the ARM environment (FastDDS, domain 0, no Cyclone config).
        # It used to inherit this node's CycloneDDS env; arm_server popped the variables only
        # after rclpy had loaded the middleware, so it ran Cyclone over Wi-Fi and lost its arm
        # topics when the Wi-Fi address changed (28 Nov 01:21, 5846 ddsi_udp_conn_write errors).
        from .processes import arm_env
        self.arm_proc = ManagedProcess('arm_server', ['ros2', 'run', 'wei_heng_bag_pickup_orchestrator', 'arm_server'],
                                       env=arm_env(0), log_dir=LOG_DIR)
        self.arm_proc.start()

    def arm_cmd(self, cmd):
        fd = os.open(str(LOG_DIR / CMD_PIPE), os.O_WRONLY | os.O_NONBLOCK)
        try:
            os.write(fd, (cmd + '\n').encode('ascii'))
        finally:
            os.close(fd)

    def arm_state(self):
        # 27 Nov: a state file left by an EARLIER server (killed without cleanup) said IDLE,
        # so the task skipped starting the arm. Only trust the file from OUR own server.
        if self.arm_proc is None:
            return {'seq': 0, 'state': 'STOPPED', 'detail': 'arm server not started by this task'}
        try:
            d = json.loads((LOG_DIR / STATE_FILE).read_text())
        except (OSError, ValueError):
            return {}
        if self.arm_proc is not None and not self.arm_proc.alive() and d.get('state') != 'FAULT':
            d['state'], d['detail'] = 'FAULT', 'arm server exited'
        return d

    # ---- follower (unchanged follow-me, started as its own process)
    def follower_start(self):
        cmd = ['ros2', 'launch', 'task2_follow', 'follow_guest.launch.py', 'guest_id:=' + self.guest] + self.follower_args
        self.follower = ManagedProcess('follower', cmd, cwd=str(TASK2), env=dict(os.environ), log_dir=LOG_DIR)
        self.follower.start()

    def follower_stop(self):
        if self.follower is not None:
            self.follower.stop(timeout=8)
        self.cancel_nav()
        self.stop_base()

    def follower_alive(self):
        return self.follower is not None and self.follower.alive()

    def _on_follow(self, msg):
        self.follow_text, self.follow_rx = msg.data, time.monotonic()

    def follow_status(self):
        return self.follow_text, self.follow_rx

    # ---- nav (reused)
    def robot_pose(self):
        return self.rio.robot_pose()

    NAV_NODES = ('planner_server', 'controller_server', 'behavior_server', 'bt_navigator',
                 'global_costmap', 'local_costmap', 'DWBLocalPlanner')

    def _on_rosout(self, m):
        if any(n in m.name for n in self.NAV_NODES):
            self.rosout.append((time.monotonic(), m.name, m.msg))

    def _on_cmd(self, m):
        self.cmd_hist.append((time.monotonic(), abs(m.linear.x), abs(m.angular.z)))

    def wheels_dead(self, window=WHEEL_WATCH_S):
        """Velocity is being commanded the whole last `window` s, but odometry shows no motion
        (or no odometry at all): the wheel ESP32 dropped (power dip -> USB drop, 27-28 Nov)."""
        now = time.monotonic()
        cmds = [c for c in self.cmd_hist if now - c[0] <= window]
        if not cmds or cmds[0][0] > now - window + 0.5:
            return False
        if not all(v > 0.03 or w > 0.15 for _, v, w in cmds):
            return False
        odo = [o for o in self.rio.nav.odom if now - o[0] <= window]
        if not odo or now - odo[-1][0] > 1.0:
            return True
        return all(v < 0.005 and w < 0.01 for _, v, w in odo)

    def navigate(self, pose, timeout, abort):
        """Nav2 goal (reused RosIO.navigate) plus 28 Nov: a dead-wheel watchdog and the failure
        reason (Humble's result has no error code, so read Nav2's log lines)."""
        t0 = time.monotonic()
        self.nav_reason = None
        done = threading.Event()

        class Either:
            def is_set(_):
                return abort.is_set() or done.is_set()

        def watch():
            while not done.is_set() and not abort.is_set():
                if self.wheels_dead():
                    self.nav_reason = 'wheels'
                    done.set()
                    return
                time.sleep(0.5)
        threading.Thread(target=watch, daemon=True).start()
        try:
            ok = self.rio.navigate(pose, timeout, Either())
        finally:
            done.set()
        if ok:
            return True
        if self.nav_reason is None:
            msgs = [m for t, _, m in list(self.rosout) if t >= t0]
            self.nav_reason = (classify_nav_failure(msgs) or
                               ('timeout' if time.monotonic() - t0 >= timeout - 0.5 else 'unknown'))
        say('Nav2 goal (%.2f, %.2f) failed: %s' % (pose.x, pose.y, self.nav_reason))
        return False

    def nav_failure(self):
        return self.nav_reason

    # ---- 28 Nov: operator enrollment (gallery wiped before and after every task)
    GALLERY = TASK2 / 'test_guest/guest_gallery.json'

    def wipe_gallery(self):
        from .enroll import wipe_gallery
        wipe_gallery(self.GALLERY, say)

    def enroll(self, abort):
        """Wipe the old gallery, then learn the operator by voice from the D455 topics
        (front view only, 'come closer' until the face is 30 px+, 10 samples)."""
        from .enroll import enroll
        self.wipe_gallery()
        seen = {'msg': None}

        def latest_frame():
            msg = self.nav.color
            if msg is None or msg is seen['msg']:
                return None
            seen['msg'] = msg
            f = self._frames()
            return f[0] if f else None
        say('ENROLLMENT: stand about 2 m in front of the robot and look at it')
        return enroll(latest_frame, self.announce, say, self.GALLERY, TASK2, guest_id=self.guest,
                      label=self.guest, abort=abort)

    def clear_costmaps(self):
        for cli in self.clear_clis:
            if cli.wait_for_service(timeout_sec=1.0):
                fut = cli.call_async(self._ClearReq())
                end = time.monotonic() + 2.0
                while not fut.done() and time.monotonic() < end:
                    time.sleep(0.05)

    def front_range(self):
        return self.rio.front_range(half_angle_deg=40.0)

    # ---- 29 Nov: far pickup used by the mission (D455 -> look spot -> arm camera -> blind nudge)
    def far_pickup_available(self):
        return True

    def far_pickup(self, bag_map_xy, abort):
        pose = self.robot_pose()
        exp = pose.inverse_apply(*bag_map_xy) if (pose is not None and bag_map_xy is not None) else None
        return far_pickup(self, abort, expect_base_xy=exp)

    def cancel_nav(self):
        """Cancel EVERY Nav2 goal (also the follower's), not only ours."""
        self.rio.cancel_nav()
        if self.cancel_cli.wait_for_service(timeout_sec=1.0):
            self.cancel_cli.call_async(CancelGoal.Request())   # empty goal id + stamp 0 = cancel all

    def stop_base(self):
        self.rio.stop_base()

    def base_stationary(self, s):
        return self.rio.base_stationary(s)

    def base_moving(self):
        return self.rio.base_moving()

    def drive(self, segments, abort, stop_at_front=None):
        ok = self.rio.drive(segments, abort, stop_at_front=stop_at_front)
        self.drive_fail = getattr(self.rio, 'drive_fail', None)
        self.stopped_at_front = getattr(self.rio, 'stopped_at_front', None)
        return ok

    # ---- perception on the D455
    def _models(self):
        if self._pose is None:
            from ultralytics import YOLO
            self._pose = YOLO(self.pose_model_path)
            self._bag = YOLO(self.nav.p('bag_model'))
        return self._pose, self._bag

    def _frames(self):
        n = self.nav
        c, d, i = n.color, n.depth, n.info
        if c is None or d is None or i is None:
            return None
        img = np.frombuffer(c.data, np.uint8).reshape(c.height, c.width, -1)
        if c.encoding == 'rgb8':
            img = img[:, :, ::-1]
        dep = np.frombuffer(d.data, np.uint16).reshape(d.height, d.width)
        return img, dep, c, i

    def _to_frame(self, u, v, dep, color, info, frame, patch=3):
        h, w = dep.shape
        u, v = int(round(u)), int(round(v))
        roi = dep[max(0, v - patch):min(h, v + patch + 1), max(0, u - patch):min(w, u + patch + 1)]
        good = roi[(roi >= 200) & (roi <= 6000)]
        if good.size < 3:
            return None
        z = float(np.median(good)) / 1000.0
        pt = PointStamped()
        pt.header.frame_id = color.header.frame_id or info.header.frame_id
        pt.header.stamp = color.header.stamp
        pt.point.x = (u - info.k[2]) * z / info.k[0]
        pt.point.y = (v - info.k[5]) * z / info.k[4]
        pt.point.z = z
        try:
            from tf2_geometry_msgs import do_transform_point
            tr = self.nav.tf.lookup_transform(frame, pt.header.frame_id, pt.header.stamp,
                                              timeout=Duration(seconds=0.2))
            p = do_transform_point(pt, tr).point
        except TransformException:
            return None
        return (p.x, p.y, p.z)

    BAG_BODY_EXTRA_M = 0.05     # front surface -> roughly the bag's middle

    def _bag_point(self, box, dep, color, info, frame):
        """Bag position from the D455 box. 27 Nov: the box CENTRE is often the gap inside the
        handle (depth = floor/wall behind -> bag estimated ~0.3 m too far, robot drove into it).
        Use the lower-middle of the box (bag body) and the NEAREST surface there."""
        x1, y1, x2, y2 = box
        h, w = dep.shape
        u0, u1 = int(x1 + 0.25 * (x2 - x1)), int(x1 + 0.75 * (x2 - x1)) + 1
        v0, v1 = int(y1 + 0.55 * (y2 - y1)), int(y1 + 0.90 * (y2 - y1)) + 1
        roi = dep[max(0, v0):min(h, v1), max(0, u0):min(w, u1)]
        good = roi[(roi >= 200) & (roi <= 6000)]
        if good.size < 10:
            return None
        z_front = float(np.percentile(good, 20)) / 1000.0
        # pixel at the middle of that region, at the front-surface depth, pushed to the bag middle
        u, v = (u0 + u1) / 2.0, (v0 + v1) / 2.0
        ray = np.array([(u - info.k[2]) / info.k[0], (v - info.k[5]) / info.k[4], 1.0])
        z = z_front + self.BAG_BODY_EXTRA_M / float(np.linalg.norm(ray))
        pt = PointStamped()
        pt.header.frame_id = color.header.frame_id or info.header.frame_id
        pt.header.stamp = color.header.stamp
        pt.point.x, pt.point.y, pt.point.z = float(ray[0] * z), float(ray[1] * z), z
        try:
            from tf2_geometry_msgs import do_transform_point
            tr = self.nav.tf.lookup_transform(frame, pt.header.frame_id, pt.header.stamp,
                                              timeout=Duration(seconds=0.2))
            p = do_transform_point(pt, tr).point
        except TransformException:
            return None
        return (p.x, p.y, p.z)

    def _face_points(self, box, dep, color, info, frame):
        """Floor-plane points across the bag body: 9 columns, front-surface depth each."""
        x1, y1, x2, y2 = box
        h, w = dep.shape
        v0, v1 = int(y1 + 0.55 * (y2 - y1)), int(y1 + 0.90 * (y2 - y1)) + 1
        try:
            from tf2_geometry_msgs import do_transform_point
            src = color.header.frame_id or info.header.frame_id
            tr = self.nav.tf.lookup_transform(frame, src, color.header.stamp, timeout=Duration(seconds=0.2))
        except TransformException:
            return []
        pts = []
        for k in range(9):
            u = int(x1 + (0.15 + 0.7 * k / 8.0) * (x2 - x1))
            roi = dep[max(0, v0):min(h, v1), max(0, u - 2):min(w, u + 3)]
            good = roi[(roi >= 200) & (roi <= 6000)]
            if good.size < 5:
                continue
            z = float(np.percentile(good, 20)) / 1000.0
            v = (v0 + v1) / 2.0
            pt = PointStamped()
            pt.header.frame_id = src
            pt.point.x, pt.point.y, pt.point.z = (u - info.k[2]) * z / info.k[0], (v - info.k[5]) * z / info.k[4], z
            p = do_transform_point(pt, tr).point
            pts.append((p.x, p.y))
        return pts

    def bag_face(self, near_xy, timeout=2.5):
        """27 Nov: (bag_xy, normal_yaw) in map for the bag nearest `near_xy`, normal pointing
        toward the robot, from a line fit across the bag's visible front face; or None."""
        robot = self.robot_pose()
        end, best = time.monotonic() + timeout, []
        while time.monotonic() < end:
            f = self._frames()
            if f is None:
                time.sleep(0.05)
                continue
            img, dep, color, info = f
            _, bag_model = self._models()
            res = bag_model.predict(img, verbose=False, conf=float(self.nav.p('bag_min_confidence')))[0]
            for box, cls in zip(res.boxes.xyxy.tolist(), res.boxes.cls.tolist()):
                if res.names[int(cls)] != self.nav.p('bag_class'):
                    continue
                p = self._bag_point(box, dep, color, info, 'map')
                if p is None or math.hypot(p[0] - near_xy[0], p[1] - near_xy[1]) > 0.5:
                    continue
                fit = face_fit(self._face_points(box, dep, color, info, 'map'),
                               (robot.x, robot.y) if robot else (p[0], p[1] - 1.0))
                if fit is not None:
                    best.append(((p[0], p[1]), fit[0]))
            if len(best) >= 3:
                break
        if not best:
            return None
        # circular mean of the normals over the frames that worked (safe across +-180 deg)
        s = sum(math.sin(b[1]) for b in best)
        c = sum(math.cos(b[1]) for b in best)
        return best[-1][0], math.atan2(s, c)

    def bags_visible(self, min_conf=0.3, max_range=3.5):
        """30 Nov (user): number of TRAINED paper_bags (the bag model, class paper_bag) the D455 sees
        right now within max_range m, at a lower confidence than the pickup uses. Used for 'at the car'."""
        f = self._frames()
        if f is None:
            return 0
        img, dep, color, info = f
        _, bag_model = self._models()
        res = bag_model.predict(img, verbose=False, conf=float(min_conf))[0]
        n = 0
        for box, cls in zip(res.boxes.xyxy.tolist(), res.boxes.cls.tolist()):
            if res.names[int(cls)] != self.nav.p('bag_class'):
                continue
            p = self._bag_point(box, dep, color, info, 'base_footprint')
            if p is not None and 0.3 < p[0] < max_range:
                n += 1
        return n

    def bags_base(self, timeout=1.5):
        """Bag positions (x, y) in base_footprint (for the final turn-to-face)."""
        return self.bags_in('base_footprint', timeout=timeout)

    def bags_in(self, frame, timeout=2.0):
        """Bag positions (x, y) in `frame`, averaged over a few frames."""
        end, found = time.monotonic() + timeout, []
        last = None
        while time.monotonic() < end:
            f = self._frames()
            if f is None or f[2] is last:
                time.sleep(0.05)
                continue
            img, dep, color, info = f
            last = color
            _, bag_model = self._models()
            res = bag_model.predict(img, verbose=False, conf=float(self.nav.p('bag_min_confidence')))[0]
            pts = []
            for box, cls in zip(res.boxes.xyxy.tolist(), res.boxes.cls.tolist()):
                if res.names[int(cls)] != self.nav.p('bag_class'):
                    continue
                p = self._bag_point(box, dep, color, info, frame)
                if p is not None:
                    pts.append(((p[0], p[1]), ((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)))
            found.append(pts)
        # keep the frame with the most bags (they rarely all show in one frame at the edges)
        best = max(found, key=len) if found else []
        self.last_bag_px = [px for _, px in best]      # image centres, same order (2-D pointing)
        return [xy for xy, _ in best]

    def scene(self, timeout):
        f = self._frames()
        if f is None:
            time.sleep(timeout)
            return dict(bags=[], ray=None, operator=None)
        img, dep, color, info = f
        pose_model, _ = self._models()
        res = pose_model.predict(img, verbose=False, conf=0.4)[0]
        ray, operator, best_area, person = None, None, 0.0, None
        if res.keypoints is not None and len(res.boxes) and res.keypoints.conf is not None:
            for box, kxy, kconf in zip(res.boxes.xyxy.tolist(), res.keypoints.xy.tolist(),
                                       res.keypoints.conf.tolist()):
                area = (box[2] - box[0]) * (box[3] - box[1])
                if area <= best_area:           # the operator is the biggest person in view
                    continue
                kp = {}
                for idx in (5, 6, 7, 8, 9, 10):
                    if kconf[idx] >= 0.5:
                        p = self._to_frame(kxy[idx][0], kxy[idx][1], dep, color, info, 'map')
                        if p is not None:
                            kp[idx] = p
                best_area = area
                person = (kxy, kconf)
                ray = pointing_ray(kp, floor_z=0.0)
                if 5 in kp and 6 in kp:
                    operator = ((kp[5][0] + kp[6][0]) / 2, (kp[5][1] + kp[6][1]) / 2)
        bags = self.bags_in('map', timeout=max(0.5, timeout - 0.5))
        # 27 Nov: 2-D pointing in the image (primary); the 3-D ray stays as a fallback
        p2 = point_2d(person[0], person[1], self.last_bag_px) if person and bags else None
        return dict(bags=bags, ray=ray, operator=operator,
                    pointed=p2['bag'] if p2 else None, point_info=p2)

    def announce(self, text):
        say('SAY: ' + text)
        self.say_pub.publish(String(data=text))     # text on screen / topic too (rulebook: say OR show)
        self.voice.say(text)

    def publish_status(self, state, detail):
        self.status_pub.publish(String(data=json.dumps({'state': state, 'detail': detail})))


class Voice:
    """Speaks through the receptionist's Piper voice (robo_cup_robot/speech/mouth.py, copied
    unchanged into this repo). Lines are queued and spoken in order on a background thread,
    so talking never blocks the task. If audio is not available the task carries on silent."""

    def __init__(self):
        import queue
        self.q = queue.Queue()
        self.mouth = None
        try:
            if str(TASK2) not in sys.path:
                sys.path.insert(0, str(TASK2))
            from robo_cup_robot.speech.mouth import Mouth
            self.mouth = Mouth()
        except Exception as exc:
            say('voice not available (%r): text only' % exc)
        threading.Thread(target=self._run, daemon=True).start()

    def say(self, text):
        if self.mouth is not None:
            self.q.put(text)

    def _run(self):
        while True:
            text = self.q.get()
            try:
                self.mouth.speak(text)
            except Exception as exc:
                say('voice error: %r' % exc)


def calibrate(io, abort):
    """Mount calibration from bag positions seen by BOTH cameras (never the nav URDF)."""
    say('CALIBRATION: the arm goes to READY; place the bag in front of the arm where the arm camera')
    say('sees it AND the D455 sees it. Press Enter for each position (3-4 different spots, >=10 cm apart).')
    say('Type "done" + Enter to finish.')
    if io.arm_state().get('state') not in ('IDLE', 'HOMED'):
        io.arm_start()
        end = time.monotonic() + 300
        while (time.monotonic() < end and io.arm_state().get('state') not in ('IDLE', 'HOMED', 'FAULT')
               and not abort.is_set()):
            time.sleep(0.5)
    if io.arm_state().get('state') == 'HOMED':          # the server now starts folded at HOME
        io.arm_cmd('READY')
        end = time.monotonic() + 180
        time.sleep(1.0)
        while (time.monotonic() < end and io.arm_state().get('state') not in ('IDLE', 'FAULT')
               and not abort.is_set()):
            time.sleep(0.5)
    if io.arm_state().get('state') != 'IDLE':
        say('arm server not ready: %s' % io.arm_state())
        return 1
    pairs = []
    while not abort.is_set():
        line = sys.stdin.readline().strip().lower()
        if line == 'done':
            break
        seq0 = io.arm_state().get('seq', 0)
        io.arm_cmd('MEASURE')
        end = time.monotonic() + 5
        st = {}
        while time.monotonic() < end:
            st = io.arm_state()
            if st.get('seq', 0) > seq0 and st.get('last') == 'MEASURE':
                break
            time.sleep(0.1)
        bags = io.bags_in('base_footprint', timeout=3.0)
        if st.get('result') != 'ok' or len(bags) != 1:
            say('  skipped: arm camera %s (%s), D455 sees %d bag(s) (need exactly 1). Move the bag and press Enter again.'
                % (st.get('result'), st.get('detail', ''), len(bags)))
            continue
        pairs.append(((st['mid'][0], st['mid'][1]), bags[0]))
        say('  position %d: arm (%.3f, %.3f)  robot (%.3f, %.3f)' % (len(pairs), st['mid'][0], st['mid'][1], *bags[0]))
    try:
        (x, y, yaw), rms = solve_mount(pairs)
    except ValueError as exc:
        say('calibration failed: %s' % exc)
        return 1
    MOUNT_FILE.parent.mkdir(parents=True, exist_ok=True)
    MOUNT_FILE.write_text(json.dumps({'x': x, 'y': y, 'yaw': yaw, 'rms_m': rms, 'pairs': pairs,
                                      'time': time.strftime('%Y-%m-%d %H:%M:%S')}, indent=2))
    say('ARM MOUNT: x %.3f m  y %.3f m  yaw %.1f deg  (fit error %.3f m) -> %s' % (x, y, math.degrees(yaw), rms, MOUNT_FILE))
    if rms > 0.05:
        say('WARNING: fit error above 5 cm; repeat with more spread-out bag positions')
    return 0


GRAB = dict(tol_m=0.015,          # stop nudging when the bag is this close to the reference spot
            rounds=4,             # measure -> nudge rounds
            max_turn=0.80,        # rad (46 deg): bigger corrections are refused (place the bag better)
            max_forward=0.50,     # m (29 Nov, user: it may travel further to get the bag right)
            measure_tries=2,      # MEASURE attempts before giving up on the wheels (start-up lag)
            min_turn=0.017,       # rad (1 deg): smaller turns are skipped (the base cannot do them)
            min_forward=0.008,    # m
            settle_s=1.0)         # wait after a nudge before measuring again


def _arm_wait(io, cmd, done, timeout, abort, say_detail=True, guard=False):
    """Send an arm-server command, wait for its state to move on to one of `done`.
    guard=True (29 Nov, mission rule): if the base moves while the arm moves, STOP the arm."""
    seq0 = io.arm_state().get('seq', 0)
    io.arm_cmd(cmd)
    t_start = time.monotonic()
    base_moving = getattr(io, 'base_moving', None) if guard else None
    end = time.monotonic() + timeout
    while time.monotonic() < end and not abort.is_set():
        if base_moving is not None and time.monotonic() - t_start > 2.0 and base_moving():
            io.arm_cmd('STOP')
            return {'state': 'STOPPED', 'result': 'fail', 'detail': 'base moved during arm ' + cmd}
        st = io.arm_state()
        if st.get('seq', 0) > seq0 and (st.get('state') in done or st.get('state') == 'FAULT'
                                        or (cmd == 'MEASURE' and st.get('last') == 'MEASURE')
                                        or (st.get('last') == cmd and st.get('result') == 'refused')):
            return st                      # 29 Nov: a refused command returns at once
        time.sleep(0.2)
    return {}


def grab_test(io, abort):
    """28 Nov isolated GRAB test (user): the bag is placed by hand in front of the parked robot.
    Arm to READY, then instead of turning the arm's base joint A0 (3-4 deg slack) the WHEELS
    bring the bag onto the friend's validated reference grasp spot: measure with the arm camera
    -> turn + drive a little -> measure again (closed loop). Then the normal PICKUP (it plans from
    READY, so A0 hardly moves), hold 3 s, lower, release. Needs the robot stack (odometry, LiDAR)."""
    from . import arm_checks as ac
    from .geometry import base_move_to_reference
    mount = load_mount()
    if mount is None:
        say('no arm mount file (%s): cannot convert arm -> robot coordinates' % MOUNT_FILE)
        return 1
    st = io.arm_state()
    if st.get('state') not in ('HOMED', 'IDLE'):
        io.arm_start()
        end = time.monotonic() + 300
        while time.monotonic() < end and not abort.is_set() and \
                io.arm_state().get('state') not in ('HOMED', 'IDLE', 'FAULT'):
            time.sleep(0.5)
    if io.arm_state().get('state') == 'HOMED':
        _arm_wait(io, 'READY', ('IDLE',), 180, abort)
    if io.arm_state().get('state') != 'IDLE':
        say('arm not at READY: %s' % io.arm_state())
        return 1
    ref = ac.REFERENCE_MID[:2]
    log = []
    announced = False
    for k in range(1, GRAB['rounds'] + 1):
        for attempt in range(GRAB['measure_tries']):
            # 29 Nov: right after READY the camera/detector/converter were not producing yet and
            # one 3 s MEASURE failed, so the wheels never helped (bag 22 cm off -> no grasp).
            st = _arm_wait(io, 'MEASURE', (), 15, abort)
            if st.get('result') == 'ok' or abort.is_set():
                break
            say('round %d: no measurement yet (%s), trying again' % (k, st.get('detail')))
        if st.get('result') != 'ok':
            say('round %d: arm camera has no bag measurement (%s): PICKUP will search' % (k, st.get('detail')))
            log.append('no measurement')
            break
        mid = st['mid']
        mv = base_move_to_reference(mid[:2], ref, mount)
        if mv is None:
            say('round %d: bag at %s is not in front of the arm: place it in front' % (k, mid))
            return 1
        turn, fwd, err = mv
        log.append('%.1f cm off -> turn %+.1f deg, drive %+.1f cm' % (err * 100, math.degrees(turn), fwd * 100))
        say('round %d: bag %.1f cm from the reference spot (%d samples) -> turn %+.1f deg, drive %+.1f cm'
            % (k, err * 100, st.get('samples', 0), math.degrees(turn), fwd * 100))
        if err <= GRAB['tol_m']:
            break
        if abs(turn) > GRAB['max_turn'] or abs(fwd) > GRAB['max_forward']:
            say('correction too big for a nudge: place the bag closer to straight ahead, ~0.6 m from the arm')
            return 1
        segs = []
        if abs(turn) >= GRAB['min_turn']:
            segs.append(('rotate', turn))
        if abs(fwd) >= GRAB['min_forward']:
            segs.append(('forward', fwd))
        if not segs:
            say('remaining correction below what the wheels can do: going on')
            break
        if not announced:
            io.announce('I am lining up with the bag.')
            announced = True
        if not io.drive(segs, abort):
            say('nudge failed: %s' % getattr(io, 'drive_fail', None))
            return 1
        end = time.monotonic() + 5
        while time.monotonic() < end and not io.base_stationary(0.5):
            time.sleep(0.1)
        time.sleep(GRAB['settle_s'])
    say('ALIGNMENT: ' + ' | '.join(log))
    if abort.is_set():
        return 1
    io.announce('Please step back. My arm is moving.')
    st = _arm_wait(io, 'PICKUP', ('HOLDING', 'IDLE'), 420, abort)
    say('PICKUP result: %s %s' % (st.get('state'), st.get('result', st.get('detail', ''))))
    if st.get('state') != 'HOLDING':
        return 1
    io.announce('I have your bag.')
    time.sleep(3.0)
    st = _arm_wait(io, 'LOWER', ('LOWERED',), 200, abort)
    if st.get('state') != 'LOWERED':
        say('LOWER failed: %s' % st)
        return 1
    st = _arm_wait(io, 'RELEASE', ('IDLE',), 260, abort)
    say('RELEASE: %s' % st.get('state'))
    return 0 if st.get('state') == 'IDLE' else 1


FAR = dict(look_extra_m=0.12,    # look spot = reference grasp spot pushed this much further out
                                  # (at the grasp spot itself the arm camera cannot measure, 29 Nov)
           d455_tries=3,          # 30 Nov (user: faster): was 5 looks          # D455 bag looks (median of the matching ones)
           match_m=0.30,          # D455 looks within this of the first one belong to the same bag
           min_bag_m=0.9,         # closer than this the D455 view is unreliable: back up first
           max_bag_m=3.0,
           keep_away_m=0.60,      # the blind drive never brings the D455 bag point closer than this
           max_turn=1.2,          # rad for the drive to the look spot
           final_max_forward=0.30,
           final_max_turn=0.50,
           grasp_offset_m=0.0,    # 30 Nov (user): 0.06 -> 0.02 -> 0.0 (no offset); log shows the planner reading and the real bag position
           look_again_back_m=0.6,  # back up this much when the D455 sees no bag
           # 30 Nov (user): DYNAMIC back-off + centring (instead of one fixed reverse)
           find_back_step_m=0.2,  # back up in steps of this much until the pointed bag is seen
           find_max_back_m=1.5,   # never back up more than this in total
           find_min_m=1.5,        # 30 Nov: look from at least this far (the face / edge fit works from ~1.5 m; attempt 2 always did)
           min_samples=6,         # 30 Nov: plan only from an arm-camera reading with at least this many samples (2 failed once)
           min_samples_retries=2,
           square_tol=0.17,       # rad (10 deg): handle line within this of the reference = square
           square_tries=3,
           square_max_turn=0.5,   # rad per correction turn
           square_fail=0.52,      # rad (30 deg): still this far off after the tries -> no grab
           align_tries=3,         # face measurements (backing off align_back_off_m between failed ones)
           align_back_off_m=0.2,
           remeasure_shifts_m=(),  # 30 Nov: the +-8 cm re-measure ladder never helped (37, 45) and cost > 1 min: off
           _old_remeasure_shifts_m=(-0.08, 0.16),  # arm camera could not measure: back 8 cm and measure, then 8 cm forward of the look spot
           center_tol=0.05,       # rad (3 deg): turn in place until the bag is this close to straight ahead
           expect_radius_m=0.6,   # 29 Nov: with a chosen bag, only D455 bags this close to it count
           # 29 Nov (user): ALIGN FIRST - face the bag square-on before the look spot
           align=True,
           align_back_m=0.5,      # line-up point this far behind the look spot, on the face normal
           align_skip=0.05,       # rad (3 deg; was 8 deg, 30 Nov user: tighten): already square enough, no line-up drive
           align_max_off=1.05,    # rad (60 deg): a face seen this far from the line of sight is the
                                  # bag's side / a bad fit: do not drive around to it
           align_max_move_m=2.6)  # never a longer line-up drive


class _ExpectBag:
    """The pointed bag's position, held in the odometry frame so it stays valid while the robot
    backs up / drives (29 Nov: the mission must grab the CHOSEN bag, not the one straight ahead)."""
    def __init__(self, io, base_xy):
        p = io.rio.nav.pose_in('odom')
        self.io = io
        self.odom = p.apply(*base_xy) if p is not None else None

    def now(self):
        p = self.io.rio.nav.pose_in('odom')
        return p.inverse_apply(*self.odom) if (p is not None and self.odom is not None) else None


def _d455_bag(io, abort, expect=None):
    """Median D455 position (base_footprint) of the bag, or None. Without `expect` the bag most
    straight ahead; with `expect` (the pointed bag) the one nearest to it, within
    FAR['expect_radius_m'] (so a second bag is never taken). The LiDAR is mounted higher than the
    bag (29 Nov), so only the cameras can find it."""
    import statistics
    first, pts = None, []
    for _ in range(FAR['d455_tries']):
        if abort.is_set():
            return None
        bags = [b for b in io.bags_in('base_footprint', timeout=1.5) if 0.3 < b[0] < FAR['max_bag_m'] + 0.5]
        ex = expect.now() if (expect is not None and first is None) else None
        if ex is not None:
            bags = [b for b in bags if math.hypot(b[0] - ex[0], b[1] - ex[1]) <= FAR['expect_radius_m']]
        if not bags:
            continue
        if first is not None:
            b = min(bags, key=lambda q: math.hypot(q[0] - first[0], q[1] - first[1]))
        elif ex is not None:
            b = min(bags, key=lambda q: math.hypot(q[0] - ex[0], q[1] - ex[1]))
        else:
            b = min(bags, key=lambda q: abs(q[1]) + 0.2 * q[0])
        if first is None:
            first = b
        if math.hypot(b[0] - first[0], b[1] - first[1]) <= FAR['match_m']:
            pts.append(b)
    if len(pts) < 2:
        return None
    return (statistics.median(p[0] for p in pts), statistics.median(p[1] for p in pts)), len(pts)


def _find_and_center(io, abort, expect):
    """30 Nov (user): back up in SMALL steps until the pointed bag is seen from at least find_min_m
    (the drive checks behind with the LiDAR; capped at find_max_back_m), then turn in place so the
    bag is straight ahead. If a step loses the bag, go back to the last place it was seen. Returns
    the D455 reading (as _d455_bag) or None."""
    backed = 0.0
    good_at = None                       # total back-up when the bag was last seen
    for _ in range(2):
        found = _d455_bag(io, abort, expect)
        while not abort.is_set():
            if found is not None:
                good_at = backed
            too_close = found is not None and found[0][0] < FAR['find_min_m']
            if found is not None and not too_close:
                break
            if found is None and good_at is not None:        # lost it by backing up: undo the loss
                undo = backed - good_at
                if undo > 1e-6 and io.drive([('forward', undo)], abort):
                    backed = good_at
                    _wait_still(io)
                    found = _d455_bag(io, abort, expect)
                break
            if backed >= FAR['find_max_back_m'] - 1e-6:
                break
            step = min(FAR['find_back_step_m'], FAR['find_max_back_m'] - backed)
            say('1. %s: backing up %.2f m and looking again (%.2f m so far)'
                % ('bag too close' if too_close else 'no bag seen', step, backed))
            if backed == 0.0:
                io.announce('I cannot see the bag yet. I am moving back a little.')
            if not io.drive([('forward', -step)], abort):
                say('back-up failed: %s' % getattr(io, 'drive_fail', None))
                break
            backed += step
            _wait_still(io)
            found = _d455_bag(io, abort, expect)
        if not found:
            return None
        bearing = math.atan2(found[0][1], found[0][0])
        if abs(bearing) <= FAR['center_tol'] or abs(bearing) >= FAR['max_turn']:
            return found
        say('1a. centring on the bag: turning %+.1f deg' % math.degrees(bearing))
        if not io.drive([('rotate', bearing)], abort):
            return found
        _wait_still(io)
        again = _d455_bag(io, abort, expect)
        if again:
            return again
    return None


def _align_to_face(io, abort, expect, found, mount, look):
    """29 Nov (user): face the bag SQUARE-ON before the look spot. D455 face fit (position + which
    way the face points) -> drive to a line-up point on the face normal, `align_back_m` behind the
    look spot, facing the bag. Returns ('skip', found) when the face cannot be measured / is
    already square / looks sideways, else ('aligned', new D455 reading or None)."""
    from .geometry import diff_drive_segments, wrap
    robot = io.robot_pose()
    if robot is None:
        return 'skip', found
    face = None
    for attempt in range(1, FAR['align_tries'] + 1):
        robot = io.robot_pose() or robot
        bag_map = robot.apply(*found[0])
        face = io.bag_face(bag_map, 2.5)
        if face is not None:
            break
        say('1b. bag face not measured (attempt %d/%d)' % (attempt, FAR['align_tries']))
        if attempt == FAR['align_tries'] or abort.is_set():
            break
        # 30 Nov (user): the second attempt always worked - it looked from further back. Back off a
        # little and look again (small step, LiDAR-checked), then centre on the bag.
        if io.drive([('forward', -FAR['align_back_off_m'])], abort):
            _wait_still(io)
            again = _find_and_center(io, abort, expect)
            if again:
                found = again
    if face is None:
        say('1b. bag face not measured: no alignment (straight-ahead look spot)')
        return 'skip', found
    (bmx, bmy), normal_yaw = face
    heading = wrap(normal_yaw + math.pi)                    # robot -> bag direction, square to the face
    bearing = math.atan2(bmy - robot.y, bmx - robot.x)
    off = wrap(heading - bearing)
    say('1b. LOG face measured: bag is %+.1f deg off square (skip below %.1f deg), bag at map (%.2f, %.2f), robot facing %+.1f deg'
        % (math.degrees(off), math.degrees(FAR['align_skip']), bmx, bmy, math.degrees(robot.yaw)))
    if abs(off) > FAR['align_max_off']:
        say('1b. face is %.0f deg off the line of sight: looks like the side, no alignment' % math.degrees(off))
        return 'skip', found
    if abs(off) < FAR['align_skip']:
        say('1b. already square to the bag (%.0f deg): no alignment drive' % math.degrees(off))
        return 'skip', found
    c, s_ = math.cos(heading), math.sin(heading)
    lx, ly = look
    sx = bmx - (lx * c - ly * s_) - FAR['align_back_m'] * c
    sy = bmy - (lx * s_ + ly * c) - FAR['align_back_m'] * s_
    dx, dy = robot.inverse_apply(sx, sy)
    if math.hypot(dx, dy) > FAR['align_max_move_m']:
        say('1b. line-up point %.1f m away: too far, no alignment' % math.hypot(dx, dy))
        return 'skip', found
    segs = diff_drive_segments(dx, dy, wrap(heading - robot.yaw))
    say('1b. aligning to the bag: face %+.0f deg off the line of sight -> line-up point %.2f m away, '
        'then facing %+.0f deg' % (math.degrees(off), math.hypot(dx, dy), math.degrees(wrap(heading - robot.yaw))))
    io.announce('I am lining up with the bag.')
    if not io.drive(segs, abort):
        say('1b. line-up drive failed: %s' % getattr(io, 'drive_fail', None))
    _wait_still(io)
    again = _find_and_center(io, abort, expect)
    try:                                   # 30 Nov (user: log it): how square are we AFTER the line-up drive? (log only)
        r2 = io.robot_pose()
        f2 = io.bag_face(r2.apply(*again[0]), 2.5) if (r2 is not None and again) else None
        if f2 is not None:
            b2 = math.atan2(f2[0][1] - r2.y, f2[0][0] - r2.x)
            say('1b. LOG after the line-up drive: bag is %+.1f deg off square' % math.degrees(wrap(wrap(f2[1] + math.pi) - b2)))
        else:
            say('1b. LOG after the line-up drive: face not measured')
    except Exception as exc:
        say('1b. LOG after the line-up drive failed: %r' % exc)
    return 'aligned', again

def _wait_still(io, seconds=5.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not io.base_stationary(0.5):
        time.sleep(0.1)


def far_pickup(io, abort, expect_base_xy=None):
    """29 Nov far pickup (mission AND --grab-test-far). Returns the arm-server state dict
    (state HOLDING = holding the bag) or {'state': 'FAILED', 'detail': ...}.
    expect_base_xy: the POINTED bag in base_footprint (mission); None = the bag most straight ahead.
      1. D455 finds the bag (the LiDAR is higher than the bag and cannot see it)
      2. drive (arm folded) to a LOOK SPOT: bag ~12 cm beyond the arm's reference grasp spot,
         where the arm camera can still measure it
      3. arm READY -> arm camera MEASURE (handle midpoint, 1 s median)
      4. final turn + drive onto the reference grasp spot, BLIND on odometry (too close for the
         arm camera); the odometry-measured move shifts the saved reading
      5. PICKUP_SAVED plans from that shifted reading -> grab (the caller lowers / releases)"""
    import json as _json
    from . import arm_checks as ac
    from .arm_server import MEASURE_FILE, PICKUP_FILE
    from .geometry import arm_point_after_move, base_move_to_point, base_move_to_reference, move_between
    def fail(msg):
        say(msg)
        return {'state': 'FAILED', 'result': 'fail', 'detail': msg}
    expect = _ExpectBag(io, expect_base_xy) if expect_base_xy is not None else None
    mount = load_mount()
    if mount is None:
        return fail('no arm mount file (%s)' % MOUNT_FILE)
    if io.arm_state().get('state') not in ('HOMED', 'IDLE'):
        if getattr(io, 'arm_proc', None) is None:      # standalone test: start the arm server
            io.arm_start()
            end = time.monotonic() + 300
            while time.monotonic() < end and not abort.is_set() and \
                    io.arm_state().get('state') not in ('HOMED', 'IDLE', 'FAULT'):
                time.sleep(0.5)
        else:                                          # mission: server already running; READY first
            _arm_wait(io, 'RECOVER', ('IDLE',), 240, abort)
    if io.arm_state().get('state') not in ('HOMED', 'IDLE'):
        return fail('arm server not ready: %s' % io.arm_state())
    # 0. 29 Nov (user): an arm left at READY blocks the D455's view of the bag -> fold it first
    q = io.arm_state().get('q')
    if not q or abs(q[1] - 0.30) > 0.10 or abs(q[3] - 1.26) > 0.10:
        # 29 Nov (user): after every pickup trial go to READY FIRST, then home (never home
        # straight from a pickup / floor pose). RECOVER = open the empty gripper + friend's
        # safe return order to READY.
        at_ready = q and abs(q[1] + 0.35) < 0.05 and abs(q[3] + 1.50) < 0.05 and abs(q[4] + 0.20) < 0.10
        if not at_ready:
            say('0. arm not at READY: going to READY first')
            st = _arm_wait(io, 'RECOVER', ('IDLE',), 240, abort)
            if st.get('state') != 'IDLE':
                return fail('arm could not reach READY: %s' % st)
        say('0. folding the arm to HOME so it does not block the D455')
        st = _arm_wait(io, 'HOME', ('HOMED',), 240, abort)
        if st.get('state') != 'HOMED':
            return fail('arm did not fold: %s' % st)
    # 1. D455
    found = _find_and_center(io, abort, expect)
    if not found:
        io.announce('I cannot see the bag. Please put it about one and a half metres in front of me.')
        return fail('the bag was not seen by the D455')
    if FAR['align'] and getattr(io, 'bag_face', None) is not None and not abort.is_set():
        ref_a = mount.arm_to_base(*ac.REFERENCE_MID[:2])
        status, found2 = _align_to_face(io, abort, expect, found, mount,
                                        (ref_a[0] + FAR['look_extra_m'], ref_a[1]))
        if found2:                       # 30 Nov: ALWAYS take the refreshed reading (the robot may have backed off)
            found = found2
        elif status == 'aligned':
            return fail('the bag was lost after lining up with it')
    (bx, by), n = found
    say('1. D455: bag at x %.2f m, y %+.2f m from the robot centre (%d looks)' % (bx, by, n))
    # 2. drive to the look spot
    ref_b = mount.arm_to_base(*ac.REFERENCE_MID[:2])
    look = (ref_b[0] + FAR['look_extra_m'], ref_b[1])
    mv = base_move_to_point((bx, by), look)
    if mv is None:
        return fail('bag beside the robot: cannot drive to it')
    turn, fwd = mv
    fwd = min(fwd, math.hypot(bx, by) - FAR['keep_away_m'])
    if abs(turn) > FAR['max_turn']:
        return fail('bag too far to the side (%.0f deg): place it more in front' % math.degrees(turn))
    say('2. drive to the look spot: turn %+.1f deg, drive %+.2f m' % (math.degrees(turn), fwd))
    io.announce('I see the bag. I am driving to it.')
    segs = [s for s in (('rotate', turn), ('forward', fwd)) if abs(s[1]) > (0.017 if s[0] == 'rotate' else 0.01)]
    if segs and not io.drive(segs, abort):
        return fail('drive failed: %s' % getattr(io, 'drive_fail', None))
    _wait_still(io)
    # 3. arm READY + arm camera
    if io.arm_state().get('state') == 'HOMED':
        _arm_wait(io, 'READY', ('IDLE',), 180, abort, guard=True)
    if io.arm_state().get('state') != 'IDLE':
        return fail('arm not at READY: %s' % io.arm_state())
    def measure():
        s_ = {}
        for _ in range(GRAB['measure_tries']):
            s_ = _arm_wait(io, 'MEASURE', (), 15, abort)
            if s_.get('result') == 'ok' or abort.is_set():
                break
            say('3. no arm-camera measurement yet (%s), trying again' % s_.get('detail'))
        return s_

    st = measure()
    # 30 Nov (user): before the blind search, measure again from a slightly different spot
    for dx in FAR['remeasure_shifts_m']:
        if st.get('result') == 'ok' or abort.is_set():
            break
        say('3. the arm camera could not measure: moving %+.0f cm and measuring again' % (dx * 100))
        if not io.drive([('forward', dx)], abort):
            break
        _wait_still(io)
        st = measure()
    if st.get('result') != 'ok':
        say('3. the arm camera cannot measure the bag from the look spot: PICKUP with search instead')
        return _arm_wait(io, 'PICKUP', ('HOLDING', 'IDLE'), 420, abort, guard=True)
    # 30 Nov (user): a thin reading (few samples) is not enough to plan from: measure again
    for _ in range(FAR['min_samples_retries']):
        if st.get('samples', 0) >= FAR['min_samples'] or abort.is_set():
            break
        say('3. only %d arm-camera samples (want %d): measuring again' % (st.get('samples', 0), FAR['min_samples']))
        again = measure()
        if again.get('result') == 'ok' and again.get('samples', 0) >= st.get('samples', 0):
            st = again
    # 30 Nov (user): SQUARE UP from the arm camera's own handle line (the D455 face angle did not hold up:
    # -18 deg before the line-up drive, -21 after). Turn the robot by the error, measure again; no grab if far off.
    from .geometry import wrap as _wrap

    def read_reading(s_):
        return _json.loads(Path(s_.get('reading_file') or (LOG_DIR / MEASURE_FILE)).read_text())

    def yaw_error(rd):
        left, right = rd['base']['left_base_xyz_m'], rd['base']['right_base_xyz_m']
        return _wrap(math.atan2(right[1] - left[1], right[0] - left[0]) - ac.REF_YAW)

    reading = read_reading(st)
    sign, err = 1.0, yaw_error(reading)
    say('3b. LOG arm-camera handle line: %+.1f deg from the reference (%d samples)' % (math.degrees(err), st.get('samples', 0)))
    for k in range(FAR['square_tries']):
        if abs(err) <= FAR['square_tol'] or abort.is_set():
            break
        turn = max(-FAR['square_max_turn'], min(FAR['square_max_turn'], sign * err))
        say('3b. turning %+.0f deg to square up with the handle line (try %d/%d)' % (math.degrees(turn), k + 1, FAR['square_tries']))
        if not io.drive([('rotate', turn)], abort):
            return fail('could not turn to square up: %s' % getattr(io, 'drive_fail', None))
        _wait_still(io)
        st = measure()
        if st.get('result') != 'ok':
            say('3b. the arm camera lost the bag after the turn: PICKUP with search instead')
            return _arm_wait(io, 'PICKUP', ('HOLDING', 'IDLE'), 420, abort, guard=True)
        reading = read_reading(st)
        new = yaw_error(reading)
        say('3b. LOG after the turn: handle line %+.1f deg from the reference (%d samples)' % (math.degrees(new), st.get('samples', 0)))
        if abs(new) > abs(err) + 0.05:
            sign = -sign
        err = new
    if abs(err) > FAR['square_fail']:
        io.announce('I cannot line up with the bag. I will not grab it.')
        return fail('3b. the bag is still %.0f deg off square: no grab' % math.degrees(err))
    mid = st['mid']
    reading = _json.loads(Path(st.get('reading_file') or (LOG_DIR / MEASURE_FILE)).read_text())
    # final parking target: reference spot pushed grasp_offset_m further from the robot
    mb = mount.arm_to_base(*mid[:2])
    target = (ref_b[0] + FAR['grasp_offset_m'], ref_b[1])
    mv = base_move_to_point(mb, target)
    if mv is None:
        return fail('3. bag measured beside the robot: stopping')
    t, f = mv
    err = math.hypot(mb[0] - target[0], mb[1] - target[1])
    say('3. arm camera: bag %.1f cm from the grasp spot (%d samples) -> turn %+.1f deg, drive %+.1f cm'
        % (err * 100, st.get('samples', 0), math.degrees(t), f * 100))
    # 4. blind final move on odometry
    moved = (0.0, 0.0)
    if err > GRAB['tol_m']:
        if abs(t) > FAR['final_max_turn'] or abs(f) > FAR['final_max_forward']:
            return fail('4. final correction too big (turn %.0f deg, %.0f cm): stopping' % (math.degrees(t), f * 100))
        segs = [s for s in (('rotate', t), ('forward', f)) if abs(s[1]) > (0.009 if s[0] == 'rotate' else 0.004)]
        p0 = io.rio.nav.pose_in('odom')
        if segs and not io.drive(segs, abort):
            return fail('final move failed: %s' % getattr(io, 'drive_fail', None))
        _wait_still(io)
        p1 = io.rio.nav.pose_in('odom')
        if p0 is not None and p1 is not None:
            moved = move_between(p0, p1)
        else:
            moved = (t, f)
        say('4. blind final move: asked turn %+.1f deg / %+.1f cm, odometry says %+.1f deg / %+.1f cm'
            % (math.degrees(t), f * 100, math.degrees(moved[0]), moved[1] * 100))
    # 29 Nov (user): the robot parked X cm further back, but the planner must NOT know about
    # that X: it gets the reading as if the robot had driven the full way to the reference spot,
    # so the arm does the friend's validated reference motion and the gripper lands X cm nearer
    # the robot on the bag. (Before, the X went into the reading and the arm simply reached the
    # extra X: the grab did not change.) The TRUE position is kept for the grip check.
    x = FAR['grasp_offset_m']
    true_base = {k: arm_point_after_move(reading['base'][k], moved[0], moved[1], mount)
                 for k in ('left_base_xyz_m', 'right_base_xyz_m')}
    for key in ('left_base_xyz_m', 'right_base_xyz_m'):
        reading['base'][key] = arm_point_after_move(reading['base'][key], moved[0], moved[1] + x, mount)
    reading['true_base'] = dict(reading['base'], **true_base)
    _, _, mt = ac.contacts(reading['true_base'])
    _, _, mp = ac.contacts(reading['base'])
    mtb, mpb = mount.arm_to_base(*mt[:2]), mount.arm_to_base(*mp[:2])
    say('4. robot parked %.0f cm back: bag really %.1f cm beyond the reference spot; planner told %.1f cm '
        '(gripper lands %.0f cm nearer the robot)'
        % (x * 100, (mtb[0] - ref_b[0]) * 100, (mpb[0] - ref_b[0]) * 100, x * 100))
    (LOG_DIR / PICKUP_FILE).write_text(_json.dumps(reading))
    # 5. grab from the shifted reading
    io.announce('Please step back. My arm is moving.')
    watch = _BaseWatch(io)                 # 29 Nov (user): does the base move during the grab?
    st = _arm_wait(io, 'PICKUP_SAVED', ('HOLDING', 'IDLE'), 420, abort, guard=True)
    say('5. BASE DURING GRAB: ' + watch.stop())
    return st


def grab_test_far(io, abort):
    """--grab-test-far: far pickup of the bag most straight ahead, hold 3 s, lower, release."""
    st = far_pickup(io, abort)
    return _hold_lower_release(io, abort, st)


class _BaseWatch:
    """29 Nov: sample the odometry pose while the arm grabs and report how far the base moved
    (the user saw the robot creep forward during the pickup)."""
    def __init__(self, io, period=0.1):
        self.io, self.samples, self.done = io, [], threading.Event()
        self.p0 = io.rio.nav.pose_in('odom')
        threading.Thread(target=self._run, args=(period,), daemon=True).start()

    def _run(self, period):
        while not self.done.is_set():
            p = self.io.rio.nav.pose_in('odom')
            if p is not None:
                self.samples.append(p)
            time.sleep(period)

    def stop(self):
        self.done.set()
        p0 = self.p0
        if p0 is None or not self.samples:
            return 'no odometry'
        def rel(p):                        # forward / left / yaw change in the start heading
            dx, dy = p.x - p0.x, p.y - p0.y
            c, s_ = math.cos(p0.yaw), math.sin(p0.yaw)
            return dx * c + dy * s_, -dx * s_ + dy * c, math.degrees(math.atan2(math.sin(p.yaw - p0.yaw),
                                                                              math.cos(p.yaw - p0.yaw)))
        moves = [rel(p) for p in self.samples]
        f, l, y = moves[-1]
        peak = max(moves, key=lambda m: math.hypot(m[0], m[1]))
        return ('end: forward %+.1f cm, left %+.1f cm, turn %+.1f deg | biggest: %.1f cm away '
                '(forward %+.1f cm) | %d odometry samples'
                % (f * 100, l * 100, y, math.hypot(peak[0], peak[1]) * 100, peak[0] * 100, len(moves)))


def _hold_lower_release(io, abort, st):
    say('PICKUP result: %s %s %s' % (st.get('state'), st.get('result', ''), st.get('detail', '')[:200]))
    if st.get('state') != 'HOLDING':
        return 1
    io.announce('I have your bag.')
    time.sleep(3.0)
    st = _arm_wait(io, 'LOWER', ('LOWERED',), 200, abort)
    if st.get('state') != 'LOWERED':
        say('LOWER failed: %s' % st)
        return 1
    st = _arm_wait(io, 'RELEASE', ('IDLE',), 260, abort)
    say('RELEASE: %s %s' % (st.get('state'), st.get('detail', '')))
    return 0 if st.get('state') == 'IDLE' else 1


NAV_TEST_PARAMS = dict(time_limit_s=3600.0)   # the 5-min clock does not stop a test run


def nav_test(io, abort):
    """Follow-and-return test (no arm, no bag). Keys (no Enter needed in a terminal):
    r = stop following and drive back to the start, f = follow again after a run, q = stop."""
    import select
    import termios
    import tty
    keys = []
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd) if sys.stdin.isatty() else None

    def reader():
        while not abort.is_set():
            r, _, _ = select.select([sys.stdin], [], [], 0.2)
            if r:
                c = sys.stdin.read(1)
                if not c:
                    return
                keys.append(c.lower())
    gallery = io.GALLERY
    if old is not None:
        tty.setcbreak(fd)
    threading.Thread(target=reader, daemon=True).start()
    rc = 1
    try:
        if '--no-enroll' not in sys.argv:
            # 28 Nov (user): wipe the old gallery and enroll first (start all over)
            if not io.enroll(abort):
                say('enrollment failed or stopped: no test run')
                return 1
        elif not gallery.exists():
            say('--no-enroll but no gallery at %s' % gallery)
            return 1
        while not abort.is_set():
            go_back = threading.Event()
            flow = TaskFlow(io, None, NAV_TEST_PARAMS, log=say, abort=abort)

            def keys_during_run():
                while not abort.is_set() and flow.state not in ('DONE', 'FAULT'):
                    while keys:
                        k = keys.pop(0)
                        if k == 'r' and not go_back.is_set():
                            say('KEY r: returning to the start')
                            go_back.set()
                        elif k == 'q':
                            say('KEY q: stopping')
                            abort.set()
                    time.sleep(0.05)
            threading.Thread(target=keys_during_run, daemon=True).start()
            say('NAV TEST: follow me; press r to send the robot back to the start, q to stop')
            state = flow.run_nav_test(go_back)
            rc = 0 if state == 'DONE' else 1
            say('NAV TEST finished: %s%s' % (state, (' (%s)' % flow.fault) if flow.fault else ''))
            say('press f to follow again from HERE (new start), q to quit')
            while not abort.is_set():
                if keys:
                    k = keys.pop(0)
                    if k == 'f':
                        break
                    if k == 'q':
                        abort.set()
                time.sleep(0.05)
    finally:
        if old is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        try:
            io.follower_stop()          # the follower must not hold the gallery open
        except Exception:
            pass
        io.wipe_gallery()               # 28 Nov (user): wipe the operator's embeddings after the test
    return rc


def main():
    args = sys.argv[1:]
    guest = args[args.index('--guest') + 1] if '--guest' in args else 'guest_1'
    follower_args = ['follow_distance:=1.4', 'face_threshold:=0.45', 'body_threshold:=0.60']
    abort = threading.Event()

    def on_signal(sig, _f):
        say('stop signal %s: stopping safely' % sig)
        abort.set()
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, on_signal)

    ctx = Context()
    rclpy.init(context=ctx, signal_handler_options=SignalHandlerOptions.NO)
    nav = NavSide(ctx, name='help_me_carry_task')
    io = CoordinatorIO(nav, guest, follower_args, str(PKG_MODELS / 'yolo11n-pose.pt'))
    ex = MultiThreadedExecutor(num_threads=3, context=ctx)
    ex.add_node(nav)
    threading.Thread(target=lambda: _spin(ex, ctx), daemon=True).start()   # keeps spinning during shutdown
    rc = 1
    try:
        if '--calibrate' in args:
            rc = calibrate(io, abort)
        elif '--nav-test' in args:
            rc = nav_test(io, abort)
        elif '--grab-test-far' in args:
            if '--offset-cm' in args:        # 29 Nov: offset sweep without editing the code
                FAR['grasp_offset_m'] = float(args[args.index('--offset-cm') + 1]) / 100.0
            if '--no-align' in args:         # 29 Nov: compare with the old straight-ahead behaviour
                FAR['align'] = False
            say('GRAB TEST FAR: parking offset %.0f cm, align first: %s'
                % (FAR['grasp_offset_m'] * 100, FAR['align']))
            rc = grab_test_far(io, abort)
        elif '--grab-test' in args:
            rc = grab_test(io, abort)
        else:
            mount = load_mount()
            say('arm mount: %s' % (mount if mount else 'NOT CALIBRATED (run with --calibrate)'))
            if '--no-enroll' in args:                 # keep the existing gallery, skip ENROLL
                io.enroll = lambda _abort: io.GALLERY.exists()
            # 30 Nov (user): the bag is carried BACK TO THE START and released there (rulebook order).
            # --release-in-place = the test order (release where picked up, then return empty)
            flow = TaskFlow(io, mount, {'release_in_place': '--release-in-place' in args,
                                       'carry_box': '--no-carry-box' not in args}, log=say, abort=abort)
            rc = 0 if flow.run() == 'DONE' else 1
    finally:
        try:
            io.follower_stop()
        except Exception:
            pass
        if '--calibrate' not in args and '--no-enroll' not in args and \
                '--grab-test' not in args and '--grab-test-far' not in args:
            io.wipe_gallery()          # 28 Nov (user): the operator's embeddings never outlive the task
        if io.arm_proc is not None and io.arm_proc.alive():
            try:
                io.arm_cmd('STOP')
                time.sleep(0.5)
                io.arm_cmd('QUIT')
            except OSError:
                pass
            io.arm_proc.stop(timeout=20)
        abort.set()
        rclpy.shutdown(context=ctx)
    return rc


def _spin(ex, ctx):
    while ctx.ok():
        try:
            ex.spin_once(timeout_sec=0.2)
        except Exception:      # context shut down while spinning
            break


if __name__ == '__main__':
    sys.exit(main())
