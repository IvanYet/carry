"""ROS 2 wiring for the bag-pickup mission.

One process, two ROS contexts:
* nav context  : the robot's domain (ROS_DOMAIN_ID from ros_env.sh, 42). Nav2 action,
                 TF map/odom/base_footprint, /odom, /scan, /cmd_vel, D455 images,
                 and the mission's own services/topics under /bag_pickup.
* arm context  : domain 0, the friend's arm stack. Only SUBSCRIBES (joint feedback,
                 detector, converter). Arm commands go through the bridge's TTY only.
The two TF trees never meet (the arm URDF reuses nav frame names).
"""
import json
import math
import os
import signal
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data

from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, JointState, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from . import arm_checks as ac
from .geometry import Pose2D, wrap
from .mission import DEFAULTS, Mission, MissionIO
from .processes import ArmBridge, OPERATOR_COMMANDS, arm_env, make_arm_services

HOME = Path.home()
PATH_DEFAULTS = dict(
    active_c21n_dir=str(HOME / 'Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N'),
    arm_serial_port='/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_50:78:7D:17:3B:84-if00',
    # Friend's independent Step37 arm URDF (same arm geometry as his step35_rviz TF copy;
    # differs only in mesh paths + ros2_control block). Never the nav URDF.
    arm_tf_urdf=str(HOME / 'arm_step37_offline_ws/src/robot_arm/urdf/my_arm.urdf'),
    camera_script=str(HOME / 'arm_camera_vision_standalone/start_camera.sh'),
    detector_dir=str(HOME / 'Downloads/arm_bag_grasp_v23'),
    converter_script=str(HOME / 'arm_orbbec_integration/v23_to_arm_base.py'),
    moveit_ws=str(HOME / 'arm_step37_offline_ws'),
    bag_model=str(HOME / 'Desktop/robocup-v1-main/models/best_task1_yolo26.pt'),
    bag_class='paper_bag',
    bag_min_confidence=0.5,
    log_dir=str(HOME / '.ros/bag_pickup_logs'),
    image_topic='/camera/camera/color/image_raw',
    depth_topic='/camera/camera/aligned_depth_to_color/image_raw',
    camera_info_topic='/camera/camera/color/camera_info',
    start_arm_services_on_launch=True,
    max_linear=0.08, max_angular=0.30, stop_distance=0.33,
)


class NavSide(Node):
    def __init__(self, context, name='bag_pickup_orchestrator'):
        super().__init__(name, context=context)
        for k, v in {**DEFAULTS, **PATH_DEFAULTS}.items():
            self.declare_parameter(k, v)
        self.tf = Buffer(cache_time=Duration(seconds=10))
        self.tf_listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/bag_pickup/state', latched)
        self.carry_pub = self.create_publisher(Bool, '/bag_pickup/carry_ready', latched)
        self.odom = deque(maxlen=200)
        self.scan = None
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m),
                                 qos_profile_sensor_data)
        self.color = self.depth = self.info = None
        self.create_subscription(Image, self.p('image_topic'), lambda m: setattr(self, 'color', m), 2)
        self.create_subscription(Image, self.p('depth_topic'), lambda m: setattr(self, 'depth', m), 2)
        self.create_subscription(CameraInfo, self.p('camera_info_topic'), lambda m: setattr(self, 'info', m), 2)

    def p(self, name):
        return self.get_parameter(name).value

    def _on_odom(self, m):
        t = m.twist.twist
        self.odom.append((time.monotonic(), abs(t.linear.x), abs(t.angular.z)))

    def pose_in(self, frame):
        try:
            tr = self.tf.lookup_transform(frame, 'base_footprint', rclpy.time.Time())
        except TransformException:
            return None
        q = tr.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return Pose2D(tr.transform.translation.x, tr.transform.translation.y, yaw)


class ArmSide(Node):
    """Read-only listener on the arm's domain 0."""

    def __init__(self, context):
        super().__init__('bag_pickup_arm_listener', context=context)
        self.joints = deque(maxlen=200)   # 28 Nov: was 60; search looks up the pose of a past frame
        self.base = self.cam = None
        self.base_rx = self.cam_rx = None
        # 28 Nov: short history of every detector message (rx time, dict). The search used
        # only the LATEST message and missed 1-2 s windows of good measurements.
        self.cam_hist = deque(maxlen=300)
        self.base_hist = deque(maxlen=100)   # converter results (measured only), for the saved reading
        self.saved_reading = None            # set by the search when it confirms the bag
        self.create_subscription(JointState, '/arm_pose_preview/joint_states', self._on_joint, 10)
        # 30 Nov: keep the newest arm-camera colour picture (saved when a measurement fails, to see why)
        self.last_image = None
        from rclpy.qos import qos_profile_sensor_data
        for topic in ('/arm_camera/color/image_raw', '/arm_camera/camera/color/image_raw'):
            self.create_subscription(Image, topic, lambda m: setattr(self, 'last_image', m), qos_profile_sensor_data)
        self.create_subscription(String, '/arm_orbbec/contacts_base_readonly', self._on_base,
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/task1/arm_camera/bag_grasp_candidates', self._on_cam,
                                 qos_profile_sensor_data)

    def _on_joint(self, m):
        d = dict(zip(m.name, m.position))
        if all(n in d for n in ac.JOINT_NAMES):
            self.joints.append((time.monotonic(), [float(d[n]) for n in ac.JOINT_NAMES]))

    def _on_base(self, m):
        try:
            self.base, self.base_rx = json.loads(m.data), time.monotonic()
            self.base_hist.append((self.base_rx, self.base))
        except ValueError:
            pass

    def _on_cam(self, m):
        try:
            self.cam, self.cam_rx = json.loads(m.data), time.monotonic()
            self.cam_hist.append((self.cam_rx, self.cam))
        except ValueError:
            pass


class RosIO(MissionIO):
    def __init__(self, nav, arm):
        self.nav, self.arm = nav, arm
        p = nav.p
        self.active = Path(p('active_c21n_dir'))
        self.log_dir = Path(p('log_dir'))
        self.bridge = ArmBridge(self.active, p('arm_serial_port'), self.log_dir)
        self.services = make_arm_services({k: p(k) for k in (
            'arm_tf_urdf', 'camera_script', 'detector_dir', 'converter_script', 'moveit_ws')}, self.log_dir)
        self._model = None

    # ---- arm side
    def start_arm_services(self):
        missing = [str(x) for x in (self.active / 'RUN_CYCLE.sh', self.active / 'PLAN_FRESH.sh')
                   if not x.exists()]
        if missing:
            raise RuntimeError('arm files missing: %s' % missing)
        self.bridge.start()
        for proc in self.services.values():
            proc.start()

    def arm_services_status(self):
        st = {k: v.alive() for k, v in self.services.items()}
        st['arm_bridge'] = self.bridge.alive()
        return st

    def arm_joint_samples(self):
        return list(self.arm.joints)

    def arm_detection(self):
        a = self.arm
        return a.base, a.cam, a.base_rx, a.cam_rx

    def run_plan_fresh(self, timeout):
        try:
            r = subprocess.run(['bash', 'PLAN_FRESH.sh'], cwd=str(self.active), env=arm_env(0),
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout)
            text, rc = r.stdout.decode('utf-8', 'replace'), r.returncode
        except subprocess.TimeoutExpired as exc:
            text, rc = (exc.stdout or b'').decode('utf-8', 'replace') + '\nTIMEOUT', -1
        self.log_dir.mkdir(parents=True, exist_ok=True)
        (self.log_dir / ('plan_fresh_%s.log' % time.strftime('%Y%m%d_%H%M%S'))).write_text(text)
        return text, rc

    def plan_path(self):
        return self.active / 'c21_fresh_plan.json'

    # ---- nav side
    def robot_pose(self):
        return self.nav.pose_in('map')

    def _yolo(self):
        if self._model is None:
            from ultralytics import YOLO
            self._model = YOLO(self.nav.p('bag_model'))
        return self._model

    def _bag_point_once(self):
        n = self.nav
        color, depth, info = n.color, n.depth, n.info
        if color is None or depth is None or info is None:
            return None
        img = np.frombuffer(color.data, np.uint8).reshape(color.height, color.width, -1)
        if color.encoding == 'rgb8':
            img = img[:, :, ::-1]
        dep = np.frombuffer(depth.data, np.uint16).reshape(depth.height, depth.width)
        res = self._yolo().predict(img, verbose=False, conf=float(n.p('bag_min_confidence')))[0]
        names = res.names
        best = None
        for box, cls, conf in zip(res.boxes.xyxy.tolist(), res.boxes.cls.tolist(), res.boxes.conf.tolist()):
            if names[int(cls)] == n.p('bag_class') and (best is None or conf > best[1]):
                best = (box, conf)
        if best is None:
            return None
        x1, y1, x2, y2 = [int(v) for v in best[0]]
        w, h = x2 - x1, y2 - y1
        roi = dep[y1 + h // 4:y2 - h // 4, x1 + w // 4:x2 - w // 4]
        valid = roi[(roi >= 200) & (roi <= 5000)]
        if valid.size < 20:
            return None
        z = float(np.median(valid)) / 1000.0
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        pt = PointStamped()
        pt.header.frame_id = color.header.frame_id or info.header.frame_id
        pt.header.stamp = color.header.stamp
        u, v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        pt.point.x, pt.point.y, pt.point.z = (u - cx) * z / fx, (v - cy) * z / fy, z
        try:
            from tf2_geometry_msgs import do_transform_point
            tr = n.tf.lookup_transform('map', pt.header.frame_id, pt.header.stamp,
                                       timeout=Duration(seconds=0.2))
            out = do_transform_point(pt, tr).point
        except TransformException:
            return None
        return out.x, out.y

    def detect_bag_map(self, timeout):
        pts, deadline, last = [], time.monotonic() + timeout, None
        while time.monotonic() < deadline and len(pts) < 5:
            if self.nav.color is not last:
                last = self.nav.color
                p = self._bag_point_once()
                if p is not None:
                    pts.append(p)
            time.sleep(0.05)
        if len(pts) < 5:
            return None
        a = np.array(pts)
        med = np.median(a, axis=0)
        if np.max(np.linalg.norm(a - med, axis=1)) > 0.10:
            return None
        return float(med[0]), float(med[1])

    def navigate(self, pose, timeout, abort):
        if not self.nav.nav.wait_for_server(timeout_sec=5.0):
            return False
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.nav.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = pose.x, pose.y
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(pose.yaw / 2), math.cos(pose.yaw / 2)
        goal.pose = ps
        fut = self.nav.nav.send_goal_async(goal)
        deadline = time.monotonic() + timeout
        while not fut.done():
            if abort.is_set() or time.monotonic() > deadline:
                return False
            time.sleep(0.05)
        handle = fut.result()
        if not handle.accepted:
            return False
        self._goal = handle
        res = handle.get_result_async()
        while not res.done():
            if abort.is_set() or time.monotonic() > deadline:
                handle.cancel_goal_async()
                return False
            time.sleep(0.05)
        from action_msgs.msg import GoalStatus
        return res.result().status == GoalStatus.STATUS_SUCCEEDED

    def cancel_nav(self):
        g = getattr(self, '_goal', None)
        if g is not None:
            g.cancel_goal_async()
            self._goal = None

    def stop_base(self):
        for _ in range(3):
            self.nav.cmd.publish(Twist())
            time.sleep(0.02)

    def base_stationary(self, seconds):
        now = time.monotonic()
        recent = [s for s in self.nav.odom if now - s[0] <= seconds]
        if not recent or now - recent[-1][0] > 0.3 or recent[0][0] > now - seconds + 0.3:
            return False
        return all(v < 0.01 and w < 0.02 for _, v, w in recent)

    def base_moving(self):
        o = self.nav.odom
        if not o or time.monotonic() - o[-1][0] > 0.5:
            return True  # no odometry = cannot prove stationary
        return o[-1][1] > 0.02 or o[-1][2] > 0.05

    def _blocked(self, forward):
        """Return None if clear, else a short reason (27 Nov: reasons are logged)."""
        s = self.nav.scan
        if s is None:
            return 'no lidar scan'
        stop = float(self.nav.p('stop_distance'))
        for i, r in enumerate(s.ranges):
            a = wrap(s.angle_min + i * s.angle_increment + (0.0 if forward else math.pi))
            if abs(a) < math.radians(35) and s.range_min < r < stop:
                return 'obstacle %.2f m at %+.0f deg' % (r, math.degrees(a))
        return None

    def front_range(self, half_angle_deg=8.0):
        """Nearest LiDAR return straight ahead (the lidar is at the base centre)."""
        s = self.nav.scan
        if s is None:
            return None
        best = None
        for i, r in enumerate(s.ranges):
            a = wrap(s.angle_min + i * s.angle_increment)
            if abs(a) < math.radians(half_angle_deg) and s.range_min < r < s.range_max:
                best = r if best is None else min(best, r)
        return best

    def drive(self, segments, abort, stop_at_front=None):
        """stop_at_front (27 Nov): on forward motion, stop and finish as soon as the LiDAR sees
        something straight ahead at this range - the bag we are driving to - instead of trusting
        the camera's bag distance (and instead of the target bag tripping the safety stop)."""
        vmax, wmax = float(self.nav.p('max_linear')), float(self.nav.p('max_angular'))
        self.drive_fail = None
        self.stopped_at_front = None
        try:
            for kind, amount in segments:
                if kind != 'rotate' and self.stopped_at_front is not None:
                    continue        # LiDAR already stopped us at the bag: no more forward motion
                start = self.nav.pose_in('odom')
                if start is None:
                    self.drive_fail = 'no odom pose'
                    return False
                deadline = time.monotonic() + 5.0 + abs(amount) / (wmax if kind == 'rotate' else vmax) * 3
                while True:
                    if abort.is_set():
                        self.drive_fail = 'stop requested'
                        return False
                    if time.monotonic() > deadline:
                        self.drive_fail = 'timeout in %s %.2f' % (kind, amount)
                        return False
                    cur = self.nav.pose_in('odom')
                    if cur is None:
                        self.drive_fail = 'lost odom pose'
                        return False
                    t = Twist()
                    if kind == 'rotate':
                        err = wrap(start.yaw + amount - cur.yaw)
                        if abs(err) < 0.01:
                            break
                        t.angular.z = math.copysign(min(wmax, max(0.08, 1.5 * abs(err))), err)
                    else:
                        dx, _ = start.inverse_apply(cur.x, cur.y)
                        err = amount - dx
                        if abs(err) < 0.005:
                            break
                        if stop_at_front is not None and err > 0:
                            fr = self.front_range()
                            if fr is not None and fr <= stop_at_front:
                                # 27 Nov: stop going forward, but STILL do the remaining
                                # rotations (returning here left the robot slanted)
                                self.stopped_at_front = fr
                                self.stop_base()
                                break
                        why = self._blocked(err > 0)
                        if why:
                            # 27 Nov: wait (stopped) up to 8 s for the path to clear,
                            # e.g. the operator standing in front, instead of failing at once.
                            self.stop_base()
                            clear_by = time.monotonic() + 8.0
                            while why and time.monotonic() < clear_by and not abort.is_set():
                                time.sleep(0.2)
                                why = self._blocked(err > 0)
                            if why:
                                self.drive_fail = 'blocked: ' + why
                                return False
                            deadline += 8.0
                        t.linear.x = math.copysign(min(vmax, max(0.02, 1.0 * abs(err))), err)
                        t.angular.z = max(-0.2, min(0.2, 1.5 * wrap(start.yaw - cur.yaw)))
                    self.nav.cmd.publish(t)
                    time.sleep(0.05)
                self.stop_base()
            return True
        finally:
            self.stop_base()

    def publish_status(self, state, detail):
        self.nav.status_pub.publish(String(data=json.dumps({'state': state, 'detail': detail})))

    def on_carry_ready(self):
        self.nav.carry_pub.publish(Bool(data=True))


class Orchestrator:
    def __init__(self):
        self.nav_ctx, self.arm_ctx = Context(), Context()
        # Our own SIGINT/SIGTERM handling: rclpy's default handler shut the contexts
        # down without ever returning from spin, so cleanup never ran (26 Nov).
        no_sig = SignalHandlerOptions.NO
        rclpy.init(context=self.nav_ctx, signal_handler_options=no_sig)
        rclpy.init(context=self.arm_ctx, domain_id=0, signal_handler_options=no_sig)
        self.stop_requested = threading.Event()
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: self.stop_requested.set())
        self.nav = NavSide(self.nav_ctx)
        self.arm = ArmSide(self.arm_ctx)
        self.io = RosIO(self.nav, self.arm)
        self.mission = None
        self.thread = None
        n = self.nav
        n.create_service(Trigger, '/bag_pickup/start', self._start)
        n.create_service(Trigger, '/bag_pickup/stop', self._stop)
        n.create_service(Trigger, '/bag_pickup/confirm_grip', self._confirm)
        n.create_subscription(String, '/bag_pickup/operator_command', self._operator, 10)
        self.io.publish_status('IDLE', 'call /bag_pickup/start')
        n.carry_pub.publish(Bool(data=False))
        if n.p('start_arm_services_on_launch'):
            try:
                self.io.start_arm_services()
            except Exception as exc:
                n.get_logger().error('arm services not started: %s' % exc)

    def _busy(self):
        return self.thread is not None and self.thread.is_alive()

    def _start(self, req, res):
        if self._busy():
            res.success, res.message = False, 'mission already running (%s)' % self.mission.state
            return res
        if self.nav.count_publishers('/task2/follow_status') > 0:
            res.success, res.message = False, 'person follower is running; stop it first'
            return res
        params = {k: self.nav.p(k) for k in DEFAULTS}
        self.mission = Mission(self.io, params, log=self.nav.get_logger().info)
        self.thread = threading.Thread(target=self.mission.run, daemon=True, name='bag_pickup_mission')
        self.thread.start()
        res.success, res.message = True, 'started (base motion %s, arm motion %s)' % (
            params['allow_base_motion'], params['allow_arm_motion'])
        return res

    def _stop(self, req, res):
        if self.mission is not None:
            self.mission.abort.set()
        self.io.cancel_nav()
        self.io.stop_base()
        if self.io.bridge.alive():
            self.io.bridge.send('C21STOP')
        res.success, res.message = True, 'stop sent (axes stopped, nav cancelled; gripper unchanged)'
        return res

    def _confirm(self, req, res):
        m = self.mission
        if m is None or m.state != 'VERIFY_GRIP_AND_LIFT':
            res.success, res.message = False, 'not waiting for grip confirmation'
        else:
            m.grip_confirmed.set()
            res.success, res.message = True, 'grip confirmed by operator'
        return res

    def _operator(self, msg):
        cmd = msg.data.strip().upper()
        log = self.nav.get_logger()
        if cmd not in OPERATOR_COMMANDS:
            log.warn('operator command %r refused; allowed: %s' % (cmd, sorted(OPERATOR_COMMANDS)))
            return
        if self._busy() and cmd not in ('C21STATUS', 'C21STOP', 'X', '?', 'E'):
            log.warn('mission running; only status/stop commands accepted')
            return
        try:
            self.io.bridge.send(cmd, operator=True)
            log.info('operator command sent to arm bridge: %s' % cmd)
        except Exception as exc:
            log.error('operator command failed: %s' % exc)

    def spin(self):
        ex_nav = SingleThreadedExecutor(context=self.nav_ctx)
        ex_arm = SingleThreadedExecutor(context=self.arm_ctx)
        ex_nav.add_node(self.nav)
        ex_arm.add_node(self.arm)
        def spin_arm():
            while not self.stop_requested.is_set() and self.arm_ctx.ok():
                ex_arm.spin_once(timeout_sec=0.2)
        threading.Thread(target=spin_arm, daemon=True).start()
        try:
            while not self.stop_requested.is_set() and self.nav_ctx.ok():
                ex_nav.spin_once(timeout_sec=0.2)
        finally:
            self.nav.get_logger().info('shutting down: stopping arm programs')
            self.shutdown()

    def shutdown(self):
        if self.mission is not None:
            self.mission.abort.set()
        try:
            self.io.stop_base()
        except Exception:
            pass
        # Stop everything in parallel: one-by-one took longer than launch's SIGKILL
        # timeout and left the arm programs running (seen 26 Nov).
        # Bridge: C21STOP, then Ctrl+C. Gripper is left as it is.
        stoppers = [threading.Thread(target=self.io.bridge.stop)]
        stoppers += [threading.Thread(target=p.stop) for p in self.io.services.values()]
        for t in stoppers:
            t.start()
        for t in stoppers:
            t.join(15)
        for ctx in (self.nav_ctx, self.arm_ctx):
            if ctx.ok():
                rclpy.shutdown(context=ctx)


def main():
    o = Orchestrator()
    try:
        o.spin()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
