#!/usr/bin/env python3
"""Enroll a guest from the front and back, then follow only that guest with Nav2.

Keys in the live window:
  E  face scan: 10 face+body samples while the guest turns slowly (only the guest in view)
  B  start collecting back-view body samples after the enrolled person turns around
  F  enable following of the enrolled guest
  S  stop following and cancel the current Nav2 goal
  Q  quit

The saved gallery contains face/body embeddings and simple depth measurements, not frames.
"""
import hashlib
import json
import os
from pathlib import Path
import threading
import time

import cv2
import numpy as np
import rclpy
import torch
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # registers PointStamped support with tf2
from ultralytics import YOLO


FRONT_SAMPLES = 10  # face+body samples in the E face scan


def unit(vector):
    value = np.asarray(vector, dtype=np.float32).reshape(-1)
    norm = float(np.linalg.norm(value))
    if not np.isfinite(value).all() or norm < 1e-8:
        raise ValueError('invalid embedding')
    return value / norm


def score_gallery(gallery, query):
    if not gallery or query is None:
        return None
    values = sorted(float(np.dot(item, query)) for item in gallery)
    count = max(1, (len(values) + 2) // 3)
    return sum(values[-count:]) / count


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def package_model(name):
    return Path(get_package_share_directory('help_me_carry')) / 'models' / name


def decode_color_image(message):
    """Decode a ROS color image without cv_bridge's NumPy ABI dependency."""
    height, width = int(message.height), int(message.width)
    encoding = message.encoding.lower()
    channels = {'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4}.get(encoding)
    if channels is None:
        raise ValueError(f'Unsupported RealSense color encoding: {message.encoding}')
    row_bytes = width * channels
    if message.step < row_bytes or len(message.data) < height * message.step:
        raise ValueError('Color image data is shorter than its declared dimensions')
    rows = np.frombuffer(message.data, dtype=np.uint8,
                         count=height * message.step).reshape(height, message.step)
    image = rows[:, :row_bytes].reshape(height, width, channels).copy()
    if encoding == 'bgr8':
        return image
    if encoding == 'rgb8':
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    if encoding == 'bgra8':
        return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)


def decode_depth_image(message):
    """Decode aligned 16-bit or float depth rows, honoring ROS row stride."""
    height, width = int(message.height), int(message.width)
    encoding = message.encoding.upper()
    if encoding in ('16UC1', 'MONO16'):
        dtype = np.dtype('>u2' if message.is_bigendian else '<u2')
        output_type = np.uint16
    elif encoding == '32FC1':
        dtype = np.dtype('>f4' if message.is_bigendian else '<f4')
        output_type = np.float32
    else:
        raise ValueError(f'Unsupported RealSense depth encoding: {message.encoding}')
    row_bytes = width * dtype.itemsize
    if message.step < row_bytes or len(message.data) < height * message.step:
        raise ValueError('Depth image data is shorter than its declared dimensions')
    rows = np.frombuffer(message.data, dtype=np.uint8,
                         count=height * message.step).reshape(height, message.step)
    packed = np.ascontiguousarray(rows[:, :row_bytes])
    return packed.view(dtype).reshape(height, width).astype(output_type, copy=False)


class CarryFollow(Node):
    def __init__(self):
        super().__init__('carry_follow')
        self.declare_parameter('color_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera/color/camera_info')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('navigation_frame', 'odom')
        self.declare_parameter('guest_id', 'guest_1')
        self.declare_parameter('guest_label', 'Guest')
        self.declare_parameter('gallery_path', str(Path.home() / '.local/share/help-me-carry/guest_gallery.json'))
        self.declare_parameter('follow_distance', 1.4)
        self.declare_parameter('target_loss_grace', 1.25)
        self.declare_parameter('face_threshold', 0.45)
        self.declare_parameter('body_threshold', 0.60)
        self.declare_parameter('match_margin', 0.05)
        self.declare_parameter('show_window', True)
        self.declare_parameter('person_model', str(package_model('yolov8n.pt')))
        self.declare_parameter('osnet_model', str(package_model('osnet_x0_25_msmt17.onnx')))
        self.declare_parameter('yunet_model', str(package_model('face_detection_yunet_2023mar.onnx')))
        self.declare_parameter('sface_model', str(package_model('face_recognition_sface_2021dec.onnx')))

        p = lambda key: self.get_parameter(key).value
        self.guest_id = str(p('guest_id'))
        self.guest_label = str(p('guest_label'))
        self.gallery_path = Path(p('gallery_path')).expanduser()
        self.follow_distance = float(p('follow_distance'))
        self.target_loss_grace = float(p('target_loss_grace'))
        self.face_threshold = float(p('face_threshold'))
        self.body_threshold = float(p('body_threshold'))
        self.match_margin = float(p('match_margin'))
        self.show_window = bool(p('show_window'))
        if self.follow_distance < 0.8:
            raise ValueError('follow_distance must be at least 0.8 m')
        if self.target_loss_grace < 0.0:
            raise ValueError('target_loss_grace cannot be negative')

        paths = [p('person_model'), p('osnet_model'), p('yunet_model'), p('sface_model')]
        missing = [path for path in paths if not Path(path).is_file()]
        if missing:
            raise FileNotFoundError('Missing model file(s): ' + ', '.join(missing))
        import onnxruntime as ort
        options = ort.SessionOptions()
        options.intra_op_num_threads = 2
        options.inter_op_num_threads = 1
        self.osnet = ort.InferenceSession(p('osnet_model'), options,
                                          providers=['CPUExecutionProvider'])
        self.osnet_input = self.osnet.get_inputs()[0]
        shape = self.osnet_input.shape
        self.osnet_h, self.osnet_w = int(shape[2]), int(shape[3])
        self.mean = np.asarray([.485, .456, .406], np.float32).reshape(1, 1, 3)
        self.std = np.asarray([.229, .224, .225], np.float32).reshape(1, 1, 3)
        # Keep inference from claiming every CPU core on machines without CUDA.
        torch.set_num_threads(2)
        cv2.setNumThreads(2)
        self.yolo_device = 0 if torch.cuda.is_available() else 'cpu'
        self.detector = YOLO(p('person_model'))
        self.face_detector = cv2.FaceDetectorYN_create(
            p('yunet_model'), '', (640, 480), 0.85, 0.3, 5000)
        self.face_recognizer = cv2.FaceRecognizerSF_create(p('sface_model'), '')
        self.model_hashes = (sha256(p('osnet_model')), sha256(p('sface_model')))

        self.frame_lock = threading.Lock()
        self.latest = None
        self.camera_info = None
        self.create_subscription(CameraInfo, p('camera_info_topic'),
                                 self._on_camera_info, qos_profile_sensor_data)
        # Per-stage receive times so the window can say *why* no frame is shown.
        self.color_topic, self.depth_topic = p('color_topic'), p('depth_topic')
        self.last_rx = {'color': 0.0, 'depth': 0.0, 'sync': 0.0}
        self.last_stamp = {'color': None, 'depth': None}
        self.decode_error = None
        self.decode_error_at = 0.0
        self.last_diag_log = 0.0
        # RELIABLE, not sensor-data BEST_EFFORT: with CycloneDDS and default
        # UDP buffers, one lost fragment drops a whole 640x480 frame, and
        # best-effort color frames were often never delivered at all.
        image_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2,
                               reliability=ReliabilityPolicy.RELIABLE)
        color_sub = Subscriber(self, Image, self.color_topic, qos_profile=image_qos)
        depth_sub = Subscriber(self, Image, self.depth_topic, qos_profile=image_qos)
        color_sub.registerCallback(lambda msg: self._note_raw('color', msg))
        depth_sub.registerCallback(lambda msg: self._note_raw('depth', msg))
        self.image_sync = ApproximateTimeSynchronizer([color_sub, depth_sub], 5, 0.10)
        self.image_sync.registerCallback(self._on_images)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.nav_lock = threading.Lock()
        self.goal_handle = None
        self.goal_pending = False
        self.cancel_pending = False
        self.latest_goal = None
        self.sent_goal = None
        self.last_goal_send = 0.0
        self.goal_retry_after = 0.0
        self.person_xy = None
        self.person_xy_at = 0.0
        # Track trust: last accepted odom position of the followed guest and
        # consecutive weak identity readings per locked track.
        self.track_xy = None
        self.track_xy_at = 0.0
        self.identity_misses = {}
        self.max_identity_misses = 3      # ~1.4 s of weak body-only readings
        self.gate_base_m = 0.5            # depth noise allowance
        self.gate_speed_mps = 2.0         # fastest plausible walking speed
        self.min_id_box_height_px = 220   # smaller (farther, ~3 m+) crops: body score unreliable

        self.guests = self._load_gallery()
        self.tracker_bindings = {}
        self.pending_matches = {}
        self.identity_cache = {}
        self.enrollment = None
        self.enroll_requested = False
        self.follow_enabled = False
        self.follow_track_id = None
        self.follow_lost_since = None
        self.last_body_at = 0.0
        # On CUDA, YOLO+BoT-SORT takes ~7 ms at 640, so track every camera
        # frame like the guest-registration test; sparse frames caused track
        # ID switches that forced re-matching and stopped the robot. Keep the
        # 6.7 frames/s, 416 px cap only for CPU-only machines.
        if self.yolo_device == 'cpu':
            self.inference_period, self.yolo_imgsz = 0.15, 416
        else:
            self.inference_period, self.yolo_imgsz = 0.0, 640
        self.last_stop_log = 0.0
        self.last_inference_at = 0.0
        self.last_inference_error_at = 0.0
        self.status = 'E enroll front; turn around and press B; F follows; S stops; Q quits'
        self.last_frame_time = 0.0
        self.last_identity_at = {}
        self.get_logger().info('Carry My Luggage vision/follower ready; waiting for RealSense frames.')
        self.get_logger().info(f'YOLO inference device: {self.yolo_device}, imgsz {self.yolo_imgsz}, '
                               f'{"every frame" if self.inference_period == 0 else "6.7 frames/s cap"}')

    def _on_camera_info(self, message):
        self.camera_info = message

    def _note_raw(self, stream, message):
        self.last_rx[stream] = time.monotonic()
        self.last_stamp[stream] = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def _camera_diagnosis(self, now):
        """Name the first failing stage of the camera -> window pipeline."""
        color_ok = now - self.last_rx['color'] < 1.0
        depth_ok = now - self.last_rx['depth'] < 1.0
        if not color_ok and not depth_ok:
            return ('NO CAMERA MESSAGES: driver not publishing. Check for stopped '
                    '(Ctrl+Z) or duplicate realsense2_camera_node processes')
        if not color_ok:
            return f'NO COLOR messages on {self.color_topic}'
        if not depth_ok:
            return f'NO DEPTH messages on {self.depth_topic}'
        if self.decode_error is not None and now - self.decode_error_at < 2.0:
            return f'DECODE FAILURE: {self.decode_error}'
        if now - self.last_rx['sync'] >= 1.0:
            gap = abs(self.last_stamp['color'] - self.last_stamp['depth'])
            return f'NOT SYNCHRONIZED: color/depth stamps {gap:.3f}s apart (slop 0.10s)'
        return 'Frames synchronized; waiting for processing'

    def _on_images(self, color_msg, depth_msg):
        self.last_rx['sync'] = time.monotonic()
        try:
            color = decode_color_image(color_msg)
            depth = decode_depth_image(depth_msg)
        except Exception as exc:
            self.decode_error = str(exc)
            self.decode_error_at = time.monotonic()
            self.get_logger().warning(f'Camera image decode failed: {exc}',
                                      throttle_duration_sec=5.0)
            return
        with self.frame_lock:
            self.latest = (color.copy(), depth.copy(), color_msg, time.monotonic())

    def _load_gallery(self):
        if not self.gallery_path.exists():
            return {}
        payload = json.loads(self.gallery_path.read_text(encoding='utf-8'))
        if payload.get('format') != 1 or tuple(payload.get('model_sha256', [])) != self.model_hashes:
            raise RuntimeError('Guest gallery was made with different models; refusing to compare it.')
        guests = {}
        for item in payload.get('guests', []):
            front = item.get('front', {})
            back = item.get('back', {})
            guests[str(item['guest_id'])] = {
                'label': str(item.get('label', item['guest_id'])),
                'front_face': [unit(v) for v in front.get('face_embeddings', [])],
                'front_body': [unit(v) for v in front.get('body_embeddings', [])],
                'back_body': [unit(v) for v in back.get('body_embeddings', [])],
                'front_dimensions': front.get('dimensions'),
                'back_dimensions': back.get('dimensions'),
            }
        return guests

    def _save_gallery(self):
        payload = {
            'format': 1,
            'model_sha256': list(self.model_hashes),
            'guests': [],
        }
        for guest_id, item in self.guests.items():
            payload['guests'].append({
                'guest_id': guest_id,
                'label': item['label'],
                'front': {
                    'face_embeddings': [v.astype(float).tolist() for v in item['front_face']],
                    'body_embeddings': [v.astype(float).tolist() for v in item['front_body']],
                    'dimensions': item.get('front_dimensions'),
                },
                'back': {
                    'body_embeddings': [v.astype(float).tolist() for v in item['back_body']],
                    'dimensions': item.get('back_dimensions'),
                },
            })
        self.gallery_path.parent.mkdir(parents=True, exist_ok=True)
        temp = self.gallery_path.with_suffix(self.gallery_path.suffix + '.tmp')
        temp.write_text(json.dumps(payload, separators=(',', ':')) + '\n', encoding='utf-8')
        os.replace(temp, self.gallery_path)

    def _encode_body_batch(self, crops):
        if not crops:
            return []
        prepared = []
        for crop in crops:
            if crop is None or crop.shape[0] < 65 or crop.shape[1] < 35:
                prepared.append(None)
                continue
            rgb = cv2.cvtColor(cv2.resize(crop, (self.osnet_w, self.osnet_h)), cv2.COLOR_BGR2RGB)
            value = (rgb.astype(np.float32) / 255.0 - self.mean) / self.std
            prepared.append(value.transpose(2, 0, 1))
        valid = [x for x in prepared if x is not None]
        if not valid:
            return [None] * len(crops)
        expected = self.osnet_input.shape[0]
        batch_size = int(expected) if isinstance(expected, int) else len(valid)
        encoded = []
        for offset in range(0, len(valid), batch_size):
            part = valid[offset:offset + batch_size]
            input_batch = np.stack(part).astype(np.float32)
            if isinstance(expected, int) and len(part) < batch_size:
                input_batch = np.concatenate([input_batch, np.repeat(input_batch[-1:], batch_size - len(part), axis=0)])
            output = np.asarray(self.osnet.run(None, {self.osnet_input.name: input_batch})[0], dtype=np.float32)
            encoded.extend(unit(vector) for vector in output[:len(part)])
        vectors, index = [], 0
        for item in prepared:
            if item is None:
                vectors.append(None)
            else:
                vectors.append(encoded[index])
                index += 1
        return vectors

    @staticmethod
    def _crop(frame, box):
        x1, y1, x2, y2 = box
        h, w = frame.shape[:2]
        x1, x2 = max(0, x1), min(w, x2)
        y1, y2 = max(0, y1), min(h, y2)
        if x2 - x1 < 35 or y2 - y1 < 65:
            return None
        return frame[y1:y2, x1:x2].copy()

    def _attach_faces(self, frame, people):
        h, w = frame.shape[:2]
        self.face_detector.setInputSize((w, h))
        _, faces = self.face_detector.detect(frame)
        if faces is None:
            return
        for row in faces:
            fx, fy, fw, fh = row[:4]
            cx, cy = fx + fw / 2, fy + fh / 2
            contained = []
            for i, person in enumerate(people):
                x1, y1, x2, y2 = person['box']
                if x1 <= cx <= x2 and y1 <= cy <= y2:
                    contained.append(((x2 - x1) * (y2 - y1), i))
            if not contained or min(fw, fh) < 40:
                continue
            _, index = min(contained)
            try:
                aligned = self.face_recognizer.alignCrop(frame, row.reshape(1, -1))
                people[index]['face'] = unit(self.face_recognizer.feature(aligned))
                people[index]['face_box'] = tuple(map(int, row[:4]))
            except cv2.error:
                continue

    def _depth_m(self, depth, u, v):
        h, w = depth.shape[:2]
        if not (0 <= u < w and 0 <= v < h):
            return None
        radius = 5
        patch = depth[max(0, v-radius):min(h, v+radius+1),
                      max(0, u-radius):min(w, u+radius+1)].astype(np.float32)
        if depth.dtype == np.uint16:
            patch *= 0.001
        valid = patch[np.isfinite(patch) & (patch > 0.25) & (patch < 8.0)]
        if valid.size < 6:
            return None
        return float(np.median(valid))

    def _person_depth_distance(self, person, depth):
        """Estimate a person's range from the median valid depth in their torso."""
        h, w = depth.shape[:2]
        x1, y1, x2, y2 = person['box']
        box_w, box_h = x2 - x1, y2 - y1
        if box_w < 8 or box_h < 16:
            return None
        # The torso center is less likely than the box edge/feet to contain
        # background depth or floor returns. Keep margins to limit overlap.
        xa, xb = max(0, x1 + int(0.25 * box_w)), min(w, x2 - int(0.25 * box_w))
        ya, yb = max(0, y1 + int(0.20 * box_h)), min(h, y1 + int(0.68 * box_h))
        if xb <= xa or yb <= ya:
            return None
        patch = depth[ya:yb, xa:xb].astype(np.float32)
        if depth.dtype == np.uint16:
            patch *= 0.001
        valid = patch[np.isfinite(patch) & (patch > 0.3) & (patch < 6.0)]
        if valid.size < 12:
            return None
        return float(np.median(valid))

    def _measure_dimensions(self, person, depth, image_msg):
        """Rough full-body height and upper-body width from aligned RGB-D pixels."""
        info = self.camera_info
        if info is None or depth.shape[:2] != (image_msg.height, image_msg.width):
            return None
        x1, y1, x2, y2 = person['box']
        box_w, box_h = x2 - x1, y2 - y1
        if box_w < 35 or box_h < 80 or x1 < 0 or y1 < 0:
            return None
        fx, fy, cx = float(info.k[0]), float(info.k[4]), float(info.k[2])
        if fx <= 0 or fy <= 0:
            return None
        h, w = depth.shape[:2]
        xa, xb = max(0, x1 + int(0.2 * box_w)), min(w, x2 - int(0.2 * box_w))
        ya, yb = max(0, y1 + int(0.15 * box_h)), min(h, y2 - int(0.1 * box_h))
        region = depth[ya:yb, xa:xb].astype(np.float32)
        if depth.dtype == np.uint16:
            region *= 0.001
        valid = region[np.isfinite(region) & (region > 0.3) & (region < 6.0)]
        if valid.size < 30:
            return None
        z = float(np.median(valid))
        height_m = box_h * z / fy
        sy1 = max(0, min(h - 1, y1 + int(0.24 * box_h)))
        sy2 = max(sy1 + 1, min(h, y1 + int(0.40 * box_h)))
        strip = depth[sy1:sy2, xa:xb].astype(np.float32)
        if depth.dtype == np.uint16:
            strip *= 0.001
        rows, cols = np.where(np.isfinite(strip) & (strip > 0.3) & (strip < 6.0)
                              & (np.abs(strip - z) < 0.45))
        if cols.size < 12:
            shoulder_m = None
        else:
            pixels = cols + xa
            depths = strip[rows, cols]
            lateral = (pixels - cx) * depths / fx
            shoulder_m = float(np.percentile(lateral, 95) - np.percentile(lateral, 5))
        return {'height_m': float(height_m), 'upper_width_m': shoulder_m}

    @staticmethod
    def _median_dimensions(samples):
        valid = [item for item in samples if item is not None]
        if not valid:
            return None
        heights = [item['height_m'] for item in valid if item.get('height_m') is not None]
        widths = [item['upper_width_m'] for item in valid if item.get('upper_width_m') is not None]
        return {
            'height_m': float(np.median(heights)) if heights else None,
            'upper_width_m': float(np.median(widths)) if widths else None,
        }

    @staticmethod
    def _dimensions_conflict(reference, current):
        if not reference or not current:
            return False
        rh, ch = reference.get('height_m'), current.get('height_m')
        rw, cw = reference.get('upper_width_m'), current.get('upper_width_m')
        # Broad tolerances account for depth noise, posture, and loose clothing.
        if rh is not None and ch is not None and abs(float(rh) - float(ch)) > max(0.30, 0.20 * float(rh)):
            return True
        if rw is not None and cw is not None and abs(float(rw) - float(cw)) > max(0.25, 0.30 * float(rw)):
            return True
        return False

    def _person_location(self, person, depth, image_msg):
        info = self.camera_info
        if info is None or depth.shape[:2] != (image_msg.height, image_msg.width):
            return None
        x1, y1, x2, y2 = person['box']
        u = int((x1 + x2) / 2)
        # Project the feet when depth is valid; otherwise fall back to the lower legs.
        distance = self._depth_m(depth, u, max(y1, y2 - 5))
        if distance is None:
            v = max(y1, min(y2 - 3, int(y1 + 0.78 * (y2 - y1))))
            distance = self._depth_m(depth, u, v)
        else:
            v = max(y1, y2 - 5)
        if distance is None:
            return None
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        if fx <= 0 or fy <= 0:
            return None
        point = PointStamped()
        point.header = image_msg.header
        point.point.x = (u - cx) * distance / fx
        point.point.y = (v - cy) * distance / fy
        point.point.z = distance
        try:
            mapped = self.tf_buffer.transform(
                point, str(self.get_parameter('navigation_frame').value), timeout=Duration(seconds=0.12))
        except Exception:
            return None
        return (float(mapped.point.x), float(mapped.point.y), distance)

    def _profile_score(self, guest, body, face, dimensions):
        if face is not None and guest['front_face']:
            fs = score_gallery(guest['front_face'], face)
            bs = score_gallery(guest['front_body'], body)
            if fs is not None and fs < self.face_threshold:
                return None, 'front face conflict', fs, bs
            if fs is not None and fs >= self.face_threshold:
                if bs is None or bs >= 0.35:
                    if self._dimensions_conflict(guest.get('front_dimensions'), dimensions):
                        return None, 'front shape conflict', fs, bs
                    return 0.78 * fs + (0.22 * bs if bs is not None else 0.0), 'front face', fs, bs
                return None, 'front body conflict', fs, bs
        front = score_gallery(guest['front_body'], body)
        back = score_gallery(guest['back_body'], body)
        candidates = [(s, view) for s, view in ((front, 'front body'), (back, 'back body')) if s is not None]
        if not candidates:
            return None, 'no profile', None, None
        best, view = max(candidates)
        if best < self.body_threshold:
            return None, view, None, best
        dimensions_key = 'back_dimensions' if view == 'back body' else 'front_dimensions'
        if self._dimensions_conflict(guest.get(dimensions_key), dimensions):
            return None, view + ' shape conflict', None, best
        return best, view, None, best

    def _match_person(self, person):
        if person['body'] is None or person['track_id'] is None:
            return None
        scored = []
        # Help Me Carry has a single operator: compare only against the guest
        # this run follows. Other saved guests (old enrollments) with similar
        # clothing scored above the body threshold and made the operator's
        # back view ambiguous or a "conflict", dropping the lock.
        operator = {self.guest_id: self.guests[self.guest_id]} if self.guest_id in self.guests else {}
        for guest_id, guest in operator.items():
            score, view, face_score, body_score = self._profile_score(
                guest, person['body'], person['face'], person.get('dimensions'))
            if score is not None:
                scored.append((score, guest_id, view, face_score, body_score))
        scored.sort(reverse=True)
        if not scored:
            return None
        score, guest_id, view, face_score, body_score = scored[0]
        second = scored[1][0] if len(scored) > 1 else -1.0
        if score - second < self.match_margin:
            return {'state': 'AMBIGUOUS', 'score': score}
        return {'state': 'MATCH', 'guest_id': guest_id, 'score': score,
                'view': view, 'face_score': face_score, 'body_score': body_score}

    def _update_identity(self, people, now):
        current_ids = {p['track_id'] for p in people if p['track_id'] is not None}
        for track_id in list(self.tracker_bindings):
            if track_id not in current_ids:
                # Keep the active target's BoT-SORT binding briefly so a one- or
                # two-frame detector miss does not force identity re-enrollment.
                last_seen = self.last_identity_at.get(track_id, now)
                if (track_id != self.follow_track_id
                        or now - last_seen > self.target_loss_grace):
                    self.tracker_bindings.pop(track_id, None)
                continue
            person = next(p for p in people if p['track_id'] == track_id)
            # Small/partial crops can temporarily lack a body vector. Preserve
            # the previous identity decision for this locked track in that case.
            if person['body'] is None:
                continue
            match = self._match_person(person)
            if match is None or match.get('state') != 'MATCH':
                # A visible face that does not match stops at once. Weak
                # body-only readings (about 1 in 4 live back views scored
                # < 0.60) are counted; the follower tolerates a few in a row
                # while the track stays where the guest was (position gate).
                if person['face'] is not None:
                    self.identity_cache[track_id] = {'state': 'IDENTITY_UNCERTAIN'}
                elif self._identity_informative(person):
                    self.identity_misses[track_id] = self.identity_misses.get(track_id, 0) + 1
                # else: too far for body re-ID (live: 0.54-0.60 at 7-9 m), so a
                # weak score is not evidence; tracker + position gate hold the lock.
            elif match.get('guest_id') != self.tracker_bindings[track_id]:
                self.tracker_bindings.pop(track_id, None)
                self.identity_cache[track_id] = {'state': 'IDENTITY_CONFLICT'}
            else:
                self.identity_cache[track_id] = match
                self.last_identity_at[track_id] = now
                self.identity_misses[track_id] = 0

        bound_ids = set(self.tracker_bindings.values())
        candidates = []
        for person in people:
            track_id = person['track_id']
            if track_id is None or track_id in self.tracker_bindings:
                continue
            match = self._match_person(person)
            if match and match.get('state') == 'MATCH' and match['guest_id'] not in bound_ids:
                candidates.append((person, match))
            elif match:
                self.identity_cache[track_id] = match
            else:
                self.pending_matches.pop(track_id, None)
                # A seen face that fails to match is a contradiction, so the
                # far-range position handoff must not adopt this track.
                self.identity_cache[track_id] = {
                    'state': 'IDENTITY_UNCERTAIN' if person['face'] is not None else 'NEW_PERSON'}

        # During initial association or reacquisition, never choose among two
        # visible people who both look like the enrolled guest.
        counts = {}
        for _, match in candidates:
            counts[match['guest_id']] = counts.get(match['guest_id'], 0) + 1
        for person, match in candidates:
            track_id = person['track_id']
            if counts[match['guest_id']] > 1:
                self.pending_matches.pop(track_id, None)
                self.identity_cache[track_id] = {'state': 'IDENTITY_AMBIGUOUS', 'score': match['score']}
                continue
            previous = self.pending_matches.get(track_id)
            hits = previous[1] + 1 if previous and previous[0] == match['guest_id'] and now - previous[2] <= 1.5 else 1
            self.pending_matches[track_id] = (match['guest_id'], hits, now)
            if hits >= 3:
                self.tracker_bindings[track_id] = match['guest_id']
                self.identity_cache[track_id] = match
                self.last_identity_at[track_id] = now
                self.pending_matches.pop(track_id, None)
            else:
                self.identity_cache[track_id] = {
                    'state': f'MATCHING {hits}/3', 'candidate': match['guest_id'],
                    'score': match['score'], 'view': match['view'],
                }
        current = {p['track_id'] for p in people if p['track_id'] is not None}
        for track_id in list(self.pending_matches):
            if track_id not in current and now - self.pending_matches[track_id][2] > 1.5:
                self.pending_matches.pop(track_id, None)

    def _begin_enrollment(self, people, depth, now):
        if self.guest_id in self.guests:
            self.status = f'{self.guest_id} is already enrolled; change guest_id or delete its local gallery entry'
            return
        # Like the guest-registration test: enroll only when one person is in
        # view, so the face scan cannot pick up a bystander.
        if len(people) != 1:
            self.status = 'Enrollment starts when exactly one person is visible'
            return
        person = people[0]
        distance = self._person_depth_distance(person, depth)
        if (person['track_id'] is None or person['face'] is None
                or person['crop'] is None or distance is None):
            self.status = 'Enrollment needs a clear face, full body and valid torso depth'
            return
        self.enrollment = {
            'track_id': person['track_id'], 'stage': 'front', 'started': now,
            'last_sample': 0.0, 'front_face': [], 'front_body': [], 'back_body': [],
            'front_dimensions': [], 'back_dimensions': [],
        }
        self.status = (f'Enrolling nearest person at {distance:.2f} m, track '
                       f'{person["track_id"]} as {self.guest_label}: hold still, then turn slowly')

    def _capture_enrollment(self, people, now):
        enrollment = self.enrollment
        if enrollment is None:
            return
        if now - enrollment['started'] > 90.0:
            self.enrollment = None
            self.status = 'Enrollment timed out; press E to restart'
            return
        person = next((p for p in people if p['track_id'] == enrollment['track_id']), None)
        if person is None:
            self.enrollment = None
            self.status = 'Enrollment track was lost; press E and restart so views cannot be mixed'
            return
        if now - enrollment['last_sample'] < 0.45:
            return
        if enrollment['stage'] == 'front':
            count = len(enrollment['front_face'])
            if len(people) != 1:
                self.status = f'Face scan {count}/{FRONT_SAMPLES}: only the guest may be in view'
                return
            if person['face'] is None or person['body'] is None:
                self.status = f'Face scan {count}/{FRONT_SAMPLES}: face and full body must be visible'
                return
            if any((score_gallery(guest['front_face'], person['face']) or 0.0) >= self.face_threshold
                   and (score_gallery(guest['front_body'], person['body']) or 0.0) >= 0.40
                   for guest_id, guest in self.guests.items() if guest_id != self.guest_id):
                self.status = 'This person already matches another enrolled guest'
                return
            if any(float(np.dot(previous, person['face'])) >= 0.998
                   for previous in enrollment['front_face']):
                self.status = f'Face scan {count}/{FRONT_SAMPLES}: turn head/body slightly for a varied view'
                return
            enrollment['front_face'].append(person['face'].copy())
            enrollment['front_body'].append(person['body'].copy())
            enrollment['front_dimensions'].append(person.get('dimensions'))
            enrollment['last_sample'] = now
            self.status = f'Face scan {len(enrollment["front_face"])}/{FRONT_SAMPLES}; turn head and body slowly'
            if len(enrollment['front_face']) >= FRONT_SAMPLES:
                enrollment['stage'] = 'wait_back'
                self.status = 'Front saved; turn around, keep the same person in view, then press B'
        elif enrollment['stage'] == 'back':
            if person['body'] is None:
                self.status = f'Back samples {len(enrollment["back_body"])}/8: full body needs to be visible'
                return
            if person['face'] is not None:
                self.status = f'Back samples {len(enrollment["back_body"])}/8: turn until the face is out of view'
                return
            enrollment['back_body'].append(person['body'].copy())
            enrollment['back_dimensions'].append(person.get('dimensions'))
            enrollment['last_sample'] = now
            self.status = f'Back profile {len(enrollment["back_body"])}/8; keep turning slowly'
            if len(enrollment['back_body']) >= 8:
                self.guests[self.guest_id] = {
                    'label': self.guest_label,
                    'front_face': enrollment['front_face'],
                    'front_body': enrollment['front_body'],
                    'back_body': enrollment['back_body'],
                    'front_dimensions': self._median_dimensions(enrollment['front_dimensions']),
                    'back_dimensions': self._median_dimensions(enrollment['back_dimensions']),
                }
                self._save_gallery()
                self.tracker_bindings[enrollment['track_id']] = self.guest_id
                self.identity_cache[enrollment['track_id']] = {
                    'state': 'TRACKING', 'guest_id': self.guest_id, 'score': 1.0,
                    'view': 'registered track',
                }
                self.last_identity_at[enrollment['track_id']] = now
                self.follow_track_id = enrollment['track_id']
                self.enrollment = None
                self.status = f'Saved front and back profiles for {self.guest_label}; press F to follow'

    def _robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                str(self.get_parameter('navigation_frame').value),
                str(self.get_parameter('base_frame').value), rclpy.time.Time(),
                timeout=Duration(seconds=0.08))
            t, q = transform.transform.translation, transform.transform.rotation
            yaw = np.arctan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return float(t.x), float(t.y), float(yaw)
        except Exception:
            return None

    def _cancel_goal(self):
        self.latest_goal = None
        with self.nav_lock:
            handle = self.goal_handle
            if handle is None or self.cancel_pending:
                return
            self.cancel_pending = True
        future = handle.cancel_goal_async()
        future.add_done_callback(lambda result, expected=handle: self._cancel_done(result, expected))

    def _cancel_done(self, future, expected_handle):
        with self.nav_lock:
            if self.goal_handle is not expected_handle:
                return
            self.goal_handle = None
            self.cancel_pending = False
            self.sent_goal = None
        self._maybe_send_goal()

    def _goal_response(self, future):
        handle = future.result()
        with self.nav_lock:
            self.goal_pending = False
            if not handle.accepted:
                self.goal_handle = None
                self.sent_goal = None
                self.goal_retry_after = time.monotonic() + 2.0
                self.get_logger().warning('Nav2 rejected following goal; check odometry and costmaps.')
                return
            self.goal_handle = handle
            stale = self.latest_goal is None
        if stale:
            self._cancel_goal()
            return
        handle.get_result_async().add_done_callback(
            lambda result, expected=handle: self._goal_result(result, expected))

    def _goal_result(self, future, expected_handle):
        with self.nav_lock:
            # goal_pending: a replacement goal is in flight, so this result is
            # the preempted (aborted) old goal, not a real failure.
            if (self.goal_handle is not expected_handle or self.cancel_pending
                    or self.goal_pending):
                return
            result = future.result()
            succeeded = result.status == 4  # action_msgs/GoalStatus.STATUS_SUCCEEDED
            self.goal_handle = None
            if succeeded:
                self.goal_retry_after = 0.0
            else:
                self.sent_goal = None
                self.goal_retry_after = time.monotonic() + 2.0
        self._maybe_send_goal()

    def _maybe_send_goal(self):
        with self.nav_lock:
            if (self.latest_goal is None or self.goal_pending or self.cancel_pending
                    or time.monotonic() < self.goal_retry_after):
                return
            gx, gy, gyaw = self.latest_goal
            if self.sent_goal is not None:
                moved = float(np.hypot(gx - self.sent_goal[0], gy - self.sent_goal[1]))
                if self.goal_handle is not None:
                    # Update a running goal by sending a new one: Nav2 preempts
                    # it without stopping. Cancel-then-resend stopped the robot
                    # every update and made it zig-zag.
                    if moved < 0.8 or time.monotonic() - self.last_goal_send < 1.5:
                        return
                elif moved < 0.55:
                    return
            if not self.nav_client.server_is_ready():
                self.status = 'Target locked; waiting for Nav2 NavigateToPose server'
                return
            msg = PoseStamped()
            msg.header.frame_id = str(self.get_parameter('navigation_frame').value)
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = gx
            msg.pose.position.y = gy
            msg.pose.orientation.z = float(np.sin(gyaw / 2.0))
            msg.pose.orientation.w = float(np.cos(gyaw / 2.0))
            goal = NavigateToPose.Goal()
            goal.pose = msg
            self.goal_pending = True
            self.sent_goal = (gx, gy, gyaw)
            self.last_goal_send = time.monotonic()
        self.nav_client.send_goal_async(goal).add_done_callback(self._goal_response)

    def _handoff_lock(self, people, depth, color_msg, now):
        """Move the lock to a new tracker ID when BoT-SORT re-numbers the guest.

        Requires the guest's position to be recent, exactly one other track
        inside the position gate, and that track to have matched the guest on
        at least one identity refresh (instead of three). Returns
        (person, location) or (None, None).
        """
        if self.track_xy is None or now - self.track_xy_at > self.target_loss_grace:
            return None, None
        gated = []
        for person in people:
            tid = person['track_id']
            if tid is None or tid == self.follow_track_id:
                continue
            identity = self.identity_cache.get(tid, {})
            matched_once = self.guest_id in (identity.get('guest_id'), identity.get('candidate'))
            # A distant track cannot reach the body threshold; accept it on
            # position alone unless its identity was contradicted.
            far_uncontradicted = (not self._identity_informative(person)
                                  and identity.get('state') not in ('IDENTITY_UNCERTAIN', 'IDENTITY_CONFLICT')
                                  and person['face'] is None)
            if not (matched_once or far_uncontradicted):
                continue
            location = self._person_location(person, depth, color_msg)
            if location is not None and self._within_gate(location, now):
                gated.append((person, location, identity))
        if len(gated) != 1:
            return None, None
        person, location, identity = gated[0]
        old = self.follow_track_id
        if old is not None:
            self.tracker_bindings.pop(old, None)
        tid = person['track_id']
        self.follow_track_id = tid
        self.tracker_bindings[tid] = self.guest_id
        self.pending_matches.pop(tid, None)
        self.identity_cache[tid] = {**identity, 'state': 'MATCH', 'guest_id': self.guest_id}
        self.last_identity_at[tid] = now
        self.identity_misses[tid] = 0
        self._accept_track_position(location, now)
        self.get_logger().info(f'Tracker ID switch {old} -> {tid}: lock handed over (position + identity)')
        return person, location

    def _identity_informative(self, person):
        """Body re-ID is only trusted on crops big enough to carry detail."""
        x1, y1, x2, y2 = person['box']
        return (y2 - y1) >= self.min_id_box_height_px

    def _within_gate(self, location, now):
        """True when location is reachable from the guest's last accepted position."""
        if self.track_xy is None or location is None:
            return True
        age = now - self.track_xy_at
        jump = float(np.hypot(location[0] - self.track_xy[0], location[1] - self.track_xy[1]))
        return jump <= self.gate_base_m + self.gate_speed_mps * age

    def _accept_track_position(self, location, now):
        if location is not None:
            self.track_xy = (location[0], location[1])
            self.track_xy_at = now

    def _update_follow_goal(self, person, depth, color_msg, location=None):
        if not self.follow_enabled or person is None:
            self._cancel_goal()
            return
        if location is None:
            location = self._person_location(person, depth, color_msg)
        robot = self._robot_pose()
        if location is None or robot is None:
            self._cancel_goal()
            self.status = 'Target identity is held, but odometry/depth transform is missing; stopped'
            return
        # Low-pass the person's odom position: raw depth estimates jump
        # 0.3-0.4 m sideways between frames, which swung each goal left/right.
        now = time.monotonic()
        if self.person_xy is None or now - self.person_xy_at > 1.0:
            self.person_xy = location[:2]
        else:
            a = 0.35
            self.person_xy = (self.person_xy[0] + a * (location[0] - self.person_xy[0]),
                              self.person_xy[1] + a * (location[1] - self.person_xy[1]))
        self.person_xy_at = now
        px, py = self.person_xy
        rx, ry, _ = robot
        vx, vy = px - rx, py - ry
        distance = float(np.hypot(vx, vy))
        if distance < 1e-5:
            self._cancel_goal()
            return
        if distance <= self.follow_distance:
            self._cancel_goal()
            self.status = f'Following {self.guest_label}: holding {distance:.1f} m distance'
            return
        gx = px - self.follow_distance * vx / distance
        gy = py - self.follow_distance * vy / distance
        gyaw = float(np.arctan2(py - gy, px - gx))
        self.latest_goal = (gx, gy, gyaw)
        self._maybe_send_goal()
        if not self.nav_client.server_is_ready():
            self.status = 'Target locked; waiting for Nav2 NavigateToPose server'
            return
        self.status = f'Following {self.guest_label} from {distance:.1f} m ({self.identity_cache.get(person["track_id"], {}).get("view", "track")})'

    def _process_frame(self, frame, depth, color_msg, now):
        try:
            results = self.detector.track(
                frame, persist=True, tracker='botsort.yaml', classes=[0],
                conf=0.45, imgsz=self.yolo_imgsz, max_det=10,
                device=self.yolo_device, verbose=False)[0]
        except Exception as exc:
            self._cancel_goal()
            self.status = 'Vision inference failed; stopped'
            if now - self.last_inference_error_at >= 5.0:
                self.get_logger().error(f'Person detection failed: {exc}')
                self.last_inference_error_at = now
            results = None
        people = []
        if results is not None and results.boxes is not None:
            for box in results.boxes:
                coords = tuple(map(int, box.xyxy[0].tolist()))
                track = int(box.id[0]) if box.id is not None else None
                people.append({
                    'box': coords, 'track_id': track,
                    'confidence': float(box.conf[0]),
                    'crop': self._crop(frame, coords), 'body': None,
                    'face': None, 'face_box': None, 'dimensions': None,
                })
        if now - self.last_body_at >= 0.45:
            # Face detection, face embeddings, dimensions, and body embeddings
            # only feed identity/enrollment updates, so refresh them together.
            self._attach_faces(frame, people)
            for person in people:
                person['dimensions'] = self._measure_dimensions(person, depth, color_msg)
            vectors = self._encode_body_batch([person['crop'] for person in people])
            for person, vector in zip(people, vectors):
                person['body'] = vector
            self.last_body_at = now
            self._update_identity(people, now)
            # Faces exist only on refresh frames, so E is applied here.
            if self.enroll_requested:
                self.enroll_requested = False
                self._begin_enrollment(people, depth, now)
        else:
            for person in people:
                person['body'] = None
        self._capture_enrollment(people, now)

        selected = None
        selected_location = None
        if self.follow_enabled:
            if self.follow_track_id is not None:
                # Trust the locked track while it is visible, its identity has
                # not been contradicted, weak readings are not persistent, and
                # it stays where the guest could physically be.
                tid = self.follow_track_id
                person = next((p for p in people if p['track_id'] == tid), None)
                if (person is not None
                        and self.identity_cache.get(tid, {}).get('state') in ('TRACKING', 'MATCH')
                        and self.identity_misses.get(tid, 0) <= self.max_identity_misses):
                    location = self._person_location(person, depth, color_msg)
                    if self._within_gate(location, now):
                        selected, selected_location = person, location
                        self._accept_track_position(location, now)
                    else:
                        # Same tracker ID but an impossible jump: a swap.
                        self.tracker_bindings.pop(tid, None)
                        self.identity_cache[tid] = {'state': 'POSITION_JUMP'}
                if selected is None:
                    selected, selected_location = self._handoff_lock(people, depth, color_msg, now)
                if selected is not None:
                    self.follow_lost_since = None
                else:
                    if self.follow_lost_since is None:
                        self.follow_lost_since = now
                    # Stop immediately while retaining the identity/track lock
                    # briefly. Never keep moving toward a stale person position.
                    self._cancel_goal()
                    lost_for = now - self.follow_lost_since
                    if lost_for <= self.target_loss_grace:
                        self.status = (f'Target briefly lost; stopped, holding lock '
                                       f'({self.target_loss_grace - lost_for:.1f}s)')
                    else:
                        self.follow_track_id = None
                        # The prior track binding is no longer useful after the
                        # grace period; reacquisition uses the saved guest profile.
                        for track_id, guest_id in list(self.tracker_bindings.items()):
                            if guest_id == self.guest_id:
                                self.tracker_bindings.pop(track_id, None)
                        self.follow_lost_since = None
                        self.track_xy = None  # position is stale; full re-match needed
            if self.follow_track_id is None and self.guests:
                matches = [person for person in people
                           if person['track_id'] is not None and person['body'] is not None
                           and self.identity_cache.get(person['track_id'], {}).get('state') == 'MATCH'
                           and self.identity_cache[person['track_id']].get('guest_id') == self.guest_id]
                # Other people may remain in view; resume only when exactly one
                # person is confidently matched to this configured guest.
                if len(matches) == 1:
                    self.follow_track_id = matches[0]['track_id']
                    self.tracker_bindings[self.follow_track_id] = self.guest_id
                    self.identity_misses[self.follow_track_id] = 0
                    self.follow_lost_since = None
                    selected = matches[0]
                    selected_location = self._person_location(selected, depth, color_msg)
                    self._accept_track_position(selected_location, now)
                    self.status = 'Guest identity reacquired; continuing follow'
                else:
                    self._cancel_goal()
                    self.status = 'Guest lost; stopped until one clear match is visible'
            if selected is not None:
                self._update_follow_goal(selected, depth, color_msg, selected_location)
            elif now - self.last_stop_log >= 1.0:
                # Say why following is stopped, so stop-go can be traced.
                ids = [p['track_id'] for p in people]
                state = self.identity_cache.get(self.follow_track_id, {}).get('state')
                self.get_logger().info(
                    f'Follow stopped: {self.status} | follow_track={self.follow_track_id} '
                    f'state={state} visible_tracks={ids}')
                self.last_stop_log = now
        else:
            self._cancel_goal()

        if self.show_window:
            display = frame.copy()
            for person in people:
                x1, y1, x2, y2 = person['box']
                track = person['track_id']
                identity = self.identity_cache.get(track, {}) if track is not None else {}
                label = identity.get('guest_id') or identity.get('candidate') or identity.get('state', 'person')
                if track == self.follow_track_id:
                    actively_selected = (self.follow_enabled and selected is not None
                                         and selected['track_id'] == track)
                    color = (0, 210, 0) if actively_selected else (255, 220, 0)
                elif identity.get('state') == 'MATCH':
                    color = (0, 170, 255)
                else:
                    color = (0, 0, 220)
                cv2.rectangle(display, (x1, y1), (x2, y2), color, 2)
                cv2.putText(display, f'{label} track={track}', (x1, max(20, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.48, color, 2)
            cv2.rectangle(display, (0, 0), (display.shape[1], 48), (20, 20, 20), -1)
            cv2.putText(display, self.status[:120], (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.putText(display, 'E enroll | B back | F follow | S stop | Q quit', (8, 41),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (220, 220, 220), 1)
            cv2.imshow('Help Me Carry - enrolled guest follow', display)
            key = cv2.waitKey(1) & 0xFF
            if key < 128:
                key = ord(chr(key).lower())
            if key == ord('e'):
                self.enroll_requested = True
                self.status = 'Starting face scan...'
            elif key == ord('b'):
                if self.enrollment is None or self.enrollment['stage'] != 'wait_back':
                    self.status = 'Complete the front samples first, then turn around and press B'
                elif not any(p['track_id'] == self.enrollment['track_id'] for p in people):
                    self.enrollment = None
                    self.status = 'Enrollment target left view; restart front enrollment'
                else:
                    self.enrollment['stage'] = 'back'
                    self.status = 'Back enrollment: show your full back and turn slowly'
            elif key == ord('f'):
                if self.guest_id not in self.guests:
                    self.status = 'Enroll the guest front and back before following'
                else:
                    self.follow_enabled = True
                    self.follow_lost_since = None
                    self.status = 'Follow enabled; matching only the enrolled guest'
            elif key == ord('s'):
                self.follow_enabled = False
                self.follow_track_id = None
                self.follow_lost_since = None
                self._cancel_goal()
                self.status = 'Stopped by operator'
                self.track_xy = None
            elif key in (ord('q'), 27):
                self.follow_enabled = False
                self.follow_track_id = None
                self.follow_lost_since = None
                self._cancel_goal()
                return False
        return True

    def run_window(self):
        if self.show_window:
            cv2.namedWindow('Help Me Carry - enrolled guest follow', cv2.WINDOW_NORMAL)
        try:
            while rclpy.ok():
                with self.frame_lock:
                    item = self.latest
                    self.latest = None
                if item is None:
                    current_time = time.monotonic()
                    diagnosis = None
                    if current_time - self.last_frame_time > 1.0:
                        diagnosis = self._camera_diagnosis(current_time)
                        self.status = 'Waiting for camera frames'
                        if self.follow_enabled:
                            self._cancel_goal()
                            self.status = 'Camera frame timed out; stopped'
                        if current_time - self.last_diag_log >= 5.0:
                            self.get_logger().warning(f'No video: {diagnosis}')
                            self.last_diag_log = current_time
                    # Only replace the last annotated frame once the camera has
                    # actually timed out. Painting this between normal frames
                    # caused black flicker and swallowed the E/B/F keys.
                    if self.show_window and diagnosis is not None:
                        waiting = np.zeros((480, 640, 3), dtype=np.uint8)
                        cv2.putText(waiting, self.status[:70], (12, 32),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                                    (255, 255, 255), 1)
                        if diagnosis:
                            for row, start in enumerate(range(0, len(diagnosis), 62)):
                                cv2.putText(waiting, diagnosis[start:start + 62],
                                            (12, 70 + 24 * row), cv2.FONT_HERSHEY_SIMPLEX,
                                            0.5, (0, 200, 255), 1)
                        cv2.imshow('Help Me Carry - enrolled guest follow', waiting)
                        key = cv2.waitKey(1) & 0xFF
                        if key in (ord('q'), 27):
                            break
                        if key == ord('s'):
                            self.follow_enabled = False
                            self.follow_track_id = None
                            self.follow_lost_since = None
                            self._cancel_goal()
                    time.sleep(0.01)
                    continue
                frame, depth, msg, received_at = item
                self.last_frame_time = received_at
                if received_at - self.last_inference_at < self.inference_period:
                    continue
                self.last_inference_at = received_at
                if not self._process_frame(frame, depth, msg, received_at):
                    break
        finally:
            self.follow_enabled = False
            self._cancel_goal()
            if self.show_window:
                cv2.destroyAllWindows()


def main():
    rclpy.init()
    node = CarryFollow()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        node.run_window()
    except KeyboardInterrupt:
        pass
    finally:
        node.follow_enabled = False
        node.follow_lost_since = None
        node._cancel_goal()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
