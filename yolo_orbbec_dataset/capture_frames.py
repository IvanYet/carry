#!/usr/bin/env python3
"""Save arm-camera (Orbbec) colour frames for YOLO training.

Frames are flipped left-right exactly like grasp_surface_v23.py does before YOLO
(BAG_RGB_MIRROR_TEST=1), so training pictures match what the detector sees.

usage: capture_frames.py <scene_name> [--fps 2] [--seconds 60]
Saves to raw/<scene_name>/<scene>_<n>.jpg. Ctrl+C stops.
"""
import argparse
import os
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

CONV = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR, 'bgra8': cv2.COLOR_BGRA2BGR}


def to_bgr(msg):
    ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}[msg.encoding]
    a = np.ndarray((msg.height, msg.width, ch), np.uint8, buffer=msg.data,
                   strides=(msg.step, ch, 1)).copy()
    if msg.encoding in CONV:
        a = cv2.cvtColor(a, CONV[msg.encoding])
    return cv2.flip(a, 1)  # same as the live detector


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scene')
    ap.add_argument('--fps', type=float, default=2.0)
    ap.add_argument('--seconds', type=float, default=0)
    ap.add_argument('--topic', default='/arm_camera/color/image_raw')
    a = ap.parse_args()
    out = Path(__file__).parent / 'raw' / a.scene
    out.mkdir(parents=True, exist_ok=True)
    n = len(list(out.glob('*.jpg')))
    rclpy.init(domain_id=0)
    node = Node('yolo_frame_capture')
    state = {'last': 0.0, 'n': n, 't0': time.monotonic()}

    def cb(msg):
        now = time.monotonic()
        if now - state['last'] < 1.0 / a.fps:
            return
        state['last'] = now
        p = out / ('%s_%04d.jpg' % (a.scene, state['n']))
        cv2.imwrite(str(p), to_bgr(msg), [cv2.IMWRITE_JPEG_QUALITY, 95])
        state['n'] += 1
        print('saved', p.name, flush=True)

    node.create_subscription(Image, a.topic, cb, qos_profile_sensor_data)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if a.seconds and time.monotonic() - state['t0'] > a.seconds:
                break
    except KeyboardInterrupt:
        pass
    print('total in %s: %d' % (out, state['n']), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    os.environ.pop('RMW_IMPLEMENTATION', None)
    os.environ.pop('CYCLONEDDS_URI', None)
    main()
