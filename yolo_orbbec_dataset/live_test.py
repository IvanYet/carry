#!/usr/bin/env python3
"""Live view: new bag model on the arm camera (read-only, does not touch the robot's detector).

Window shows every box down to conf 0.05:
  green  = conf >= 0.80 (robot accepts)   orange = 0.15-0.80 (rejected)   grey = below 0.15 (ignored by the robot today)
Logs every frame to live_test_<time>/log.csv and saves an annotated picture every 2 s.
usage: live_test.py [--model PT] [--minutes 10]      press q in the window to stop
"""
import argparse
import csv
import os
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO

CONV = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR, 'bgra8': cv2.COLOR_BGRA2BGR}


def to_bgr(msg):
    ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}[msg.encoding]
    a = np.ndarray((msg.height, msg.width, ch), np.uint8, buffer=msg.data, strides=(msg.step, ch, 1)).copy()
    if msg.encoding in CONV:
        a = cv2.cvtColor(a, CONV[msg.encoding])
    return cv2.flip(a, 1)  # same as grasp_surface_v23.py


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='/home/hao/Desktop/best_orbbec_2026-12-01.pt')
    ap.add_argument('--minutes', type=float, default=10)
    a = ap.parse_args()
    out = Path(__file__).parent / time.strftime('live_test_%H%M%S')
    out.mkdir()
    model = YOLO(a.model)
    rclpy.init(domain_id=0)
    node = Node('bag_model_live_test')
    latest = {'msg': None}
    node.create_subscription(Image, '/arm_camera/color/image_raw', lambda m: latest.update(msg=m), qos_profile_sensor_data)
    logf = open(out / 'log.csv', 'w', newline='', buffering=1)
    log = csv.writer(logf)
    log.writerow(['t', 'n_boxes', 'confs', 'boxes_xyxy'])
    t0 = time.monotonic(); last_save = 0; n = 0
    cv2.namedWindow('NEW bag model - arm camera (q = quit)', cv2.WINDOW_NORMAL)
    cv2.resizeWindow('NEW bag model - arm camera (q = quit)', 960, 600)
    while rclpy.ok() and time.monotonic() - t0 < a.minutes * 60:
        rclpy.spin_once(node, timeout_sec=0.05)
        msg, latest['msg'] = latest['msg'], None
        if msg is None:
            continue
        im = to_bgr(msg)
        r = model.predict(im, conf=0.05, imgsz=640, classes=[0], verbose=False)[0]
        boxes = [(list(map(int, b.xyxy[0])), float(b.conf)) for b in r.boxes]
        t = time.monotonic() - t0
        log.writerow(['%.2f' % t, len(boxes), ' '.join('%.2f' % c for _, c in boxes),
                      ' '.join('%d,%d,%d,%d' % tuple(b) for b, _ in boxes)])
        vis = im.copy()
        for (x1, y1, x2, y2), c in boxes:
            col = (0, 200, 0) if c >= 0.8 else (0, 140, 255) if c >= 0.15 else (150, 150, 150)
            cv2.rectangle(vis, (x1, y1), (x2, y2), col, 3)
            cv2.putText(vis, '%.2f' % c, (x1, max(18, y1 - 6)), 0, 0.7, col, 2)
        cv2.putText(vis, '%.0fs  boxes: %d' % (t, len(boxes)), (8, 390), 0, 0.6, (0, 0, 255), 2)
        cv2.imshow('NEW bag model - arm camera (q = quit)', vis)
        if t - last_save >= 2.0:
            cv2.imwrite(str(out / ('%04d.jpg' % n)), vis); n += 1; last_save = t
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
    print('saved', out, flush=True)
    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    os.environ.pop('RMW_IMPLEMENTATION', None)
    main()
