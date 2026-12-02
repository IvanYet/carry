#!/usr/bin/env python3
"""Camera-only live test: runs OLD and NEW bag models on the arm camera feed.
Sends nothing to the arm. Prints one line per frame, saves annotated snapshots.
usage: live_compare.py [--seconds 30] [--fps 3] [--tag name]
"""
import argparse, os, time
from pathlib import Path
import cv2, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO

M = Path.home() / 'Desktop/robocup-v1-main/models'
MODELS = {'OLD': M / 'best_task1_yolo26_PHONE_OLD.pt', 'NEW': M / 'best_task1_yolo26.pt'}
CONF = 0.40  # same threshold grasp_surface_v23.py uses
CONV = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR, 'bgra8': cv2.COLOR_BGRA2BGR}


def to_bgr(msg):
    ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}[msg.encoding]
    a = np.ndarray((msg.height, msg.width, ch), np.uint8, buffer=msg.data,
                   strides=(msg.step, ch, 1)).copy()
    if msg.encoding in CONV:
        a = cv2.cvtColor(a, CONV[msg.encoding])
    return cv2.flip(a, 1)  # same flip as the live detector


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=30)
    ap.add_argument('--fps', type=float, default=3)
    ap.add_argument('--tag', default='live')
    a = ap.parse_args()
    out = Path(__file__).parent / 'live_test' / a.tag
    out.mkdir(parents=True, exist_ok=True)
    models = {k: YOLO(str(v)) for k, v in MODELS.items()}
    rclpy.init(domain_id=0)
    node = Node('yolo_live_compare_readonly')
    st = {'last': 0.0, 'n': 0, 'hits': {'OLD': 0, 'NEW': 0}, 'confs': {'OLD': [], 'NEW': []}}

    def cb(msg):
        now = time.monotonic()
        if now - st['last'] < 1.0 / a.fps:
            return
        st['last'] = now
        img = to_bgr(msg)
        vis = img.copy()
        parts = []
        for name, m in models.items():
            r = m.predict(img, conf=CONF, classes=[0], verbose=False, imgsz=640)[0]
            if len(r.boxes):
                k = int(r.boxes.conf.argmax())
                c = float(r.boxes.conf[k]); x1, y1, x2, y2 = map(int, r.boxes.xyxy[k].tolist())
                st['hits'][name] += 1; st['confs'][name].append(c)
                col = (0, 0, 255) if name == 'OLD' else (0, 255, 0)
                cv2.rectangle(vis, (x1, y1), (x2, y2), col, 2)
                cv2.putText(vis, f'{name} {c:.2f}', (x1, max(15, y1 - 5 if name == 'NEW' else y2 + 15)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
                parts.append(f'{name}: bag {c:.2f} at ({(x1+x2)//2},{(y1+y2)//2})')
            else:
                parts.append(f'{name}: -')
        st['n'] += 1
        if st['n'] % 3 == 1:
            cv2.imwrite(str(out / f'{a.tag}_{st["n"]:04d}.jpg'), vis)
        print(f'{st["n"]:3d}  ' + '   '.join(parts), flush=True)

    node.create_subscription(Image, '/arm_camera/color/image_raw', cb, qos_profile_sensor_data)
    t0 = time.monotonic()
    while rclpy.ok() and time.monotonic() - t0 < a.seconds:
        rclpy.spin_once(node, timeout_sec=0.2)
    n = max(1, st['n'])
    print(f'\nframes: {st["n"]}')
    for k in models:
        cs = st['confs'][k]
        print(f'{k}: bag found in {st["hits"][k]}/{st["n"]} frames ({100*st["hits"][k]/n:.0f}%), '
              f'avg conf {sum(cs)/max(1,len(cs)):.2f}')
    print(f'snapshots: {out}')
    node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    os.environ.pop('RMW_IMPLEMENTATION', None)
    os.environ.pop('CYCLONEDDS_URI', None)
    main()
