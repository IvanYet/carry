"""Drop near-duplicate frames, then propose paper_bag boxes (old model, low conf) -> proposals.json"""
import cv2, glob, json, numpy as np, sys
from ultralytics import YOLO
fs = sorted(glob.glob('raw/*/*.jpg'))
keep, prev = [], None
for f in fs:
    g = cv2.resize(cv2.imread(f, 0), (80, 50)).astype(np.float32)
    if prev is None or np.abs(g - prev).mean() > 4.0:
        keep.append(f); prev = g
print('frames', len(fs), 'kept after dedupe', len(keep))
old = YOLO('/home/hao/Desktop/robocup-v1-main/models/best_task1_yolo26.pt')
coco = YOLO('/home/hao/Desktop/restaurant_v2/models/yolo11s.pt')
out = {}
for f in keep:
    r = old.predict(f, conf=0.05, imgsz=640, verbose=False)[0]
    bags = [[*map(float, b.xyxy[0]), float(b.conf)] for b in r.boxes if int(b.cls) == 0]
    r2 = coco.predict(f, conf=0.05, imgsz=640, classes=[24, 26, 28], verbose=False)[0]  # backpack, handbag, suitcase
    cb = [[*map(float, b.xyxy[0]), float(b.conf)] for b in r2.boxes]
    out[f] = {'old': bags, 'coco': cb}
json.dump(out, open('proposals.json', 'w'))
n_old = sum(1 for v in out.values() if v['old']); n_coco = sum(1 for v in out.values() if v['coco'])
print('frames with old-model bag', n_old, '| with coco bag', n_coco, '| neither', sum(1 for v in out.values() if not v['old'] and not v['coco']))
