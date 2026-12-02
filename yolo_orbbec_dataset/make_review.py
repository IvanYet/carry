"""Pick a default box per frame and draw review grids. labels_draft.json = {frame: [[x1,y1,x2,y2],...]}"""
import cv2, json, os, sys, numpy as np
P = json.load(open('proposals.json'))
def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    u = (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - ix*iy
    return ix*iy / u if u else 0
draft = {}
if os.path.exists('labels_draft.json'): draft = json.load(open('labels_draft.json'))
else:
    for f, v in P.items():
        c = sorted(v['old'] + v['coco'], key=lambda b: -b[4]); keep = []
        for b in c:
            if all(iou(b, k) < .4 for k in keep) and (b[4] >= .25 or not keep and b[4] >= .05): keep.append(b)
        draft[f] = [[round(x) for x in b[:4]] for b in keep]
    json.dump(draft, open('labels_draft.json', 'w'), indent=0)
fs = sorted(draft); os.makedirs('review', exist_ok=True)
W, H, C, R = 288, 180, 5, 4
for g in range(0, len(fs), C*R):
    tiles = []
    for i, f in enumerate(fs[g:g+C*R]):
        im = cv2.imread(f)
        for b in P[f]['old'] + P[f]['coco']:
            cv2.rectangle(im, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (160, 160, 160), 1)
        for b in draft[f]:
            cv2.rectangle(im, tuple(b[:2]), tuple(b[2:]), (0, 255, 0), 3)
        im = cv2.resize(im, (W, H))
        cv2.putText(im, '%d' % (g+i), (4, 22), 0, .7, (0, 0, 255), 2)
        tiles.append(im)
    while len(tiles) < C*R: tiles.append(np.zeros((H, W, 3), np.uint8))
    cv2.imwrite('review/grid_%03d.jpg' % (g // (C*R)), np.vstack([np.hstack(tiles[r*C:(r+1)*C]) for r in range(R)]))
json.dump(fs, open('review/index.json', 'w'))
print(len(fs), 'frames,', -(-len(fs)//(C*R)), 'grids')
