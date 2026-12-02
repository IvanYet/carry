"""Write YOLO folder from labels_draft.json + status.json (only 'ok'). usage: build_yolo.py OUTDIR [val_every]"""
import json, os, shutil, sys, cv2
out = sys.argv[1]; ve = int(sys.argv[2]) if len(sys.argv) > 2 else 6
d = json.load(open('labels_draft.json')); st = json.load(open('status.json'))
ok = sorted(f for f, s in st.items() if s == 'ok')
shutil.rmtree(out, ignore_errors=True)
for i, f in enumerate(ok):
    sp = 'val' if i % ve == ve - 1 else 'train'
    os.makedirs(f'{out}/images/{sp}', exist_ok=True); os.makedirs(f'{out}/labels/{sp}', exist_ok=True)
    h, w = cv2.imread(f).shape[:2]; name = os.path.basename(f)[:-4]
    shutil.copy(f, f'{out}/images/{sp}/{name}.jpg')
    with open(f'{out}/labels/{sp}/{name}.txt', 'w') as fh:
        for x1, y1, x2, y2 in d[f]:
            fh.write('0 %.6f %.6f %.6f %.6f\n' % ((x1+x2)/2/w, (y1+y2)/2/h, (x2-x1)/w, (y2-y1)/h))
open(f'{out}/data.yaml', 'w').write(f'path: {os.path.abspath(out)}\ntrain: images/train\nval: images/val\nnames:\n  0: paper_bag\n  1: person\n')
print(out, len(ok), 'images')
