# Paper bag dataset: Orbbec arm camera (1 Dec 2026)

Recorded on the robot with the arm at READY (the look pose), Orbbec colour 640×400 at 2 frames/s.
Frames are **flipped left↔right**, exactly as the live detector (`grasp_surface_v23.py`, `BAG_RGB_MIRROR_TEST=1`)
flips them before running YOLO, so training pictures look like what the robot sees.

| | train | val |
|---|---|---|
| frames with a bag | 302 (313 boxes) | 48 (48 boxes) |
| empty floor (no bag) | 12 | 12 |

- Classes are the same as the old model: `0 paper_bag`, `1 person`. Only `paper_bag` is labelled here.
- Box = the whole bag **including its handles**, **not** the hand holding it.
- Includes: close/middle/far, left/centre/right, half out of the picture, turned and side-on, handles up/folded,
  lying down, held in a hand, legs and shadows in view, colour-tint changes from the camera's auto white balance.
- Val = whole blocks of 12 consecutive frames, so near-identical neighbours are never split between train and val.
- Near-duplicate frames were removed. 5 blurry/unclear frames were left out.

## Train (on the desktop with the GPU)

```bash
pip install ultralytics
```

```bash
yolo detect train data=data.yaml model=yolo11s.pt epochs=100 imgsz=640 batch=16 patience=30 name=orbbec_bag
```

Run it from inside this folder. The result is `runs/detect/orbbec_bag/weights/best.pt`.
`yolo11s.pt` downloads by itself the first time. `yolo11n.pt` is smaller and faster if the laptop GPU struggles.
On Google Colab: upload this folder, then run the same command with `!` in front.

## Good to know

- Only `paper_bag` boxes are here. A model trained on this folder alone will **not detect people**.
  The D455 bag search in the mission (`SELECT_BAG`) uses the same model file, so either:
  - use the new model only for the arm camera (change `--model` in `arm_bag_grasp_v23/run.sh`) and keep the old one for the D455, or
  - merge this folder with the old phone-photo dataset (which has `person` boxes) and train once on both.
- All pictures are on one floor (light tiles) in one room. Some recordings on another floor and with other bags
  will help it at the competition venue.
- Old model for comparison/fallback: `~/Desktop/robocup-v1-main/models/best_task1_yolo26.pt`
  (also in `BACKUP_2026-12-01_before_simultaneous_arm_and_new_yolo/`).
