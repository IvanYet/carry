"""Run YOLO training on this laptop without matplotlib (system matplotlib is built for numpy 1.x).
usage: train_nomatplotlib.py DATA_YAML NAME EPOCHS"""
import sys, types
mpl = types.ModuleType('matplotlib'); fm = types.ModuleType('matplotlib.font_manager')
fm.findSystemFonts = lambda *a, **k: []; mpl.font_manager = fm; mpl.use = lambda *a, **k: None
sys.modules['matplotlib'] = mpl; sys.modules['matplotlib.font_manager'] = fm
from ultralytics import YOLO
import ultralytics.utils.checks as _c, ultralytics.data.utils as _du
_c.check_font = _du.check_font = lambda *a, **k: None  # no font download / matplotlib
data, name, ep = sys.argv[1], sys.argv[2], int(sys.argv[3])
YOLO('/home/hao/Desktop/restaurant_v2/models/yolo11s.pt').train(
    data=data, epochs=ep, imgsz=640, batch=16, project='runs', name=name, exist_ok=True,
    plots=False, workers=4, verbose=False)
