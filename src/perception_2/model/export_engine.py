# export_engine.py
import sys, types

# --- torchvision stub (ultralytics import 통과용) ---
tv = types.ModuleType("torchvision")
tv.__version__ = "0.0-stub"
tv.ops = types.ModuleType("torchvision.ops")  # ops가 필요할 때가 있어 빈 모듈만 제공
sys.modules["torchvision"] = tv
sys.modules["torchvision.ops"] = tv.ops
# -----------------------------------------------

from ultralytics import YOLO

m = YOLO("linxinya.pt")
m.export(
    format="engine",
    imgsz=640,
    device=0,
    half=True,
    dynamic=False,
    nms=True
)
