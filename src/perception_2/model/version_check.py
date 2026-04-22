import torch

pt_path = "linxinya.pt"
ckpt = torch.load(pt_path, map_location="cpu", weights_only=False)

print("date:", ckpt.get("date"))
print("ultralytics version:", ckpt.get("version"))

ta = ckpt.get("train_args", {})
print("\n--- train_args (important) ---")
for k in ["model", "data", "imgsz", "epochs", "batch", "device", "optimizer", "lr0", "lrf", "cos_lr", "patience"]:
    if k in ta:
        print(f"{k}: {ta[k]}")

# 모델 구조 힌트
m = ckpt.get("model", None)
if m is not None:
    print("\nmodel class:", type(m))
    # nc / names 같은 정보가 들어있는 경우가 많음
    for attr in ["nc", "names", "yaml"]:
        if hasattr(m, attr):
            print(f"model.{attr}:", getattr(m, attr))
