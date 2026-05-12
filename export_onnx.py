import sys, os, torch
sys.path.insert(0, '/opt/ros/humble/lib/python3.10/site-packages')  # 필요시 조정

models_dir = '/home/team1/cmh/seame_ros/src/perception/models'  # 실제 경로로 교체
sys.path.insert(0, models_dir)
from bisenetv2 import BiSeNetV2

model = BiSeNetV2(n_classes=3, aux_mode='eval')
ckpt = torch.load("finetuned.pth", map_location='cpu', weights_only=False)
sd = ckpt.get('model_state_dict', ckpt.get('state_dict', ckpt))
model_sd = model.state_dict()
filtered = {k: v for k, v in sd.items() if k in model_sd and v.shape == model_sd[k].shape}
model.load_state_dict(filtered, strict=False)
model.eval()

class Wrapper(torch.nn.Module):
    def __init__(self, m): super().__init__(); self.m = m
    def forward(self, x): return self.m(x)[0]

dummy = torch.randn(1, 3, 352, 640)
torch.onnx.export(Wrapper(model), dummy, "bisenet.onnx",
    opset_version=17, input_names=["image"], output_names=["logits"])
print("ONNX exported.")