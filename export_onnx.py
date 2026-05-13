import sys, os, torch

root = os.path.dirname(os.path.abspath(__file__))
models_dir = os.path.join(root, 'src', 'perception', 'models')
sys.path.insert(0, models_dir)

from bisenetv2 import BiSeNetV2

model_path = os.path.join(models_dir, 'finetuned.pth')
output_path = os.path.join(root, 'bisenet.onnx')

model = BiSeNetV2(n_classes=3, aux_mode='eval')

ckpt = torch.load(model_path, map_location='cpu', weights_only=False)
sd = ckpt.get('model_state_dict', ckpt.get('state_dict', ckpt))

model_sd = model.state_dict()
filtered = {
    k: v for k, v in sd.items()
    if k in model_sd and v.shape == model_sd[k].shape
}

print(f"loaded weights: {len(filtered)}/{len(model_sd)}")
model.load_state_dict(filtered, strict=False)
model.eval()

class Wrapper(torch.nn.Module):
    def __init__(self, m):
        super().__init__()
        self.m = m

    def forward(self, x):
        return self.m(x)[0]

dummy = torch.randn(1, 3, 352, 640)

torch.onnx.export(
    Wrapper(model),
    dummy,
    output_path,
    opset_version=17,
    input_names=["image"],
    output_names=["logits"],
)

print(f"ONNX exported: {output_path}")