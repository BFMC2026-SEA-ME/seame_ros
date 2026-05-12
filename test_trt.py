import tensorrt as trt
import torch
import numpy as np
import time

TRT_LOGGER = trt.Logger(trt.Logger.WARNING)

# 엔진 로드
with open('bisenet_fp16.engine', 'rb') as f:
    runtime = trt.Runtime(TRT_LOGGER)
    engine = runtime.deserialize_cuda_engine(f.read())
context = engine.create_execution_context()

# 바인딩 확인 (TRT 8.x API)
print(f"바인딩 수: {engine.num_bindings}")
for i in range(engine.num_bindings):
    name = engine.get_binding_name(i)
    shape = engine.get_binding_shape(i)
    is_input = engine.binding_is_input(i)
    print(f"  {'입력' if is_input else '출력'}: {name} {shape}")

# CUDA 버퍼 할당 (TRT 8.x: 인덱스 기반)
input_shape = engine.get_binding_shape(0)   # (1,3,352,640)
output_shape = engine.get_binding_shape(1)  # (1,3,352,640)

input_buf  = torch.empty(tuple(input_shape),  dtype=torch.float16, device='cuda')
output_buf = torch.empty(tuple(output_shape), dtype=torch.float16, device='cuda')

# 더미 입력으로 추론
dummy = np.random.rand(1, 3, 352, 640).astype(np.float32)

# 워밍업
for _ in range(5):
    input_buf.copy_(torch.from_numpy(dummy).cuda().half())
    bindings = [input_buf.data_ptr(), output_buf.data_ptr()]
    context.execute_async_v2(bindings=bindings,
                            stream_handle=torch.cuda.current_stream().cuda_stream)
    torch.cuda.synchronize()

# 속도 측정
N = 50
start = time.perf_counter()
for _ in range(N):
    input_buf.copy_(torch.from_numpy(dummy).cuda().half())
    context.execute_async_v2(bindings=bindings,
                            stream_handle=torch.cuda.current_stream().cuda_stream)
    torch.cuda.synchronize()
elapsed = (time.perf_counter() - start) / N * 1000
print(f"\n✓ TRT 8.x FP16 평균 추론 시간: {elapsed:.1f} ms/frame")
print(f"  → 이론 fps: {1000/elapsed:.0f} fps")

# argmax 결과
pred = output_buf.argmax(dim=1).squeeze(0).byte().cpu().numpy()
print(f"✓ 출력 shape: {pred.shape}, unique values: {np.unique(pred)}")
