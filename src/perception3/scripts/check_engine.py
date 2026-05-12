#!/usr/bin/env python3
import argparse

import tensorrt as trt


def main():
    parser = argparse.ArgumentParser(description="Print TensorRT engine IO dtypes.")
    parser.add_argument(
        "engine_path",
        nargs="?",
        default="/home/team1/cmh/seame_ros/bisenet.trt",
        help="Path to TensorRT engine file",
    )
    args = parser.parse_args()

    logger = trt.Logger(trt.Logger.WARNING)
    with open(args.engine_path, "rb") as f:
        runtime = trt.Runtime(logger)
        try:
            runtime.engine_host_code_allowed = True
        except Exception:
            if hasattr(runtime, "set_engine_host_code_allowed"):
                runtime.set_engine_host_code_allowed(True)
        engine = runtime.deserialize_cuda_engine(f.read())

    if engine is None:
        raise RuntimeError(f"Failed to deserialize engine: {args.engine_path}")

    if hasattr(engine, "num_io_tensors"):
        for i in range(engine.num_io_tensors):
            name = engine.get_tensor_name(i)
            dtype = engine.get_tensor_dtype(name)
            shape = engine.get_tensor_shape(name)
            print(f"{name}: dtype={dtype} shape={shape}")
    else:
        for i in range(engine.num_bindings):
            name = engine.get_binding_name(i)
            dtype = engine.get_binding_dtype(i)
            shape = engine.get_binding_shape(i)
            print(f"{name}: dtype={dtype} shape={shape}")


if __name__ == "__main__":
    main()
