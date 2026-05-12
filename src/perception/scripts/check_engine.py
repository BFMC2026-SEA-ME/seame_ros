#!/usr/bin/env python3
import argparse
import os
import site
import subprocess
import sys


def remove_user_site() -> None:
    try:
        user_site = site.getusersitepackages()
    except Exception:
        return
    if isinstance(user_site, str):
        user_sites = {user_site}
    else:
        user_sites = set(user_site)
    sys.path[:] = [path for path in sys.path if path not in user_sites]


def standard_tensorrt_importable() -> bool:
    try:
        env = os.environ.copy()
        env["PYTHONNOUSERSITE"] = "1"
        result = subprocess.run(
            [sys.executable, "-c", "import tensorrt"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            env=env,
            timeout=5.0,
            check=False,
        )
    except Exception:
        return False
    return result.returncode == 0


def import_tensorrt(module: str):
    remove_user_site()
    module = module.strip().lower()
    if module in ("lean", "tensorrt_lean"):
        import tensorrt_lean as trt
        return trt, "tensorrt_lean"
    if module in ("standard", "tensorrt"):
        if not standard_tensorrt_importable():
            raise RuntimeError("standard TensorRT import failed in a subprocess")
        import tensorrt as trt
        return trt, "tensorrt"
    if standard_tensorrt_importable():
        import tensorrt as trt
        return trt, "tensorrt"
    import tensorrt_lean as trt
    return trt, "tensorrt_lean"


def main():
    parser = argparse.ArgumentParser(description="Print TensorRT engine IO dtypes.")
    parser.add_argument(
        "engine_path",
        nargs="?",
        default="/home/team1/cmh/seame_ros/bisenet.trt",
        help="Path to TensorRT engine file",
    )
    parser.add_argument(
        "--module",
        default="auto",
        choices=("auto", "standard", "lean", "tensorrt", "tensorrt_lean"),
        help="TensorRT Python module to use",
    )
    args = parser.parse_args()

    trt, module_name = import_tensorrt(args.module)
    print(f"module: {module_name}")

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
