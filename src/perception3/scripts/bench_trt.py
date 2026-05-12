#!/usr/bin/env python3
import argparse
import os
import sys
import time

import numpy as np


def main():
    parser = argparse.ArgumentParser(description="Benchmark perception3 TensorRT inference.")
    parser.add_argument(
        "engine_path",
        nargs="?",
        default="/home/team1/cmh/seame_ros/bisenet.trt",
        help="Path to TensorRT engine file",
    )
    parser.add_argument("--height", type=int, default=352)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--iters", type=int, default=30)
    args = parser.parse_args()

    repo_module_dir = "/home/team1/cmh/seame_ros/src/perception3/perception3"
    local_module_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "perception3"))
    for path in (repo_module_dir, local_module_dir):
        if path not in sys.path:
            sys.path.insert(0, path)

    from bisenet_trt_lane_node import TRTEngine

    engine = TRTEngine(args.engine_path)
    dummy = np.random.rand(1, 3, args.height, args.width).astype(np.float32)

    for _ in range(args.warmup):
        engine.infer(dummy)

    start = time.perf_counter()
    for _ in range(args.iters):
        engine.infer(dummy)
    elapsed = time.perf_counter() - start

    print(f"TRT 추론 평균: {elapsed / args.iters * 1000:.1f} ms/frame")


if __name__ == "__main__":
    main()
