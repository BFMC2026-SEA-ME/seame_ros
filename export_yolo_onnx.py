#!/usr/bin/env python3
"""Ultralytics YOLO .pt → .onnx 변환 스크립트.

기본 대상: src/perception_2/model/new_obj.pt
출력: 같은 디렉토리, 같은 이름의 .onnx

Usage:
  python3 export_yolo_onnx.py
  python3 export_yolo_onnx.py --pt path/to/model.pt --imgsz 640 --opset 12
"""
import argparse
import os
import sys


def main() -> int:
    root = os.path.dirname(os.path.abspath(__file__))
    default_pt = os.path.join(root, "new_obj.pt")

    ap = argparse.ArgumentParser()
    ap.add_argument("--pt", default=default_pt, help=".pt 모델 경로")
    ap.add_argument("--imgsz", type=int, default=640, help="입력 해상도 (정사각).")
    ap.add_argument("--opset", type=int, default=12, help="ONNX opset version.")
    args = ap.parse_args()

    if not os.path.isfile(args.pt):
        print(f"[error] .pt not found: {args.pt}", file=sys.stderr)
        return 1

    try:
        from ultralytics import YOLO
    except ImportError:
        print("[error] ultralytics 미설치. `pip install ultralytics` 후 재시도.", file=sys.stderr)
        return 1

    model = YOLO(args.pt)
    # TensorRT 엔진 빌드 대상이므로 dynamic=False (정적 batch/imgsz). simplify=True.
    out_path = model.export(
        format="onnx",
        imgsz=args.imgsz,
        opset=args.opset,
        dynamic=False,
        simplify=True,
    )
    print(f"ONNX exported: {out_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
