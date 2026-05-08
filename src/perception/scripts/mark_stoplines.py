#!/usr/bin/env python3
"""
정지선 위치 마킹 스크립트.

사용법:
  python3 mark_stoplines.py [--map MAP_PATH] [--res RESOLUTION] [--out OUTPUT_YAML]

마우스 조작:
  - 클릭+드래그: 정지선 영역 사각형 그리기
  - z: 마지막 사각형 취소
  - s: 저장 (YAML + 마스크 PNG)
  - q / ESC: 종료 (저장 없이)

출력:
  - stoplines.yaml: 정지선 위치 목록 (픽셀 + 미터 단위)
  - stopline_mask.png: 정지선 마스크 이미지 (PF에서 사용)
"""

import argparse
import os
import sys
import cv2
import numpy as np
import yaml

# ── 인자 파싱 ────────────────────────────────────────────────────────────────
parser = argparse.ArgumentParser(description='정지선 위치 마킹 도구')
parser.add_argument('--map', default=os.path.join(
    os.path.dirname(__file__), '../../map/bfmc/bfmc_track.pgm'),
    help='입력 맵 파일 경로 (.pgm)')
parser.add_argument('--res', type=float, default=0.00995,
    help='맵 해상도 [m/px] (기본: 0.00995)')
parser.add_argument('--out', default=None,
    help='출력 YAML 경로 (기본: 맵과 같은 디렉토리에 stoplines.yaml)')
args = parser.parse_args()

map_path = os.path.abspath(args.map)
res = args.res
out_dir = os.path.dirname(map_path)
yaml_out = args.out or os.path.join(out_dir, 'stoplines.yaml')
mask_out = os.path.join(out_dir, 'stopline_mask.png')

# ── 맵 로드 ──────────────────────────────────────────────────────────────────
img_gray = cv2.imread(map_path, cv2.IMREAD_GRAYSCALE)
if img_gray is None:
    print(f"[ERROR] 맵 파일을 열 수 없습니다: {map_path}")
    sys.exit(1)

H, W = img_gray.shape
print(f"맵 크기: {W}x{H}px  ({W*res:.2f}x{H*res:.2f}m)  해상도: {res}m/px")

# 화면에 맞게 축소 (최대 1400px)
MAX_DISP = 1400
scale = min(MAX_DISP / W, MAX_DISP / H, 1.0)
disp_w = int(W * scale)
disp_h = int(H * scale)

img_disp_base = cv2.cvtColor(
    cv2.resize(img_gray, (disp_w, disp_h), interpolation=cv2.INTER_AREA),
    cv2.COLOR_GRAY2BGR)

# ── 상태 ────────────────────────────────────────────────────────────────────
rects = []          # 확정된 사각형 목록 [(x1,y1,x2,y2) in 원본 픽셀 좌표]
drawing = False
pt_start = (-1, -1)
pt_cur   = (-1, -1)

# ── 헬퍼 ────────────────────────────────────────────────────────────────────
def disp_to_orig(px, py):
    return int(px / scale), int(py / scale)

def orig_to_disp(px, py):
    return int(px * scale), int(py * scale)

def draw_frame(tmp_rect=None):
    canvas = img_disp_base.copy()
    # 확정 사각형
    for i, (x1, y1, x2, y2) in enumerate(rects):
        dx1, dy1 = orig_to_disp(x1, y1)
        dx2, dy2 = orig_to_disp(x2, y2)
        cv2.rectangle(canvas, (dx1, dy1), (dx2, dy2), (0, 200, 0), 2)
        cv2.putText(canvas, str(i+1), (dx1+2, dy1+14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
    # 드래그 중인 사각형
    if tmp_rect:
        cv2.rectangle(canvas, tmp_rect[0], tmp_rect[1], (0, 100, 255), 1)
    # 안내 텍스트
    help_lines = [
        "드래그: 정지선 영역 지정",
        f"z: 마지막 취소  s: 저장  q/ESC: 종료",
        f"등록된 정지선: {len(rects)}개",
    ]
    for i, txt in enumerate(help_lines):
        cv2.putText(canvas, txt, (8, 18 + i*18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (200, 200, 50), 1)
    return canvas

def on_mouse(event, x, y, flags, param):
    global drawing, pt_start, pt_cur
    if event == cv2.EVENT_LBUTTONDOWN:
        drawing = True
        pt_start = (x, y)
        pt_cur   = (x, y)
    elif event == cv2.EVENT_MOUSEMOVE and drawing:
        pt_cur = (x, y)
    elif event == cv2.EVENT_LBUTTONUP and drawing:
        drawing = False
        ox1, oy1 = disp_to_orig(*pt_start)
        ox2, oy2 = disp_to_orig(x, y)
        # 정규화
        ox1, ox2 = sorted([ox1, ox2])
        oy1, oy2 = sorted([oy1, oy2])
        if ox2 - ox1 > 2 and oy2 - oy1 > 2:
            rects.append((ox1, oy1, ox2, oy2))
            w_m = (ox2 - ox1) * res
            h_m = (oy2 - oy1) * res
            print(f"  [{len(rects):2d}] px=({ox1},{oy1})-({ox2},{oy2})  "
                  f"m=({ox1*res:.3f},{oy1*res:.3f})-({ox2*res:.3f},{oy2*res:.3f})  "
                  f"크기={w_m:.3f}x{h_m:.3f}m")
        pt_start = (-1, -1)

# ── 메인 루프 ────────────────────────────────────────────────────────────────
WIN = 'Stop Line Marker  (드래그=지정 / z=취소 / s=저장 / q=종료)'
cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
cv2.resizeWindow(WIN, disp_w, disp_h)
cv2.setMouseCallback(WIN, on_mouse)

print("\n조작 방법:")
print("  마우스 클릭+드래그 → 정지선 영역 사각형 그리기")
print("  z → 마지막 사각형 취소")
print("  s → 저장 (YAML + 마스크 PNG)")
print("  q / ESC → 종료\n")

while True:
    tmp = None
    if drawing and pt_start[0] >= 0:
        tmp = (pt_start, pt_cur)
    cv2.imshow(WIN, draw_frame(tmp))

    key = cv2.waitKey(16) & 0xFF
    if key in (ord('q'), 27):   # q or ESC
        print("종료 (저장 안 함)")
        break
    elif key == ord('z') and rects:
        removed = rects.pop()
        print(f"  취소: rect {removed}")
    elif key == ord('s'):
        if not rects:
            print("[WARN] 등록된 정지선 없음. 먼저 영역을 지정하세요.")
            continue

        # ── YAML 저장 ──────────────────────────────────────────────
        entries = []
        for i, (x1, y1, x2, y2) in enumerate(rects):
            entries.append({
                'id': i + 1,
                'px': {'x1': int(x1), 'y1': int(y1),
                       'x2': int(x2), 'y2': int(y2)},
                'm':  {'x1': round(x1 * res, 4), 'y1': round(y1 * res, 4),
                       'x2': round(x2 * res, 4), 'y2': round(y2 * res, 4)},
            })

        data = {
            'map_file': os.path.basename(map_path),
            'resolution_m_per_px': res,
            'stoplines': entries,
        }
        with open(yaml_out, 'w') as f:
            yaml.dump(data, f, default_flow_style=False, allow_unicode=True)
        print(f"YAML 저장: {yaml_out}")

        # ── 마스크 PNG 저장 ────────────────────────────────────────
        mask = np.zeros((H, W), dtype=np.uint8)
        for x1, y1, x2, y2 in rects:
            mask[y1:y2, x1:x2] = 255
        cv2.imwrite(mask_out, mask)
        print(f"마스크 저장: {mask_out}")
        print(f"총 {len(rects)}개 정지선 저장 완료.")
        break

cv2.destroyAllWindows()
