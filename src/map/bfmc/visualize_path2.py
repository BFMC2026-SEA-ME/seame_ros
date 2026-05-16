#!/usr/bin/env python3
"""Visualize optimal_path2.csv on bfmc_track2.png background"""

import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.image as mpimg
import os

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BG_IMG    = os.path.join(SCRIPT_DIR, "bfmc_track2.png")
CSV_PATH  = os.path.join(SCRIPT_DIR, "optimal_path2.csv")
OUT_PNG   = os.path.join(SCRIPT_DIR, "optimal_path2.png")

# 이미지-월드 좌표 매핑
# 이미지 크기 2075×1387, 월드 범위 x:[0,20.5] y:[0,13.5]
X_MIN, X_MAX = 0.0, 20.5
Y_MIN, Y_MAX = 0.0, 13.5

# ── 1. CSV 파싱 ──────────────────────────────────────────────────
path_x, path_y = [], []
node_ids = []
with open(CSV_PATH) as f:
    reader = csv.DictReader(f)
    for row in reader:
        path_x.append(float(row["x"]))
        path_y.append(float(row["y"]))
        node_ids.append(int(row["node_id"]))

total_rows = len(path_x)
dist = sum(
    ((path_x[i]-path_x[i-1])**2 + (path_y[i]-path_y[i-1])**2)**0.5
    for i in range(1, total_rows)
)

start_node = node_ids[0]
end_node   = node_ids[-1]
start_x, start_y = path_x[0], path_y[0]
end_x,   end_y   = path_x[-1], path_y[-1]

# ── 2. 그리기 ────────────────────────────────────────────────────
img = mpimg.imread(BG_IMG)

fig, ax = plt.subplots(figsize=(14, 9.4), facecolor="black")
ax.set_facecolor("black")

# 배경 이미지: extent=[left, right, bottom, top] → y축 위쪽이 Y_MAX
ax.imshow(img, extent=[X_MIN, X_MAX, Y_MIN, Y_MAX],
          origin="upper", aspect="auto", cmap="gray", alpha=1.0)

# 경로
ax.plot(path_x, path_y, color="lime", linewidth=1.5, zorder=5)

# 시작점 (magenta)
ax.plot(start_x, start_y, "o", color="magenta", markersize=9, zorder=7)
ax.text(start_x + 0.15, start_y, f"start (node {start_node})",
        color="magenta", fontsize=6, va="center", zorder=8)

# 종점 (yellow)
ax.plot(end_x, end_y, "o", color="yellow", markersize=9, zorder=7)
ax.text(end_x + 0.15, end_y, f"end (node {end_node})",
        color="yellow", fontsize=6, va="center", zorder=8)

# 정보 텍스트
title = (f"optimal_path2.csv  |  started {start_node}, stopped {end_node}  "
         f"|  rows {total_rows}  |  ~{dist:.2f} m")
ax.text(0.01, 0.99, title, transform=ax.transAxes,
        color="white", fontsize=7, va="top", family="monospace",
        bbox=dict(facecolor="black", edgecolor="white", linewidth=0.5, pad=3))

ax.set_xlim(X_MIN, X_MAX)
ax.set_ylim(Y_MIN, Y_MAX)
ax.set_aspect("equal")
ax.axis("off")
plt.tight_layout(pad=0.2)
plt.savefig(OUT_PNG, dpi=200, bbox_inches="tight", facecolor="black")
print(f"Saved: {OUT_PNG}")
