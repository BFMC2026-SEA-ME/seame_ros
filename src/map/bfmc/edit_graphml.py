#!/usr/bin/env python3
"""
GraphML Node Editor
- bfmc_track2.png 위에 track4.graphml 노드를 표시
- 노드를 클릭+드래그하여 위치 수정
- 저장 시 track5.graphml 생성 + track5.png 시각화 자동 생성
"""

import os
import json
import xml.etree.ElementTree as ET
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import matplotlib.image as mpimg
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import tkinter as tk

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BG_IMG = os.path.join(SCRIPT_DIR, "bfmc_track2.png")
INPUT_GRAPHML = os.path.join(SCRIPT_DIR, "track5.graphml")
OUTPUT_GRAPHML = os.path.join(SCRIPT_DIR, "track5.graphml")
OUTPUT_PNG = os.path.join(SCRIPT_DIR, "track5.png")

# 월드 좌표 범위 - 배경 이미지 extent 조정용
# 방향키로 오프셋, +/-로 스케일 조정 가능
X_MIN, X_MAX = 0.0, 20.5
Y_MIN, Y_MAX = 0.0, 13.5

BG_OFFSET_STEP = 0.1   # 방향키 1회당 이동량
BG_SCALE_STEP = 0.1     # +/- 1회당 스케일 변화량

PICK_RADIUS = 0.15  # 노드 클릭 허용 반경 (월드 좌표)


def parse_graphml(path):
    """graphml 파싱 -> {node_id: (x, y)} 반환, tree 보존"""
    tree = ET.parse(path)
    root = tree.getroot()
    ns = {'g': 'http://graphml.graphdrawing.org/xmlns'}

    # key id 매핑 확인
    x_key, y_key = None, None
    for key_elem in root.findall('g:key', ns):
        if key_elem.get('attr.name') == 'x':
            x_key = key_elem.get('id')
        elif key_elem.get('attr.name') == 'y':
            y_key = key_elem.get('id')

    nodes = {}
    graph = root.find('g:graph', ns)
    for node_elem in graph.findall('g:node', ns):
        nid = node_elem.get('id')
        x_val, y_val = None, None
        for data in node_elem.findall('g:data', ns):
            if data.get('key') == x_key:
                x_val = float(data.text)
            elif data.get('key') == y_key:
                y_val = float(data.text)
        if x_val is not None and y_val is not None:
            nodes[nid] = (x_val, y_val)

    return tree, root, ns, x_key, y_key, nodes


def save_graphml(tree, root, ns, x_key, y_key, nodes, out_path):
    """수정된 노드 좌표를 graphml에 반영하여 저장"""
    graph = root.find('g:graph', ns)
    for node_elem in graph.findall('g:node', ns):
        nid = node_elem.get('id')
        if nid in nodes:
            x_val, y_val = nodes[nid]
            for data in node_elem.findall('g:data', ns):
                if data.get('key') == x_key:
                    data.text = f"{x_val:.4f}"
                elif data.get('key') == y_key:
                    data.text = f"{y_val:.4f}"

    # namespace prefix 유지
    ET.register_namespace('', 'http://graphml.graphdrawing.org/xmlns')
    ET.register_namespace('xsi', 'http://www.w3.org/2001/XMLSchema-instance')
    tree.write(out_path, xml_declaration=True, encoding='utf-8')
    print(f"Saved: {out_path}")


def save_visualization(nodes, bg_extent, out_path):
    """track5.png 시각화 저장"""
    img = mpimg.imread(BG_IMG)
    fig, ax = plt.subplots(figsize=(14, 9.4), facecolor="black")
    ax.set_facecolor("black")
    ax.imshow(img, extent=bg_extent,
              origin="upper", aspect="auto", alpha=1.0, cmap='gray')

    xs = [v[0] for v in nodes.values()]
    ys = [v[1] for v in nodes.values()]
    ids = list(nodes.keys())

    ax.scatter(xs, ys, c='lime', s=8, zorder=5)
    for i, nid in enumerate(ids):
        ax.text(xs[i] + 0.05, ys[i] + 0.05, nid,
                color='lime', fontsize=3, zorder=6)

    # 뷰 범위는 배경+노드 모두 포함
    all_x = xs + [bg_extent[0], bg_extent[1]]
    all_y = ys + [bg_extent[2], bg_extent[3]]
    ax.set_xlim(min(all_x) - 0.1, max(all_x) + 0.1)
    ax.set_ylim(min(all_y) - 0.1, max(all_y) + 0.1)
    ax.set_aspect("equal")
    ax.axis("off")
    plt.tight_layout(pad=0.2)
    plt.savefig(out_path, dpi=200, bbox_inches="tight", facecolor="black")
    plt.close(fig)
    print(f"Saved: {out_path}")


class NodeEditor:
    def __init__(self):
        self.tree, self.root, self.ns, self.x_key, self.y_key, self.nodes = \
            parse_graphml(INPUT_GRAPHML)
        # 원본 좌표 보존 (변경 안 된 노드 검증용)
        self.original_nodes = {k: v for k, v in self.nodes.items()}
        self.modified = set()

        self.dragging = None  # 현재 드래그 중인 노드 id

        # 배경 이미지 extent (조정 가능)
        self.bg_x_min = X_MIN
        self.bg_x_max = X_MAX
        self.bg_y_min = Y_MIN
        self.bg_y_max = Y_MAX

        # --- Tkinter 윈도우 ---
        self.tkroot = tk.Tk()
        self.tkroot.title("GraphML Node Editor")

        # 상단 정보 + 버튼
        top = tk.Frame(self.tkroot)
        top.pack(side=tk.TOP, fill=tk.X)
        self.info_label = tk.Label(top, text="노드 드래그=이동 | 방향키=배경이동 | +/-=배경크기 | Save로 저장",
                                   anchor="w")
        self.info_label.pack(side=tk.LEFT, padx=5)
        tk.Button(top, text="Save & Export", command=self.save).pack(side=tk.RIGHT, padx=5)
        tk.Button(top, text="Reset All", command=self.reset_all).pack(side=tk.RIGHT, padx=5)

        # 배경 extent 표시 라벨
        self.extent_label = tk.Label(top, text="", anchor="w")
        self.extent_label.pack(side=tk.LEFT, padx=10)

        # matplotlib figure
        self.fig, self.ax = plt.subplots(figsize=(14, 9.4), facecolor="black")
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.tkroot)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # 이벤트 바인딩
        self.canvas.mpl_connect('button_press_event', self.on_press)
        self.canvas.mpl_connect('motion_notify_event', self.on_motion)
        self.canvas.mpl_connect('button_release_event', self.on_release)

        # 키보드: 방향키로 배경 이동, +/-로 스케일
        self.tkroot.bind('<Left>', self.bg_left)
        self.tkroot.bind('<Right>', self.bg_right)
        self.tkroot.bind('<Up>', self.bg_up)
        self.tkroot.bind('<Down>', self.bg_down)
        self.tkroot.bind('<plus>', self.bg_grow)
        self.tkroot.bind('<equal>', self.bg_grow)      # Shift 없이 = 키
        self.tkroot.bind('<minus>', self.bg_shrink)

        self.draw()
        self.update_extent_label()
        self.tkroot.mainloop()

    def get_bg_extent(self):
        return [self.bg_x_min, self.bg_x_max, self.bg_y_min, self.bg_y_max]

    def update_extent_label(self):
        self.extent_label.config(
            text=f"BG extent: x[{self.bg_x_min:.2f}, {self.bg_x_max:.2f}] "
                 f"y[{self.bg_y_min:.2f}, {self.bg_y_max:.2f}]")

    # --- 배경 이동/스케일 ---
    def bg_left(self, event):
        self.bg_x_min -= BG_OFFSET_STEP
        self.bg_x_max -= BG_OFFSET_STEP
        self.update_extent_label(); self.draw()

    def bg_right(self, event):
        self.bg_x_min += BG_OFFSET_STEP
        self.bg_x_max += BG_OFFSET_STEP
        self.update_extent_label(); self.draw()

    def bg_up(self, event):
        self.bg_y_min -= BG_OFFSET_STEP
        self.bg_y_max -= BG_OFFSET_STEP
        self.update_extent_label(); self.draw()

    def bg_down(self, event):
        self.bg_y_min += BG_OFFSET_STEP
        self.bg_y_max += BG_OFFSET_STEP
        self.update_extent_label(); self.draw()

    def bg_grow(self, event):
        # 우측상단 방향으로 확장 (max 증가)
        self.bg_x_max += BG_SCALE_STEP
        self.bg_y_min -= BG_SCALE_STEP  # y축 반전이므로 min 감소 = 위쪽 확장
        self.update_extent_label(); self.draw()

    def bg_shrink(self, event):
        self.bg_x_max -= BG_SCALE_STEP
        self.bg_y_min += BG_SCALE_STEP
        self.update_extent_label(); self.draw()

    def draw(self):
        ax = self.ax
        ax.clear()
        ax.set_facecolor("black")

        img = mpimg.imread(BG_IMG)
        ax.imshow(img, extent=self.get_bg_extent(),
                  origin="upper", aspect="auto", alpha=1.0, cmap='gray')

        for nid, (x, y) in self.nodes.items():
            color = 'red' if nid in self.modified else 'lime'
            ax.plot(x, y, 'o', color=color, markersize=3, zorder=5)
            ax.text(x + 0.05, y + 0.05, nid, color=color, fontsize=3, zorder=6)

        # 뷰 범위: 배경+노드 모두 포함
        ext = self.get_bg_extent()
        all_x = [v[0] for v in self.nodes.values()] + [ext[0], ext[1]]
        all_y = [v[1] for v in self.nodes.values()] + [ext[2], ext[3]]
        ax.set_xlim(min(all_x) - 0.1, max(all_x) + 0.1)
        ax.set_ylim(min(all_y) - 0.1, max(all_y) + 0.1)
        ax.set_aspect("equal")
        ax.axis("off")
        self.fig.tight_layout(pad=0.2)
        self.canvas.draw()

    def find_nearest(self, mx, my):
        """마우스 좌표에서 가장 가까운 노드 찾기"""
        best_id, best_dist = None, PICK_RADIUS
        for nid, (x, y) in self.nodes.items():
            d = ((x - mx)**2 + (y - my)**2)**0.5
            if d < best_dist:
                best_dist = d
                best_id = nid
        return best_id

    def on_press(self, event):
        if event.inaxes != self.ax or event.xdata is None:
            return
        nid = self.find_nearest(event.xdata, event.ydata)
        if nid:
            self.dragging = nid
            self.info_label.config(text=f"드래그 중: 노드 {nid}")

    def on_motion(self, event):
        if self.dragging is None or event.inaxes != self.ax or event.xdata is None:
            return
        self.nodes[self.dragging] = (round(event.xdata, 4), round(event.ydata, 4))
        self.modified.add(self.dragging)
        self.draw()

    def on_release(self, event):
        if self.dragging:
            nid = self.dragging
            x, y = self.nodes[nid]
            self.info_label.config(
                text=f"노드 {nid} -> ({x:.4f}, {y:.4f})  |  수정된 노드: {len(self.modified)}개")
            self.dragging = None

    def reset_all(self):
        self.nodes = {k: v for k, v in self.original_nodes.items()}
        self.modified.clear()
        self.info_label.config(text="모든 노드 원래 위치로 복원됨.")
        self.draw()

    def save(self):
        # 수정 안 된 노드는 원본 좌표 보장
        for nid in self.nodes:
            if nid not in self.modified:
                self.nodes[nid] = self.original_nodes[nid]

        save_graphml(self.tree, self.root, self.ns,
                     self.x_key, self.y_key, self.nodes, OUTPUT_GRAPHML)
        # extent 저장
        extent = self.get_bg_extent()
        extent_path = os.path.join(SCRIPT_DIR, "track5_extent.json")
        with open(extent_path, 'w') as f:
            json.dump(extent, f)
        save_visualization(self.nodes, extent, OUTPUT_PNG)
        self.info_label.config(
            text=f"저장 완료! {OUTPUT_GRAPHML}, {OUTPUT_PNG}  (수정 노드: {len(self.modified)}개)")


if __name__ == '__main__':
    NodeEditor()
