#!/usr/bin/env python3
"""track5.graphml을 bfmc_track2.png 위에 시각화 (엣지 화살표 포함)
   --tune 옵션으로 extent 조정 GUI 사용 가능"""

import os
import sys
import xml.etree.ElementTree as ET
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.image as mpimg

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BG_IMG = os.path.join(SCRIPT_DIR, "bfmc_track2.png")
GRAPHML = os.path.join(SCRIPT_DIR, "track5.graphml")
OUT_PNG = os.path.join(SCRIPT_DIR, "track5.png")

X_MIN, X_MAX = 0.0, 20.5
Y_MIN, Y_MAX = 0.0, 13.5


def parse_graphml(path):
    tree = ET.parse(path)
    root = tree.getroot()
    ns = {'g': 'http://graphml.graphdrawing.org/xmlns'}

    x_key, y_key, dot_key = None, None, None
    for k in root.findall('g:key', ns):
        name = k.get('attr.name')
        if name == 'x':
            x_key = k.get('id')
        elif name == 'y':
            y_key = k.get('id')
        elif name == 'dotted':
            dot_key = k.get('id')

    graph = root.find('g:graph', ns)

    nodes = {}
    for node in graph.findall('g:node', ns):
        nid = node.get('id')
        x, y = None, None
        for d in node.findall('g:data', ns):
            if d.get('key') == x_key:
                x = float(d.text)
            elif d.get('key') == y_key:
                y = float(d.text)
        if x is not None and y is not None:
            nodes[nid] = (x, y)

    edges = []
    for edge in graph.findall('g:edge', ns):
        src = edge.get('source')
        tgt = edge.get('target')
        dotted = False
        for d in edge.findall('g:data', ns):
            if d.get('key') == dot_key:
                dotted = d.text.strip().lower() == 'true'
        edges.append((src, tgt, dotted))

    return nodes, edges


def render(ax, img, nodes, edges, extent):
    ax.clear()
    ax.set_facecolor("black")
    ax.imshow(img, extent=extent, origin="upper", aspect="auto",
              cmap="gray", alpha=1.0)

    # 엣지 화살표
    for src, tgt, dotted in edges:
        if src not in nodes or tgt not in nodes:
            continue
        x0, y0 = nodes[src]
        x1, y1 = nodes[tgt]
        dx, dy = x1 - x0, y1 - y0
        ls = ':' if dotted else '-'
        ax.annotate("",
                     xy=(x1, y1), xytext=(x0, y0),
                     arrowprops=dict(arrowstyle='-|>',
                                     color='cyan', lw=0.4,
                                     linestyle=ls,
                                     shrinkA=2, shrinkB=2,
                                     mutation_scale=5),
                     zorder=4)

    # 노드
    xs = [v[0] for v in nodes.values()]
    ys = [v[1] for v in nodes.values()]
    ids = list(nodes.keys())
    ax.scatter(xs, ys, c='lime', s=6, zorder=5, edgecolors='none')
    for i, nid in enumerate(ids):
        ax.text(xs[i] + 0.05, ys[i] + 0.05, nid,
                color='lime', fontsize=2.5, zorder=6)

    ax.set_xlim(extent[0], extent[1])
    ax.set_ylim(extent[2], extent[3])
    ax.set_aspect("equal")
    ax.axis("off")


def save_png(nodes, edges, extent):
    matplotlib.use('Agg')
    img = mpimg.imread(BG_IMG)
    fig, ax = plt.subplots(figsize=(14, 9.4), facecolor="black")
    render(ax, img, nodes, edges, extent)
    plt.tight_layout(pad=0.2)
    plt.savefig(OUT_PNG, dpi=400, bbox_inches="tight", facecolor="black")
    plt.close(fig)
    print(f"Saved: {OUT_PNG}")


def tune(nodes, edges):
    """방향키/+/-로 배경 extent 실시간 조정 GUI"""
    matplotlib.use('TkAgg')
    img = mpimg.imread(BG_IMG)
    extent = [X_MIN, X_MAX, Y_MIN, Y_MAX]
    step = [0.05]

    fig, ax = plt.subplots(figsize=(14, 9.4), facecolor="black")
    render(ax, img, nodes, edges, extent)
    fig.tight_layout(pad=0.2)

    title = fig.text(0.5, 0.01,
                     f"extent={[f'{v:.2f}' for v in extent]}  step={step[0]}",
                     color='white', fontsize=9, ha='center', family='monospace')

    def update():
        render(ax, img, nodes, edges, extent)
        title.set_text(
            f"extent=[{extent[0]:.2f}, {extent[1]:.2f}, {extent[2]:.2f}, {extent[3]:.2f}]  "
            f"step={step[0]}")
        fig.canvas.draw_idle()

    def on_key(event):
        if event.key == 'left':
            extent[0] -= step[0]; extent[1] -= step[0]
        elif event.key == 'right':
            extent[0] += step[0]; extent[1] += step[0]
        elif event.key == 'up':
            extent[2] -= step[0]; extent[3] -= step[0]
        elif event.key == 'down':
            extent[2] += step[0]; extent[3] += step[0]
        elif event.key in ('+', '='):
            extent[1] += step[0]; extent[2] -= step[0]
        elif event.key == '-':
            extent[1] -= step[0]; extent[2] += step[0]
        elif event.key == 'pageup':
            step[0] = min(step[0] * 2, 1.0)
        elif event.key == 'pagedown':
            step[0] = max(step[0] / 2, 0.01)
        elif event.key == 'enter':
            print(f"\nFinal extent: {extent}")
            save_png(nodes, edges, extent)
            plt.close(fig)
            return
        elif event.key == 'escape':
            plt.close(fig)
            return
        update()

    fig.canvas.mpl_connect('key_press_event', on_key)
    plt.show()


def main():
    nodes, edges = parse_graphml(GRAPHML)

    if '--tune' in sys.argv:
        tune(nodes, edges)
    else:
        matplotlib.use('Agg')
        save_png(nodes, edges, [X_MIN, X_MAX, Y_MIN, Y_MAX])


if __name__ == '__main__':
    main()
