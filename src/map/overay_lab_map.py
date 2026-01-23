# overlay_graphml_on_map.py
from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib.pyplot as plt
import matplotlib.patheffects as pe


# =========================
# USER SETTINGS
# =========================
MAP_IMAGE = "lab_map.png"                 # 맵 이미지 파일
GRAPHML   = "lab_track_with_edges2.graphml"  # GraphML 파일
OUT_PNG   = "lab_overlay2.png"            # 저장할 PNG  (오타: overay -> overlay 추천)

# GraphML을 만들 때 쓴 해상도(m/px)와 동일해야 정확히 겹침
PY_A = 526.5871985157698
PY_B = 564.4350649350649
DY_M = 0.38

PX_A = 29.2847866419294
PX_B = 90.50927643784777
DX_M = 0.63

RES_Y = DY_M / abs(PY_B - PY_A)  # m/px
RES_X = DX_M / abs(PX_B - PX_A)  # m/px

# 표시 옵션
DRAW_EDGES = True
DRAW_ARROWS = True
DRAW_NODE_IDS = True
DRAW_EDGE_LABELS = False     # 필요하면 True (src->dst 라벨)

NODE_SIZE = 18               # 점 크기
EDGE_WIDTH = 1.5             # 선 두께
FONT_SIZE = 6                # 노드 id 글자 크기
ALPHA_NODE = 0.9
ALPHA_EDGE = 1.0

EDGE_COLOR = "red"
DOTTED_EDGE_COLOR = "red"    # dotted도 같은 빨강 유지(원하면 다르게)
ID_TEXT_COLOR = "white"

ARROW_STYLE = "-|>"          # "->", "-|>" 등
ARROW_SCALE = 8              # 화살표 크기(숫자 키우면 커짐)
ARROW_SHRINK_PX = 6          # 화살표가 노드에 겹치지 않게 앞뒤 여백

ID_OFFSET_PX = (3, -3)       # (dx, dy) 노드번호 위치 오프셋(픽셀)
ID_OUTLINE = True            # 글자 테두리로 가독성 ↑
ID_BBOX = False              # 박스 배경(원하면 True)


# =========================
# GraphML parser (namespace-robust)
# =========================
def parse_graphml(graphml_path: str):
    root = ET.parse(graphml_path).getroot()

    # key id 찾기: (for, attr.name) -> id
    key_for = {}
    for k in root.iter():
        if not str(k.tag).endswith("key"):
            continue
        k_for = k.attrib.get("for")
        attr_name = k.attrib.get("attr.name")
        k_id = k.attrib.get("id")
        if k_for and attr_name and k_id:
            key_for[(k_for, attr_name)] = k_id

    x_key = key_for.get(("node", "x"))
    y_key = key_for.get(("node", "y"))
    dotted_key = key_for.get(("edge", "dotted"))  # optional

    if not x_key or not y_key:
        raise RuntimeError(f"Could not find node x/y keys in GraphML. keys={key_for}")

    # nodes: id -> (x_m, y_m)
    nodes = {}
    for n in root.iter():
        if not str(n.tag).endswith("node"):
            continue
        nid = n.attrib.get("id")
        if not nid:
            continue

        x_val = None
        y_val = None
        for d in list(n):
            if not str(d.tag).endswith("data"):
                continue
            if d.attrib.get("key") == x_key and d.text is not None:
                x_val = float(d.text)
            elif d.attrib.get("key") == y_key and d.text is not None:
                y_val = float(d.text)

        if x_val is not None and y_val is not None:
            nodes[nid] = (x_val, y_val)

    # edges: (src, dst, dotted_bool)
    edges = []
    for e in root.iter():
        if not str(e.tag).endswith("edge"):
            continue
        src = e.attrib.get("source")
        dst = e.attrib.get("target")
        if not src or not dst:
            continue

        dotted = False
        if dotted_key:
            for d in list(e):
                if not str(d.tag).endswith("data"):
                    continue
                if d.attrib.get("key") == dotted_key and d.text is not None:
                    dotted = d.text.strip().lower() in ("true", "1", "yes")
                    break

        edges.append((src, dst, dotted))

    return nodes, edges


# =========================
# m -> px conversion
# GraphML: origin bottom-left
# Image:  origin top-left
# =========================
def m_to_px(x_m: float, y_m: float, H: int) -> tuple[float, float]:
    px = x_m / RES_X
    py = (H - 1) - (y_m / RES_Y)
    return px, py


def main():
    map_path = Path(MAP_IMAGE)
    graph_path = Path(GRAPHML)

    if not map_path.exists():
        raise FileNotFoundError(f"Map image not found: {map_path.resolve()}")
    if not graph_path.exists():
        raise FileNotFoundError(f"GraphML not found: {graph_path.resolve()}")

    img = plt.imread(str(map_path))
    H, W = img.shape[0], img.shape[1]

    nodes, edges = parse_graphml(str(graph_path))

    # nodes to px
    nodes_px = {nid: m_to_px(x_m, y_m, H) for nid, (x_m, y_m) in nodes.items()}

    # plot
    plt.figure(figsize=(12, 8))
    plt.imshow(img)
    ax = plt.gca()

    # edges + arrows
    if DRAW_EDGES:
        for src, dst, dotted in edges:
            if src not in nodes_px or dst not in nodes_px:
                continue
            x1, y1 = nodes_px[src]
            x2, y2 = nodes_px[dst]

            ls = "--" if dotted else "-"
            color = DOTTED_EDGE_COLOR if dotted else EDGE_COLOR

            # line
            ax.plot(
                [x1, x2], [y1, y2],
                linestyle=ls,
                linewidth=EDGE_WIDTH,
                alpha=ALPHA_EDGE,
                color=color,
                zorder=4
            )

            # arrow
            if DRAW_ARROWS:
                ax.annotate(
                    "",
                    xy=(x2, y2),
                    xytext=(x1, y1),
                    arrowprops=dict(
                        arrowstyle=ARROW_STYLE,
                        mutation_scale=ARROW_SCALE,
                        lw=EDGE_WIDTH,
                        color=color,
                        alpha=ALPHA_EDGE,
                        shrinkA=ARROW_SHRINK_PX,
                        shrinkB=ARROW_SHRINK_PX,
                    ),
                    zorder=5
                )

            # optional edge label
            if DRAW_EDGE_LABELS:
                mx, my = (x1 + x2) / 2.0, (y1 + y2) / 2.0
                ax.text(mx, my, f"{src}->{dst}", fontsize=5, color="yellow", zorder=6)

    # nodes
    xs = [nodes_px[nid][0] for nid in nodes_px]
    ys = [nodes_px[nid][1] for nid in nodes_px]
    ax.scatter(xs, ys, s=NODE_SIZE, alpha=ALPHA_NODE, zorder=6)

    # node ids
    if DRAW_NODE_IDS:
        dx, dy = ID_OFFSET_PX
        for nid, (px, py) in nodes_px.items():
            t = ax.text(
                px + dx, py + dy, nid,
                fontsize=FONT_SIZE,
                color=ID_TEXT_COLOR,
                zorder=7,
                bbox=(dict(boxstyle="round,pad=0.15", fc=(0, 0, 0, 0.4), ec="none") if ID_BBOX else None)
            )
            if ID_OUTLINE:
                t.set_path_effects([pe.Stroke(linewidth=2, foreground="black"), pe.Normal()])

    ax.set_axis_off()
    plt.tight_layout(pad=0)

    out_path = Path(OUT_PNG)
    plt.savefig(str(out_path), dpi=300, bbox_inches="tight", pad_inches=0)
    plt.close()

    print(f"[OK] Saved overlay PNG: {out_path.resolve()}")
    print(f"     RES_X={RES_X:.12f} m/px, RES_Y={RES_Y:.12f} m/px")
    print(f"     nodes={len(nodes_px)}, edges={len(edges)}")


if __name__ == "__main__":
    main()
