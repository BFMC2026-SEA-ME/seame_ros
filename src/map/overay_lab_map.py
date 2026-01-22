# overlay_graphml_on_map.py
from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib.pyplot as plt


# =========================
# USER SETTINGS
# =========================
MAP_IMAGE = "lab_map.png"          # 맵 이미지 파일
GRAPHML   = "lab_track.graphml"  # 네 GraphML 파일
OUT_PNG   = "lab_overay.png"  # 저장할 PNG

# GraphML을 만들 때 쓴 해상도(m/px)와 동일하게 넣어야 정확히 겹침
# (너가 이전에 사용한 캘리브레이션 값 그대로)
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
DRAW_NODE_IDS = True
NODE_SIZE = 18       # 점 크기
EDGE_WIDTH = 1.0     # 선 두께
FONT_SIZE = 6        # 노드 id 글자 크기
ALPHA_NODE = 0.9
ALPHA_EDGE = 0.7


# =========================
# GraphML parser (robust)
# =========================
def parse_graphml(graphml_path: str):
    ns = {"g": "http://graphml.graphdrawing.org/xmlns"}
    root = ET.parse(graphml_path).getroot()

    # key id 찾기 (BFMC 스타일 d0/d1/d2.. 또는 x/y.. 모두 대응)
    key_for = {}  # (for, attr.name) -> id
    for k in root.findall("g:key", ns):
        k_for = k.attrib.get("for")
        attr_name = k.attrib.get("attr.name")
        k_id = k.attrib.get("id")
        if k_for and attr_name and k_id:
            key_for[(k_for, attr_name)] = k_id

    x_key = key_for.get(("node", "x"))
    y_key = key_for.get(("node", "y"))
    dotted_key = key_for.get(("edge", "dotted"))  # optional
    length_key = key_for.get(("edge", "length"))  # optional

    if not x_key or not y_key:
        raise RuntimeError(f"Could not find node x/y keys in GraphML. keys={key_for}")

    # nodes
    nodes = {}  # id -> (x_m, y_m)
    for n in root.findall(".//g:node", ns):
        nid = n.attrib["id"]
        x_el = n.find(f"g:data[@key='{x_key}']", ns)
        y_el = n.find(f"g:data[@key='{y_key}']", ns)
        if x_el is None or y_el is None:
            continue
        nodes[nid] = (float(x_el.text), float(y_el.text))

    # edges
    edges = []  # (src, dst, dotted_bool)
    for e in root.findall(".//g:edge", ns):
        src = e.attrib["source"]
        dst = e.attrib["target"]

        dotted = False
        if dotted_key:
            d_el = e.find(f"g:data[@key='{dotted_key}']", ns)
            if d_el is not None and d_el.text is not None:
                dotted = d_el.text.strip().lower() in ("true", "1", "yes")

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
    nodes_px = {}
    for nid, (x_m, y_m) in nodes.items():
        nodes_px[nid] = m_to_px(x_m, y_m, H)

    # plot
    plt.figure(figsize=(12, 8))
    plt.imshow(img)
    ax = plt.gca()

    # edges
    if DRAW_EDGES:
        for src, dst, dotted in edges:
            if src not in nodes_px or dst not in nodes_px:
                continue
            x1, y1 = nodes_px[src]
            x2, y2 = nodes_px[dst]

            # dashed if dotted=True (점선 구간 표시)
            ls = "--" if dotted else "-"
            ax.plot([x1, x2], [y1, y2], linestyle=ls, linewidth=EDGE_WIDTH, alpha=ALPHA_EDGE)

            # 화살표(원하면 켜도 되는데 너무 많으면 지저분할 수 있음)
            # ax.annotate("", xy=(x2, y2), xytext=(x1, y1),
            #             arrowprops=dict(arrowstyle="->", lw=EDGE_WIDTH, alpha=ALPHA_EDGE))

    # nodes
    xs = [nodes_px[nid][0] for nid in nodes_px]
    ys = [nodes_px[nid][1] for nid in nodes_px]
    ax.scatter(xs, ys, s=NODE_SIZE, alpha=ALPHA_NODE)

    # node ids
    if DRAW_NODE_IDS:
        for nid, (px, py) in nodes_px.items():
            ax.text(px + 2, py - 2, nid, fontsize=FONT_SIZE)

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
