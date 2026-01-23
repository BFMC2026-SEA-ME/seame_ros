# generate_edges_from_map.py
from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import matplotlib.pyplot as plt


# =========================
# INPUTS
# =========================
MAP_IMAGE = "lab_map.png"              # 맵 PNG
IN_GRAPHML = "lab_track.graphml"     # 노드만 있는 graphml
OUT_GRAPHML = "lab_track_with_edges.graphml"

# =========================
# Calibration (same as you used)
# =========================
PY_A = 526.5871985157698
PY_B = 564.4350649350649
DY_M = 0.38

PX_A = 29.2847866419294
PX_B = 90.50927643784777
DX_M = 0.63

RES_Y = DY_M / abs(PY_B - PY_A)  # m/px
RES_X = DX_M / abs(PX_B - PX_A)  # m/px


# =========================
# Edge generation params
# =========================
K_NEIGHBORS = 10          # 각 노드에서 가까운 후보 몇 개 볼지
MAX_EDGE_M = 0.55         # 이 거리보다 긴 연결은 후보에서 제외 (노드 간격이 ~0.25~0.3m라면 0.5~0.6 추천)
MAX_OUT_DEG = 3           # 각 노드에서 최종 채택할 outgoing edge 수
SAMPLE_STEP_PX = 1.0      # 직선 샘플링 간격(픽셀)
WALL_THRESH = 200         # 흰 벽 판단 threshold (0~255)
WALL_PAD = 1              # 벽 두껍게 보는 정도(1이면 3x3 윈도우 검사)


# =========================
# Helpers
# =========================
def m_to_px(x_m: float, y_m: float, H: int) -> tuple[float, float]:
    """GraphML meters (origin bottom-left) -> image pixels (origin top-left)."""
    px = x_m / RES_X
    py = (H - 1) - (y_m / RES_Y)
    return px, py

def dist_m(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])

def parse_graphml_nodes(graphml_path: str):
    """Return: root, namespace, key ids, nodes dict(id->(x,y)), and original graph element."""
    ns = {"g": "http://graphml.graphdrawing.org/xmlns"}
    tree = ET.parse(graphml_path)
    root = tree.getroot()

    key_for = {}
    for k in root.findall("g:key", ns):
        k_for = k.attrib.get("for")
        attr_name = k.attrib.get("attr.name")
        k_id = k.attrib.get("id")
        if k_for and attr_name and k_id:
            key_for[(k_for, attr_name)] = k_id

    # BFMC: d0=x, d1=y, d2=dotted, d3=length
    x_key = key_for.get(("node", "x"))
    y_key = key_for.get(("node", "y"))
    dotted_key = key_for.get(("edge", "dotted")) or "d2"
    length_key = key_for.get(("edge", "length")) or "d3"

    if not x_key or not y_key:
        raise RuntimeError(f"Cannot find x/y keys in graphml: {key_for}")

    graph_el = root.find("g:graph", ns)
    if graph_el is None:
        raise RuntimeError("No <graph> element found")

    nodes = {}
    for n in root.findall(".//g:node", ns):
        nid = n.attrib["id"]
        x_el = n.find(f"g:data[@key='{x_key}']", ns)
        y_el = n.find(f"g:data[@key='{y_key}']", ns)
        if x_el is None or y_el is None:
            continue
        nodes[nid] = (float(x_el.text), float(y_el.text))

    return tree, root, ns, graph_el, x_key, y_key, dotted_key, length_key, nodes

def build_wall_mask(img: np.ndarray) -> np.ndarray:
    """Return boolean mask of wall pixels (white lines)."""
    if img.ndim == 3:
        # RGB/RGBA -> grayscale
        rgb = img[..., :3]
        gray = (0.299 * rgb[..., 0] + 0.587 * rgb[..., 1] + 0.114 * rgb[..., 2])
        # if float [0,1], scale to [0,255]
        if gray.max() <= 1.0:
            gray = gray * 255.0
    else:
        gray = img.astype(np.float32)
        if gray.max() <= 1.0:
            gray = gray * 255.0
    return gray >= WALL_THRESH

def hits_wall_along_segment(p1: tuple[float, float], p2: tuple[float, float], wall: np.ndarray) -> bool:
    """Sample segment p1->p2 and return True if any sample touches wall pixels."""
    H, W = wall.shape
    x1, y1 = p1
    x2, y2 = p2
    length = math.hypot(x2 - x1, y2 - y1)
    if length < 1e-6:
        return False

    steps = max(2, int(length / SAMPLE_STEP_PX) + 1)
    xs = np.linspace(x1, x2, steps)
    ys = np.linspace(y1, y2, steps)

    pad = WALL_PAD
    for x, y in zip(xs, ys):
        ix = int(round(x))
        iy = int(round(y))
        if ix < 0 or ix >= W or iy < 0 or iy >= H:
            # 이미지 밖으로 나가면 벽을 넘어간 것으로 취급
            return True

        # 3x3(또는 더 큰) 윈도우로 벽 체크(벽을 두껍게 봄)
        x0 = max(0, ix - pad)
        x1w = min(W, ix + pad + 1)
        y0 = max(0, iy - pad)
        y1w = min(H, iy + pad + 1)
        if wall[y0:y1w, x0:x1w].any():
            return True

    return False


def main():
    map_path = Path(MAP_IMAGE)
    in_path = Path(IN_GRAPHML)
    out_path = Path(OUT_GRAPHML)

    if not map_path.exists():
        raise FileNotFoundError(map_path)
    if not in_path.exists():
        raise FileNotFoundError(in_path)

    img = plt.imread(str(map_path))
    H, W = img.shape[0], img.shape[1]
    wall = build_wall_mask(img)

    tree, root, ns, graph_el, x_key, y_key, dotted_key, length_key, nodes_m = parse_graphml_nodes(str(in_path))

    # 노드 픽셀 좌표로 변환
    node_ids = sorted(nodes_m.keys(), key=lambda s: int(s))
    nodes_px = {nid: m_to_px(nodes_m[nid][0], nodes_m[nid][1], H) for nid in node_ids}

    # 기존 edge 제거(혹시 있으면)
    for e in list(graph_el.findall("g:edge", ns)):
        graph_el.remove(e)

    # 후보 생성: 각 노드에서 K_NEIGHBORS 가장 가까운 노드 찾기 (브루트포스, N~몇백이면 충분)
    # 최종 edge는 MAX_OUT_DEG개만 채택
    added = set()  # (src, dst)
    for src in node_ids:
        src_m = nodes_m[src]
        # 거리순 후보
        cand = []
        for dst in node_ids:
            if dst == src:
                continue
            d = dist_m(src_m, nodes_m[dst])
            if d <= MAX_EDGE_M:
                cand.append((d, dst))
        cand.sort(key=lambda x: x[0])
        cand = cand[:K_NEIGHBORS]

        chosen = 0
        for d, dst in cand:
            # 벽 통과 검사(픽셀 직선이 흰 선 밟으면 reject)
            p1 = nodes_px[src]
            p2 = nodes_px[dst]
            if hits_wall_along_segment(p1, p2, wall):
                continue

            # 통과하면 edge 추가 (양방향)
            if (src, dst) not in added:
                e = ET.SubElement(graph_el, "edge", attrib={"source": src, "target": dst})
                ET.SubElement(e, "data", attrib={"key": dotted_key}).text = "false"
                ET.SubElement(e, "data", attrib={"key": length_key}).text = f"{d:.4f}"
                added.add((src, dst))

            if (dst, src) not in added:
                e2 = ET.SubElement(graph_el, "edge", attrib={"source": dst, "target": src})
                ET.SubElement(e2, "data", attrib={"key": dotted_key}).text = "false"
                ET.SubElement(e2, "data", attrib={"key": length_key}).text = f"{d:.4f}"
                added.add((dst, src))

            chosen += 1
            if chosen >= MAX_OUT_DEG:
                break

    # pretty write
    if hasattr(ET, "indent"):
        ET.indent(tree, space="  ", level=0)
        tree.write(str(out_path), encoding="utf-8", xml_declaration=True)
    else:
        from xml.dom import minidom
        raw = ET.tostring(root, encoding="utf-8")
        pretty = minidom.parseString(raw).toprettyxml(indent="  ", encoding="utf-8")
        out_path.write_bytes(pretty)

    print(f"[OK] wrote: {out_path.resolve()}")
    print(f"     nodes: {len(node_ids)}")
    print(f"     edges: {len(added)} (directed, includes both directions)")
    print(f"     RES_X={RES_X:.6f} m/px, RES_Y={RES_Y:.6f} m/px")


if __name__ == "__main__":
    main()
