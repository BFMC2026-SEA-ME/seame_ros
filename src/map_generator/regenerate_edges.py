# generate_edges_from_map.py
from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET


# =========================
# INPUTS
# =========================
IN_GRAPHML = "lab_track_with_edges.graphml"
OUT_GRAPHML = "lab_track_with_edges2.graphml"

# =========================
# BASE EDGE RULES (i -> i+1)
# =========================
EDGE_RANGES = [
    (1, 12),   # 1->2->...->12
    (14, 29),  # 14->...->29
    (31, 73),  # 31->...->73
    (75, 80),  # 75->...->80
]

# =========================
# EXTRA EDGES (explicit)
# =========================
# 기존 요청 + 추가 요청 반영
EXTRA_EDGES = [
    # 기존
    (12, 13),
    (13, 14),
    (29, 30),
    (30, 31),
    (73, 74),
    (74, 75),
    (80, 5),

    # 새로 추가: 74 -> 135
    (74, 135),
    (13, 143),
    (30, 155),
    (81, 74),
    (74, 129),
    (103, 30),
    (30, 102),
    (92, 13),
    (13, 91),
    (161, 166),
    (166, 134),
    (166, 162),
    (162, 168),
    (139, 168),
    (168, 142),
    (168, 163),
    (163, 169),
    (169, 164),
    (145, 169),
    (169, 146),
    (164, 167),
    (167, 165),
    (151, 167),
    (167, 158),
    (165, 166),
    (140,13),
    (150,30),
    (130,74),
    (115,159),
    (156,115),
]

# =========================
# EXTRA RANGES (directed sequential)
# =========================
# (start, end, step)
# - step=+1 : start->...->end
# - step=-1 : start->...->end (descending)
EXTRA_RANGES = [
    # 135~139까지 증가
    (135, 139, +1),

    # 142부터 140까지 감소
    (142, 140, -1),

    # 91부터 81까지 감소
    (91, 81, -1),

    (143, 145, +1),
    (102, 92, -1),
    (129, 103, -1),
    (134, 130, -1),
    (155, 151, -1),
    (146, 150, +1),
    (159, 161, +1),
    (158, 156, -1),
]


# =========================
# Helpers
# =========================
def dist_m(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def parse_graphml_nodes(graphml_path: str):
    ns = {"g": "http://graphml.graphdrawing.org/xmlns"}
    ns_uri = ns["g"]

    tree = ET.parse(graphml_path)
    root = tree.getroot()

    key_for = {}
    for k in root.findall("g:key", ns):
        k_for = k.attrib.get("for")
        attr_name = k.attrib.get("attr.name")
        k_id = k.attrib.get("id")
        if k_for and attr_name and k_id:
            key_for[(k_for, attr_name)] = k_id

    x_key = key_for.get(("node", "x"))
    y_key = key_for.get(("node", "y"))
    dotted_key = key_for.get(("edge", "dotted")) or "d2"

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
        if x_el is None or y_el is None or x_el.text is None or y_el.text is None:
            continue
        nodes[nid] = (float(x_el.text), float(y_el.text))

    return tree, root, ns, ns_uri, graph_el, dotted_key, nodes


def is_edge_element(tag: str) -> bool:
    return tag == "edge" or tag.endswith("}edge")


def _bool_text(v: bool) -> str:
    # 예시 포맷: "True"/"False" (대문자)
    return "True" if v else "False"


def add_edge(
    graph_el,
    ns_uri: str,
    nodes_m,
    dotted_key: str,
    src_i: int,
    dst_i: int,
    added_set: set[tuple[str, str]],
) -> tuple[bool, bool]:
    """
    Add a directed edge src->dst if possible.
    Returns: (added_ok, missing_node)
    """
    src = str(src_i)
    dst = str(dst_i)

    if src not in nodes_m or dst not in nodes_m:
        return (False, True)
    if (src, dst) in added_set:
        return (False, False)

    # (형식 변경) 예시처럼 edge/data는 GraphML namespace로 생성
    e = ET.SubElement(graph_el, f"{{{ns_uri}}}edge", attrib={"source": src, "target": dst})
    d = ET.SubElement(e, f"{{{ns_uri}}}data", attrib={"key": dotted_key})

    # (형식 변경) 예시처럼 "False" / "True" 로
    d.text = _bool_text(False)

    # (형식 변경) length 필드(d3 등) 출력하지 않음
    added_set.add((src, dst))
    return (True, False)


def add_range_edges(
    graph_el,
    ns_uri: str,
    nodes_m,
    dotted_key: str,
    start: int,
    end: int,
    step: int,
    added_set: set[tuple[str, str]],
) -> tuple[int, int]:
    """
    Add sequential edges along a range.
    Example:
      (start=91, end=81, step=-1) => 91->90->...->81
      (start=135, end=139, step=+1) => 135->136->...->139
    Returns: (added_count, missing_count)
    """
    if step == 0:
        raise ValueError("step cannot be 0")

    added = 0
    missing = 0

    cur = start
    while cur != end:
        nxt = cur + step
        ok, miss = add_edge(graph_el, ns_uri, nodes_m, dotted_key, cur, nxt, added_set)
        if ok:
            added += 1
        elif miss:
            missing += 1
        cur = nxt

    return added, missing


def main():
    in_path = Path(IN_GRAPHML)
    out_path = Path(OUT_GRAPHML)

    if not in_path.exists():
        raise FileNotFoundError(in_path)

    tree, root, ns, ns_uri, graph_el, dotted_key, nodes_m = parse_graphml_nodes(str(in_path))

    # 1) Remove all existing edges
    for child in list(graph_el):
        if is_edge_element(child.tag):
            graph_el.remove(child)

    # 2) Rebuild edges
    added_set: set[tuple[str, str]] = set()
    added = 0
    skipped_missing = 0

    # Base edges: i -> i+1 in each range
    for start, end in EDGE_RANGES:
        a, m = add_range_edges(graph_el, ns_uri, nodes_m, dotted_key, start, end, +1, added_set)
        added += a
        skipped_missing += m

    # Extra edges: explicit connections
    for src_i, dst_i in EXTRA_EDGES:
        ok, miss = add_edge(graph_el, ns_uri, nodes_m, dotted_key, src_i, dst_i, added_set)
        if ok:
            added += 1
        elif miss:
            skipped_missing += 1

    # Extra ranges: directed sequential (including descending)
    for start, end, step in EXTRA_RANGES:
        a, m = add_range_edges(graph_el, ns_uri, nodes_m, dotted_key, start, end, step, added_set)
        added += a
        skipped_missing += m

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
    print(f"     nodes: {len(nodes_m)}")
    print(f"     edges_added: {added} (directed)")
    print(f"     edges_skipped_missing_nodes: {skipped_missing}")


if __name__ == "__main__":
    main()
