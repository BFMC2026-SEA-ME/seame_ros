#!/usr/bin/env python3
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def _tag_endswith(el, suffix: str) -> bool:
    return str(el.tag).endswith(suffix)


def _find_keys(root):
    key_for = {}
    for k in root.iter():
        if not _tag_endswith(k, "key"):
            continue
        k_for = k.attrib.get("for")
        attr_name = k.attrib.get("attr.name")
        k_id = k.attrib.get("id")
        if k_for and attr_name and k_id:
            key_for[(k_for, attr_name)] = k_id

    x_key = key_for.get(("node", "x"))
    y_key = key_for.get(("node", "y"))
    length_key = key_for.get(("edge", "length"))
    return x_key, y_key, length_key


def _parse_nodes(root, x_key, y_key):
    nodes = {}
    node_elems = {}
    for n in root.iter():
        if not _tag_endswith(n, "node"):
            continue
        nid = n.attrib.get("id")
        if not nid:
            continue
        x_el = None
        y_el = None
        for d in list(n):
            if not _tag_endswith(d, "data"):
                continue
            if d.attrib.get("key") == x_key:
                x_el = d
            elif d.attrib.get("key") == y_key:
                y_el = d
        if x_el is not None and y_el is not None:
            nodes[nid] = (float(x_el.text), float(y_el.text))
            node_elems[nid] = (x_el, y_el)
    return nodes, node_elems


def _load_nodes_px(path: Path):
    with path.open() as f:
        data = json.load(f)
    nodes_px = data.get("nodes", [])
    if not nodes_px:
        raise RuntimeError("nodes_px.json has no nodes")
    return data["image_w"], data["image_h"], nodes_px


def _sorted_ids(nodes):
    try:
        return sorted(nodes.keys(), key=lambda s: int(s))
    except Exception:
        return sorted(nodes.keys())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--graphml", required=True, help="input graphml")
    ap.add_argument("--nodes-px", required=True, help="nodes_px.json")
    ap.add_argument("--res-x", type=float, required=True, help="meters per pixel in X")
    ap.add_argument("--res-y", type=float, required=True, help="meters per pixel in Y")
    ap.add_argument("--out", default="", help="output graphml (default: overwrite input)")
    args = ap.parse_args()

    graphml_path = Path(args.graphml)
    nodes_px_path = Path(args.nodes_px)
    out_path = Path(args.out) if args.out else graphml_path

    tree = ET.parse(graphml_path)
    root = tree.getroot()
    x_key, y_key, length_key = _find_keys(root)
    if not x_key or not y_key:
        raise RuntimeError("Could not find node x/y keys in graphml")

    nodes, node_elems = _parse_nodes(root, x_key, y_key)
    node_ids = _sorted_ids(nodes)

    image_w, image_h, nodes_px = _load_nodes_px(nodes_px_path)
    if len(nodes_px) != len(node_ids):
        raise RuntimeError(
            f"nodes count mismatch: graphml={len(node_ids)} nodes_px={len(nodes_px)}"
        )

    res_x = args.res_x
    res_y = args.res_y

    # Update node positions (pixel origin top-left -> map origin bottom-left)
    new_nodes = {}
    for nid, px_entry in zip(node_ids, nodes_px):
        px = float(px_entry["px"])
        py = float(px_entry["py"])
        x_m = px * res_x
        y_m = (image_h - 1 - py) * res_y
        new_nodes[nid] = (x_m, y_m)
        x_el, y_el = node_elems[nid]
        x_el.text = f"{x_m:.4f}"
        y_el.text = f"{y_m:.4f}"

    # Update edge lengths if length key exists
    if length_key:
        for e in root.iter():
            if not _tag_endswith(e, "edge"):
                continue
            src = e.attrib.get("source")
            dst = e.attrib.get("target")
            if not src or not dst:
                continue
            if src not in new_nodes or dst not in new_nodes:
                continue
            dx = new_nodes[src][0] - new_nodes[dst][0]
            dy = new_nodes[src][1] - new_nodes[dst][1]
            length = math.hypot(dx, dy)
            length_el = None
            for d in list(e):
                if not _tag_endswith(d, "data"):
                    continue
                if d.attrib.get("key") == length_key:
                    length_el = d
                    break
            if length_el is None:
                length_el = ET.SubElement(e, "data", attrib={"key": length_key})
            length_el.text = f"{length:.4f}"

    tree.write(out_path, encoding="utf-8", xml_declaration=True)
    print(f"updated graphml: {out_path}")
    print(f"res_x={res_x:.8f}, res_y={res_y:.8f}, image={image_w}x{image_h}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
