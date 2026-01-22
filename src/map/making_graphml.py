# build_graphml_bottomleft_origin.py
import json
import math
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

# =========================
# Calibration (given by you)
# =========================
PY_A = 526.5871985157698
PY_B = 564.4350649350649
DY_M = 0.38  # meters

PX_A = 29.2847866419294
PX_B = 90.50927643784777
DX_M = 0.63  # meters

DY_PX = abs(PY_B - PY_A)
DX_PX = abs(PX_B - PX_A)

if DY_PX <= 0 or DX_PX <= 0:
    raise ValueError("Invalid calibration: pixel differences must be > 0")

RES_Y = DY_M / DY_PX
RES_X = DX_M / DX_PX

# =========================
# Paths (save next to script)
# =========================
SCRIPT_DIR = Path(__file__).resolve().parent
IN_JSON = SCRIPT_DIR / "nodes_px.json"
OUT_GRAPHML = SCRIPT_DIR / "lab_track.graphml"

def die(msg: str, code: int = 1) -> None:
    print(f"[ERROR] {msg}", file=sys.stderr)
    sys.exit(code)

# =========================
# Load nodes
# =========================
if not IN_JSON.exists():
    die(f"Input file not found: {IN_JSON}")

try:
    data = json.loads(IN_JSON.read_text(encoding="utf-8"))
except Exception as e:
    die(f"Failed to read JSON: {IN_JSON}\n{e}")

H = int(data.get("image_h", 0))
nodes_px = data.get("nodes", [])

if H <= 0:
    die(f"Invalid image_h in nodes_px.json: {H}")
if len(nodes_px) < 2:
    die(f"Need at least 2 nodes, got: {len(nodes_px)}")

# =========================
# Pixel -> meter conversion
# Origin = bottom-left
# +x right, +y up
# =========================
def px_to_m(px: float, py: float) -> tuple[float, float]:
    x_m = px * RES_X
    y_m = (H - 1 - py) * RES_Y
    return x_m, y_m

def dist(a: dict, b: dict) -> float:
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])

# =========================
# NEW: Nearest-neighbor ordering (closest node priority)
# =========================
# 너무 멀리 점프하는 연결을 막고 싶으면 값 설정 (예: 0.35)
# None이면 제한 없음
MAX_JUMP_M = None  # e.g. 0.35

def reorder_nodes_nearest(nodes_m: list[dict]) -> list[dict]:
    if len(nodes_m) < 3:
        return nodes_m

    # stable start: smallest (x, y)
    start_idx = min(range(len(nodes_m)), key=lambda i: (nodes_m[i]["x"], nodes_m[i]["y"]))
    remaining = nodes_m[:]
    ordered = [remaining.pop(start_idx)]

    while remaining:
        cur = ordered[-1]

        # sort remaining by distance (closest first)
        remaining_sorted = sorted(remaining, key=lambda p: dist(cur, p))

        # pick closest, optionally enforcing max jump
        nxt = None
        if MAX_JUMP_M is None:
            nxt = remaining_sorted[0]
        else:
            for cand in remaining_sorted:
                if dist(cur, cand) <= MAX_JUMP_M:
                    nxt = cand
                    break
            # if all candidates exceed max jump, fall back to closest anyway
            if nxt is None:
                nxt = remaining_sorted[0]

        ordered.append(nxt)
        remaining.remove(nxt)

    return ordered

# =========================
# Build GraphML (BFMC-style key ids: d0/d1/d2/d3)
# =========================
graphml = ET.Element(
    "graphml",
    attrib={
        "xmlns": "http://graphml.graphdrawing.org/xmlns",
        "xmlns:xsi": "http://www.w3.org/2001/XMLSchema-instance",
        "xsi:schemaLocation": "http://graphml.graphdrawing.org/xmlns http://graphml.graphdrawing.org/xmlns/1.0/graphml.xsd",
    },
)

ET.SubElement(graphml, "key", attrib={"id": "d0", "for": "node", "attr.name": "x", "attr.type": "double"})
ET.SubElement(graphml, "key", attrib={"id": "d1", "for": "node", "attr.name": "y", "attr.type": "double"})
ET.SubElement(graphml, "key", attrib={"id": "d2", "for": "edge", "attr.name": "dotted", "attr.type": "boolean"})
ET.SubElement(graphml, "key", attrib={"id": "d3", "for": "edge", "attr.name": "length", "attr.type": "double"})

g = ET.SubElement(graphml, "graph", attrib={"edgedefault": "directed"})

# Nodes
nodes_m: list[dict] = []
for i, p in enumerate(nodes_px, start=1):
    try:
        px = float(p["px"])
        py = float(p["py"])
    except Exception:
        die(f"Bad node format at index {i}: {p}")

    x, y = px_to_m(px, py)
    node_id = str(i)
    nodes_m.append({"id": node_id, "x": x, "y": y})

    n_el = ET.SubElement(g, "node", attrib={"id": node_id})
    ET.SubElement(n_el, "data", attrib={"key": "d0"}).text = f"{x:.4f}"
    ET.SubElement(n_el, "data", attrib={"key": "d1"}).text = f"{y:.4f}"

# =========================
# Edges: closest-node priority ordering
# =========================
# nodes_m_ordered = reorder_nodes_nearest(nodes_m)

# for i in range(len(nodes_m_ordered) - 1):
#     a, b = nodes_m_ordered[i], nodes_m_ordered[i + 1]
#     e = ET.SubElement(g, "edge", attrib={"source": a["id"], "target": b["id"]})
#     ET.SubElement(e, "data", attrib={"key": "d2"}).text = "false"
#     ET.SubElement(e, "data", attrib={"key": "d3"}).text = f"{dist(a, b):.4f}"

# # Close the loop (if it's a closed track)
# e = ET.SubElement(g, "edge", attrib={"source": nodes_m_ordered[-1]["id"], "target": nodes_m_ordered[0]["id"]})
# ET.SubElement(e, "data", attrib={"key": "d2"}).text = "false"
# ET.SubElement(e, "data", attrib={"key": "d3"}).text = f"{dist(nodes_m_ordered[-1], nodes_m_ordered[0]):.4f}"

# Pretty print + write
tree = ET.ElementTree(graphml)
if hasattr(ET, "indent"):
    ET.indent(tree, space="  ", level=0)
    tree.write(OUT_GRAPHML, encoding="utf-8", xml_declaration=True)
else:
    from xml.dom import minidom
    raw = ET.tostring(graphml, encoding="utf-8")
    pretty = minidom.parseString(raw).toprettyxml(indent="  ", encoding="utf-8")
    OUT_GRAPHML.write_bytes(pretty)

print(f"[OK] Wrote: {OUT_GRAPHML}")
print(f"     nodes: {len(nodes_m)}")
print(f"     RES_X: {RES_X:.12f} m/px  (from {DX_M} m / {DX_PX} px)")
print(f"     RES_Y: {RES_Y:.12f} m/px  (from {DY_M} m / {DY_PX} px)")
print(f"     ordering: nearest-neighbor (MAX_JUMP_M={MAX_JUMP_M})")
