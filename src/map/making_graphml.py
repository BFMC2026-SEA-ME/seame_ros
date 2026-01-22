# build_graphml_bottomleft_origin.py
import json
import math
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

# =========================
# Calibration (given by you)
# =========================
# y pixel coords difference corresponds to 0.38 m
PY_A = 526.5871985157698
PY_B = 564.4350649350649
DY_M = 0.38  # meters

# x pixel coords difference corresponds to 0.63 m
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
    y_m = (H - 1 - py) * RES_Y  # flip y (image origin is top-left)
    return x_m, y_m

def dist(a: dict, b: dict) -> float:
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])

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

# BFMC-style key IDs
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

# Edges (sequential)
for i in range(len(nodes_m) - 1):
    a, b = nodes_m[i], nodes_m[i + 1]
    e = ET.SubElement(g, "edge", attrib={"source": a["id"], "target": b["id"]})
    ET.SubElement(e, "data", attrib={"key": "d2"}).text = "false"   # keep lowercase for GraphML boolean convention
    ET.SubElement(e, "data", attrib={"key": "d3"}).text = f"{dist(a, b):.4f}"

# Optional loop closure (uncomment if needed)
# e = ET.SubElement(g, "edge", attrib={"source": nodes_m[-1]["id"], "target": nodes_m[0]["id"]})
# ET.SubElement(e, "data", attrib={"key": "d2"}).text = "false"
# ET.SubElement(e, "data", attrib={"key": "d3"}).text = f"{dist(nodes_m[-1], nodes_m[0]):.4f}"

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
