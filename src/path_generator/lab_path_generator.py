# click_to_goal_path.py
from __future__ import annotations

import math
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
import networkx as nx
import numpy as np


# =========================
# FILES
# =========================
MAP_IMAGE = "../map/lab/lab_track.png"
GRAPHML = "../map/lab/lab_track_v1.graphml"

# =========================
# Calibration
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
# Settings
# =========================
START_NODE_ID = "1"
# START_NODE_ID = "45" # parking test start
OUTPUT_PATH = "../map/lab/precomputed_path.csv"
RESAMPLE_DS = 0.03  # [m] same as global_planning RESAMPLE_DS
MAX_TURN_DEG = 170.0
FORBID_BACKTRACK = True
SMOOTHING_ITER = 2  # Chaikin iterations for auto-smoothing
DRAG_PICK_PX = 14.0
DRAG_SMOOTH_WINDOW = 8
DRAG_SMOOTH_ALPHA = 0.45
DRAG_SMOOTH_ITER = 2
BLOCKED_INTERSECTION_NODE_IDS = {"13", "74", "30", "115"}
SAVE_SMOOTH_ENABLE = True
SAVE_SMOOTH_ALPHA = 0.22
SAVE_SMOOTH_ITER = 10
SAVE_RESAMPLE_DS = RESAMPLE_DS

DRAW_ALL_NODES = True
NODE_DOT_SIZE = 8

# 디버깅 옵션
USE_UNDIRECTED_FALLBACK = False   # U 키로 토글 가능
DRAW_EDGES_OVERLAY = False        # E 키로 토글 가능

# 시각화 옵션
PATH_LINE_WIDTH = 4
PATH_LINE_ALPHA = 0.9
TEMP_NODE_PICK_PX = 18.0
TEMP_NODE_STICKY_PX = 6.0


EMPTY_OFFSETS = np.empty((0, 2), dtype=float)


def build_edge_id_map(graphml_path: str) -> dict[tuple[str, str], int]:
    try:
        import xml.etree.ElementTree as ET
        tree = ET.parse(graphml_path)
        root = tree.getroot()
    except Exception:
        return {}

    edge_id_map: dict[tuple[str, str], int] = {}
    idx = 0
    for edge in root.findall(".//{*}edge"):
        src = edge.get("source")
        dst = edge.get("target")
        if src is None or dst is None:
            continue
        edge_id_map[(src, dst)] = idx
        idx += 1
    return edge_id_map


def dist(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def m_to_px(x_m: float, y_m: float, H: int) -> tuple[float, float]:
    """Graph coords(m, origin bottom-left) -> image px(origin top-left)."""
    px = x_m / RES_X
    py = (H - 1) - (y_m / RES_Y)
    return px, py


def px_to_m(px: float, py: float, H: int) -> tuple[float, float]:
    """Image px(origin top-left) -> graph coords(m, origin bottom-left)."""
    x_m = px * RES_X
    y_m = ((H - 1) - py) * RES_Y
    return x_m, y_m


def load_graph(path: str) -> nx.DiGraph:
    G = nx.read_graphml(path)

    # MultiDiGraph면 DiGraph로 축약(동일 u->v 여러 edge 중 최소 length 채택)
    if isinstance(G, (nx.MultiDiGraph, nx.MultiGraph)):
        DG = nx.DiGraph()
        DG.add_nodes_from(G.nodes(data=True))
        for u, v, key, data in G.edges(keys=True, data=True):
            if not DG.has_edge(u, v):
                DG.add_edge(u, v, **data)
            if "length" in data and DG.has_edge(u, v):
                try:
                    cand = float(data["length"])
                    cur = float(DG.edges[u, v].get("length", cand))
                    if cand < cur:
                        DG.edges[u, v].update(data)
                except Exception:
                    pass
        G = DG

    for n, data in G.nodes(data=True):
        if "x" not in data or "y" not in data:
            raise RuntimeError(f"Node {n} missing x/y attrs. attrs={list(data.keys())}")
        data["x"] = float(data["x"])
        data["y"] = float(data["y"])

    for u, v, data in G.edges(data=True):
        if "length" in data:
            data["length"] = float(data["length"])
        else:
            a = (G.nodes[u]["x"], G.nodes[u]["y"])
            b = (G.nodes[v]["x"], G.nodes[v]["y"])
            data["length"] = dist(a, b)
    print("NODES:", G.number_of_nodes(), "EDGES:", G.number_of_edges())
    return G


def nearest_node(
    G: nx.DiGraph, x_m: float, y_m: float, excluded_nodes: set[str] | None = None
) -> str:
    excluded_nodes = excluded_nodes or set()
    best = None
    best_d = 1e18
    for n, data in G.nodes(data=True):
        if n in excluded_nodes:
            continue
        d = dist((x_m, y_m), (data["x"], data["y"]))
        if d < best_d:
            best_d = d
            best = n
    if best is None:
        raise RuntimeError("No available nearest node (all nodes excluded?)")
    return best



def astar_path(G: nx.Graph, start: str, goal: str) -> list[str]:
    def h(u: str, v: str) -> float:
        return dist(
            (G.nodes[u]["x"], G.nodes[u]["y"]),
            (G.nodes[v]["x"], G.nodes[v]["y"]),
        )

    return nx.astar_path(G, start, goal, heuristic=h, weight="length")



def path_length(G: nx.Graph, path_nodes: list[str]) -> float:
    total = 0.0
    for a, b in zip(path_nodes[:-1], path_nodes[1:]):
        if G.has_edge(a, b):
            total += float(G.edges[a, b]["length"])
        else:
            total += dist((G.nodes[a]["x"], G.nodes[a]["y"]), (G.nodes[b]["x"], G.nodes[b]["y"]))
    return total

import heapq

def _angle_rad(G, prev: str, cur: str, nxt: str) -> float:
    ax, ay = G.nodes[prev]["x"], G.nodes[prev]["y"]
    bx, by = G.nodes[cur]["x"],  G.nodes[cur]["y"]
    cx, cy = G.nodes[nxt]["x"],  G.nodes[nxt]["y"]

    v1x, v1y = (bx - ax), (by - ay)   # prev -> cur
    v2x, v2y = (cx - bx), (cy - by)   # cur -> nxt

    n1 = math.hypot(v1x, v1y)
    n2 = math.hypot(v2x, v2y)
    if n1 < 1e-9 or n2 < 1e-9:
        return 0.0

    dot = v1x * v2x + v1y * v2y
    c = max(-1.0, min(1.0, dot / (n1 * n2)))
    return math.acos(c)  # 0 ~ pi

def astar_no_uturn(
    G: nx.Graph,
    start: str,
    goal: str,
    forbid_backtrack: bool = True,     # prev로 바로 되돌아가기 금지
    max_turn_deg: float = 170.0,       # 이 각도보다 큰 회전은 금지(유턴에 가까움)
    turn_penalty: float = 0.0,         # 금지 대신 페널티로 완화하고 싶으면 >0 (m 단위로 가산)
    blocked_nodes: set[str] | None = None,  # 경유 금지 노드들
):
    blocked_nodes = blocked_nodes or set()
    if start in blocked_nodes:
        blocked_nodes = set(blocked_nodes)
        blocked_nodes.discard(start)
    if goal in blocked_nodes:
        blocked_nodes = set(blocked_nodes)
        blocked_nodes.discard(goal)

    max_turn = math.radians(max_turn_deg)

    def h(n: str) -> float:
        return dist((G.nodes[n]["x"], G.nodes[n]["y"]), (G.nodes[goal]["x"], G.nodes[goal]["y"]))

    # 상태: (prev, cur)
    # prev가 None이면 시작 상태
    pq = []
    best = {}
    parent = {}

    start_state = (None, start)
    g0 = 0.0
    f0 = g0 + h(start)
    heapq.heappush(pq, (f0, g0, start_state))
    best[start_state] = 0.0
    parent[start_state] = None

    while pq:
        f, g, (prev, cur) = heapq.heappop(pq)

        if best.get((prev, cur), 1e18) < g:
            continue

        if cur == goal:
            # 경로 복원: 상태 체인을 따라가며 노드만 뽑기
            out = []
            st = (prev, cur)
            while st is not None:
                out.append(st[1])
                st = parent[st]
            out.reverse()
            return out

        # 방향 그래프면 successors, 무방향이면 neighbors
        it = G.successors(cur) if hasattr(G, "successors") else G.neighbors(cur)
        for nxt in it:
            if nxt in blocked_nodes:
                continue
            if forbid_backtrack and prev is not None and nxt == prev:
                continue

            extra = 0.0
            if prev is not None:
                ang = _angle_rad(G, prev, cur, nxt)

                # 유턴/급회전 금지
                if ang >= max_turn:
                    continue

                # 금지 대신 “피하고 싶다”면 페널티로 부드럽게
                if turn_penalty > 0.0:
                    # ang가 클수록 비용 증가 (0~pi)
                    extra = turn_penalty * (ang / math.pi)

            # 엣지 길이
            if G.has_edge(cur, nxt):
                w = float(G.edges[cur, nxt].get("length", dist(
                    (G.nodes[cur]["x"], G.nodes[cur]["y"]),
                    (G.nodes[nxt]["x"], G.nodes[nxt]["y"])
                )))
            else:
                w = dist((G.nodes[cur]["x"], G.nodes[cur]["y"]), (G.nodes[nxt]["x"], G.nodes[nxt]["y"]))

            ng = g + w + extra
            ns = (cur, nxt)
            if ng < best.get(ns, 1e18):
                best[ns] = ng
                parent[ns] = (prev, cur)
                nf = ng + h(nxt)
                heapq.heappush(pq, (nf, ng, ns))

    raise nx.NetworkXNoPath(f"No path {start}->{goal} under turn constraints")

def resample_polyline(points: list[tuple[float, float]], ds: float) -> list[tuple[float, float]]:
    """등간격 리샘플링. ds<=0이면 원본 반환."""
    if ds <= 1e-6 or len(points) < 2:
        return points[:]

    out = [points[0]]
    acc = 0.0

    for i in range(1, len(points)):
        x0, y0 = points[i - 1]
        x1, y1 = points[i]
        seg_len = dist((x0, y0), (x1, y1))
        if seg_len < 1e-9:
            continue

        while acc + seg_len >= ds:
            t = (ds - acc) / seg_len
            nxp = x0 + t * (x1 - x0)
            nyp = y0 + t * (y1 - y0)
            out.append((nxp, nyp))

            x0, y0 = nxp, nyp
            seg_len = dist((x0, y0), (x1, y1))
            acc = 0.0
            if seg_len < 1e-9:
                break

        acc += seg_len

    if dist(out[-1], points[-1]) > 1e-6:
        out.append(points[-1])

    return out


def chaikin_smooth(points: list[tuple[float, float]], iterations: int) -> list[tuple[float, float]]:
    if iterations <= 0 or len(points) < 3:
        return points[:]
    cur = points[:]
    for _ in range(iterations):
        if len(cur) < 3:
            break
        nxt = [cur[0]]
        for i in range(len(cur) - 1):
            p = cur[i]
            q = cur[i + 1]
            q1 = (0.75 * p[0] + 0.25 * q[0], 0.75 * p[1] + 0.25 * q[1])
            q2 = (0.25 * p[0] + 0.75 * q[0], 0.25 * p[1] + 0.75 * q[1])
            nxt.append(q1)
            nxt.append(q2)
        nxt.append(cur[-1])
        cur = nxt
    return cur


def smooth_path_local(
    points: list[tuple[float, float]],
    center_idx: int,
    window: int,
    alpha: float,
    iterations: int,
) -> list[tuple[float, float]]:
    if len(points) < 3:
        return points[:]
    out = points[:]
    for _ in range(max(1, iterations)):
        cur = out[:]
        begin = max(1, center_idx - window)
        end = min(len(cur) - 2, center_idx + window)
        for i in range(begin, end + 1):
            ax = 0.5 * (cur[i - 1][0] + cur[i + 1][0])
            ay = 0.5 * (cur[i - 1][1] + cur[i + 1][1])
            nx = (1.0 - alpha) * cur[i][0] + alpha * ax
            ny = (1.0 - alpha) * cur[i][1] + alpha * ay
            out[i] = (nx, ny)
    return out


def smooth_path_global(
    points: list[tuple[float, float]],
    alpha: float,
    iterations: int,
) -> list[tuple[float, float]]:
    """Laplacian-like global smoothing while keeping endpoints fixed."""
    if len(points) < 3 or iterations <= 0:
        return points[:]
    a = max(0.0, min(1.0, alpha))
    out = points[:]
    for _ in range(iterations):
        cur = out[:]
        for i in range(1, len(cur) - 1):
            ax = 0.5 * (cur[i - 1][0] + cur[i + 1][0])
            ay = 0.5 * (cur[i - 1][1] + cur[i + 1][1])
            nx = (1.0 - a) * cur[i][0] + a * ax
            ny = (1.0 - a) * cur[i][1] + a * ay
            out[i] = (nx, ny)
    return out


def smooth_and_resample_for_save(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if len(points) < 2:
        return points[:]
    pts = points[:]
    if SAVE_SMOOTH_ENABLE:
        pts = smooth_path_global(pts, SAVE_SMOOTH_ALPHA, SAVE_SMOOTH_ITER)
    pts = resample_polyline(pts, SAVE_RESAMPLE_DS)
    return pts


def nearest_path_index_px(
    pts_xy: list[tuple[float, float]],
    x_px: float,
    y_px: float,
    H: int,
    max_pick_px: float,
) -> int:
    if not pts_xy:
        return -1
    best_i = -1
    best_d2 = max_pick_px * max_pick_px
    for i, (x_m, y_m) in enumerate(pts_xy):
        px, py = m_to_px(x_m, y_m, H)
        dx = float(px) - x_px
        dy = float(py) - y_px
        d2 = dx * dx + dy * dy
        if d2 <= best_d2:
            best_d2 = d2
            best_i = i
    return best_i


def nearest_graph_node_px(
    G: nx.DiGraph,
    x_px: float,
    y_px: float,
    H: int,
    excluded_nodes: set[str] | None = None,
) -> tuple[str | None, float]:
    excluded_nodes = excluded_nodes or set()
    best = None
    best_d2 = 1e18
    for n, data in G.nodes(data=True):
        if n in excluded_nodes:
            continue
        px, py = m_to_px(float(data["x"]), float(data["y"]), H)
        dx = float(px) - x_px
        dy = float(py) - y_px
        d2 = dx * dx + dy * dy
        if d2 < best_d2:
            best_d2 = d2
            best = n
    return best, best_d2


def interp_line_points(
    a: tuple[float, float], b: tuple[float, float], ds: float
) -> list[tuple[float, float]]:
    ax, ay = a
    bx, by = b
    length = dist(a, b)
    if length < 1e-9:
        return [a]
    if ds <= 1e-6:
        return [a, b]
    n = max(1, int(length / ds))
    out = []
    for i in range(n + 1):
        t = i / n
        x = ax + t * (bx - ax)
        y = ay + t * (by - ay)
        out.append((x, y))
    return out


def point_seg_dist2(p: tuple[float, float], a: tuple[float, float], b: tuple[float, float]):
    vx = b[0] - a[0]
    vy = b[1] - a[1]
    wx = p[0] - a[0]
    wy = p[1] - a[1]
    vv = vx * vx + vy * vy
    if vv < 1e-12:
        return (p[0] - a[0]) ** 2 + (p[1] - a[1]) ** 2, 0.0
    t = (wx * vx + wy * vy) / vv
    if t < 0.0:
        t = 0.0
    if t > 1.0:
        t = 1.0
    projx = a[0] + t * vx
    projy = a[1] + t * vy
    d2 = (p[0] - projx) ** 2 + (p[1] - projy) ** 2
    return d2, t


def build_dense_path_and_ids(
    G: nx.Graph,
    node_ids: list[str],
    edge_id_map: dict[tuple[str, str], int],
    ds: float,
    pts_override: list[tuple[float, float]] | None = None,
):
    if not node_ids:
        return [], [], [], []

    coords = [(G.nodes[n]["x"], G.nodes[n]["y"]) for n in node_ids]
    if pts_override is None:
        smooth_coords = chaikin_smooth(coords, SMOOTHING_ITER)
        pts = resample_polyline(smooth_coords, ds)
    else:
        pts = pts_override[:]

    # segment info for mapping
    segs = []
    for i in range(len(node_ids) - 1):
        a = coords[i]
        b = coords[i + 1]
        edge_id = edge_id_map.get((node_ids[i], node_ids[i + 1]), -1)
        segs.append((a, b, edge_id, node_ids[i], node_ids[i + 1]))

    edge_ids: list[int] = []
    node_ids_out: list[int] = []

    if not segs:
        nid = int(node_ids[0]) if str(node_ids[0]).isdigit() else -1
        edge_ids = [-1] * len(pts)
        node_ids_out = [nid] * len(pts)
    else:
        seg_idx = 0
        window = 30
        for p in pts:
            begin = seg_idx
            end = min(seg_idx + window, len(segs) - 1)
            best_i = begin
            best_d2 = 1e18
            best_t = 0.0
            for i in range(begin, end + 1):
                d2, t = point_seg_dist2(p, segs[i][0], segs[i][1])
                if d2 < best_d2:
                    best_d2 = d2
                    best_i = i
                    best_t = t
            seg_idx = best_i
            edge_ids.append(segs[best_i][2])
            na = segs[best_i][3]
            nb = segs[best_i][4]
            nid = nb if best_t > 0.5 else na
            node_ids_out.append(int(nid) if str(nid).isdigit() else -1)

    # yaw
    yaws: list[float] = []
    for i in range(len(pts) - 1):
        dx = pts[i + 1][0] - pts[i][0]
        dy = pts[i + 1][1] - pts[i][1]
        yaws.append(math.atan2(dy, dx))
    if yaws:
        yaws.append(yaws[-1])
    else:
        yaws.append(0.0)

    return pts, yaws, node_ids_out, edge_ids


def save_path_csv(path: str, pts, yaws, node_ids_out, edge_ids):
    if not pts:
        return
    with open(path, "w", encoding="utf-8") as f:
        f.write("x,y,yaw,node_id,edge_id\n")
        for i, (x, y) in enumerate(pts):
            yaw = yaws[i] if i < len(yaws) else 0.0
            nid = node_ids_out[i] if i < len(node_ids_out) else -1
            eid = edge_ids[i] if i < len(edge_ids) else -1
            f.write(f"{x:.6f},{y:.6f},{yaw:.6f},{nid},{eid}\n")


def main():
    # matplotlib 기본 단축키에서 's'(save) 제거 (저장창 방지)
    mpl.rcParams["keymap.save"] = []
    # 'r' is used by matplotlib home keymap by default.
    mpl.rcParams["keymap.home"] = []

    map_path = Path(MAP_IMAGE)
    graph_path = Path(GRAPHML)
    if not map_path.exists():
        raise FileNotFoundError(map_path)
    if not graph_path.exists():
        raise FileNotFoundError(graph_path)

    img = plt.imread(str(map_path))
    H, W = img.shape[0], img.shape[1]

    G = load_graph(str(graph_path))

    start_id = START_NODE_ID
    if start_id not in G.nodes:
        raise RuntimeError(f"START_NODE_ID={start_id} not in graph nodes.")

    node_ids = sorted(G.nodes, key=lambda s: int(s) if str(s).isdigit() else str(s))
    nodes_px = {nid: m_to_px(G.nodes[nid]["x"], G.nodes[nid]["y"], H) for nid in node_ids}

    fig, ax = plt.subplots()
    ax.set_title(
        "Left-click: append to nearest graph node | Shift+Left-click: append temp node\n"
        "Right-click: add temp node | Middle-drag: edit path point | 'S': save | 'G': smooth | 'R': reset | 'Q': quit"
    )
    ax.imshow(img)
    ax.set_xlim([0, W - 1])
    ax.set_ylim([H - 1, 0])

    if DRAW_ALL_NODES:
        xs = [nodes_px[n][0] for n in node_ids]
        ys = [nodes_px[n][1] for n in node_ids]
        ax.scatter(xs, ys, s=NODE_DOT_SIZE, c="red")
    blocked_nodes_in_graph = [n for n in BLOCKED_INTERSECTION_NODE_IDS if n in G.nodes]
    if blocked_nodes_in_graph:
        bxs = [nodes_px[n][0] for n in blocked_nodes_in_graph]
        bys = [nodes_px[n][1] for n in blocked_nodes_in_graph]
        ax.scatter(bxs, bys, s=55, marker="X", c="red", zorder=7)

    # Path + markers
    path_line, = ax.plot([], [], "-", linewidth=PATH_LINE_WIDTH, alpha=PATH_LINE_ALPHA, zorder=6)
    start_sc = ax.scatter([], [], s=120, marker="o", zorder=7)
    goal_sc = ax.scatter([], [], s=160, marker="X", zorder=7)
    snap_sc = ax.scatter([], [], s=180, marker="+", zorder=7)
    drag_sc = ax.scatter([], [], s=110, marker="x", c="magenta", zorder=8)
    temp_sc = ax.scatter([], [], s=60, marker="s", facecolors="none", edgecolors="magenta", zorder=7)

    edge_id_map = build_edge_id_map(str(graph_path))

    state = {
        "start_anchor": start_id,
        "goal_anchor": None,
        "use_undirected": USE_UNDIRECTED_FALLBACK,
        "draw_edges": DRAW_EDGES_OVERLAY,
        "edge_lines": [],
        "temp_texts": [],
        "text": None,
        "full_nodes": [start_id],
        "path_pts": [],
        "dirty": False,
        "dragging": False,
        "drag_idx": -1,
        "temp_nodes": {},
        "temp_counter": 1,
        "used_temp": False,
    }

    def is_graph_anchor(anchor_id: str | None) -> bool:
        return bool(anchor_id) and anchor_id in G.nodes

    def anchor_xy(anchor_id: str | None) -> tuple[float, float] | None:
        if anchor_id is None:
            return None
        if anchor_id in G.nodes:
            return (float(G.nodes[anchor_id]["x"]), float(G.nodes[anchor_id]["y"]))
        return state["temp_nodes"].get(anchor_id)

    def nearest_temp_anchor(x_px: float, y_px: float, max_pick_px: float) -> str | None:
        if not state["temp_nodes"]:
            return None
        best = None
        best_d2 = max_pick_px * max_pick_px
        for tid, (x_m, y_m) in state["temp_nodes"].items():
            px, py = m_to_px(x_m, y_m, H)
            dx = float(px) - x_px
            dy = float(py) - y_px
            d2 = dx * dx + dy * dy
            if d2 <= best_d2:
                best_d2 = d2
                best = tid
        return best

    def clear_text():
        if state["text"] is not None:
            state["text"].remove()
            state["text"] = None

    def set_text(msg: str):
        clear_text()
        state["text"] = ax.text(
            10, 20, msg,
            fontsize=10,
            bbox=dict(facecolor="white", alpha=0.75),
            zorder=10,
        )

    def draw_edges_overlay():
        for ln in state["edge_lines"]:
            ln.remove()
        state["edge_lines"].clear()

        if not state["draw_edges"]:
            fig.canvas.draw_idle()
            return

        for u, v in G.edges():
            p1 = nodes_px[u]
            p2 = nodes_px[v]
            (ln,) = ax.plot([p1[0], p2[0]], [p1[1], p2[1]], linewidth=0.7, alpha=0.35, zorder=3)
            state["edge_lines"].append(ln)

        fig.canvas.draw_idle()

    def draw_start_goal_markers():
        # START
        sxy = anchor_xy(state["start_anchor"])
        if sxy is not None:
            spx, spy = m_to_px(sxy[0], sxy[1], H)
            start_sc.set_offsets(np.array([[spx, spy]], dtype=float))
        else:
            start_sc.set_offsets(EMPTY_OFFSETS)

        # GOAL
        gxy = anchor_xy(state["goal_anchor"])
        if gxy is not None:
            gpx, gpy = m_to_px(gxy[0], gxy[1], H)
            goal_sc.set_offsets(np.array([[gpx, gpy]], dtype=float))
        else:
            goal_sc.set_offsets(EMPTY_OFFSETS)

        fig.canvas.draw_idle()

    def draw_snap_marker():
        gxy = anchor_xy(state["goal_anchor"])
        if gxy is None:
            snap_sc.set_offsets(EMPTY_OFFSETS)
        else:
            gpx, gpy = m_to_px(gxy[0], gxy[1], H)
            snap_sc.set_offsets(np.array([[gpx, gpy]], dtype=float))
        fig.canvas.draw_idle()

    def draw_temp_nodes():
        for txt in state["temp_texts"]:
            txt.remove()
        state["temp_texts"].clear()

        if not state["temp_nodes"]:
            temp_sc.set_offsets(EMPTY_OFFSETS)
            fig.canvas.draw_idle()
            return

        arr = []
        for tid, (x_m, y_m) in state["temp_nodes"].items():
            px, py = m_to_px(x_m, y_m, H)
            arr.append((px, py))
            t = ax.text(px + 4, py - 4, tid, color="magenta", fontsize=8, zorder=8)
            state["temp_texts"].append(t)
        temp_sc.set_offsets(np.array(arr, dtype=float))
        fig.canvas.draw_idle()

    def draw_drag_marker():
        idx = state["drag_idx"]
        pts = state["path_pts"]
        if not state["dragging"] or idx < 0 or idx >= len(pts):
            drag_sc.set_offsets(EMPTY_OFFSETS)
        else:
            px, py = m_to_px(pts[idx][0], pts[idx][1], H)
            drag_sc.set_offsets(np.array([[px, py]], dtype=float))
        fig.canvas.draw_idle()

    def clear_path_line():
        path_line.set_data([], [])
        drag_sc.set_offsets(EMPTY_OFFSETS)
        fig.canvas.draw_idle()

    def draw_path_xy(pts_xy: list[tuple[float, float]] | None):
        if not pts_xy:
            path_line.set_data([], [])
            fig.canvas.draw_idle()
            return

        xs, ys = [], []
        for x_m, y_m in pts_xy:
            px, py = m_to_px(x_m, y_m, H)
            xs.append(px)
            ys.append(py)

        path_line.set_data(xs, ys)
        fig.canvas.draw_idle()

    def compute_and_draw_path():
        clear_text()
        start = state["start_anchor"]
        goal = state["goal_anchor"]

        if goal is None:
            clear_path_line()
            draw_snap_marker()
            fig.canvas.draw_idle()
            return

        draw_snap_marker()

        try:
            if nx.has_path(G, start, goal):
                path_nodes = astar_no_uturn(
                    G, start, goal,
                    forbid_backtrack=FORBID_BACKTRACK,
                    max_turn_deg=MAX_TURN_DEG,
                    turn_penalty=0.0,
                    blocked_nodes=BLOCKED_INTERSECTION_NODE_IDS,
                )
                used = "directed(A*)"
                graph_used: nx.Graph = G
            else:
                if not state["use_undirected"]:
                    draw_path_xy(None)
                    set_text(
                        f"No directed path: {start} -> {goal}\n"
                        f"(방향 때문에 길이 없을 수 있음)  U로 undirected 토글해서 확인해봐."
                    )
                    return

                UG = G.to_undirected()
                if not nx.has_path(UG, start, goal):
                    draw_path_xy(None)
                    set_text(f"No path even undirected: {start} -> {goal}\n(그래프가 끊겨있음/엣지 누락 가능)")
                    return

                path_nodes = astar_no_uturn(
                    UG, start, goal,
                    forbid_backtrack=FORBID_BACKTRACK,
                    max_turn_deg=MAX_TURN_DEG,
                    blocked_nodes=BLOCKED_INTERSECTION_NODE_IDS,
                )
                used = "undirected(A*)"
                graph_used = UG

            pts, yaws, node_ids_out, edge_ids = build_dense_path_and_ids(
                graph_used, path_nodes, edge_id_map, RESAMPLE_DS
            )
            draw_path_xy(pts)
            total_len = path_length(graph_used, path_nodes)
            set_text(f"Start={start}  Goal={goal}  Steps={len(path_nodes)}  Len={total_len:.3f}m  ({used})")

        except nx.NetworkXNoPath:
            draw_path_xy(None)
            set_text(f"NoPath exception: {start} -> {goal}")
        except Exception as e:
            draw_path_xy(None)
            set_text(f"Path error: {type(e).__name__}: {e}")

        fig.canvas.draw_idle()

    def append_path_points(seg_pts: list[tuple[float, float]]):
        if not seg_pts:
            return
        if not state["path_pts"]:
            state["path_pts"] = seg_pts[:]
            return
        if dist(state["path_pts"][-1], seg_pts[0]) < 1e-6:
            state["path_pts"].extend(seg_pts[1:])
        else:
            state["path_pts"].extend(seg_pts)
        join_idx = max(0, len(state["path_pts"]) - len(seg_pts))
        state["path_pts"] = smooth_path_local(
            state["path_pts"], join_idx, DRAG_SMOOTH_WINDOW, 0.25, 1
        )

    def append_segment_to_graph(goal_nid: str):
        start_anchor = state["start_anchor"]
        if start_anchor == goal_nid:
            set_text(f"Same as start: {goal_nid}")
            return

        # graph start from current anchor (graph or temp)
        sxy = anchor_xy(start_anchor)
        if sxy is None:
            set_text("Start anchor is invalid.")
            return
        if is_graph_anchor(start_anchor):
            start_graph = start_anchor
            prefix_pts: list[tuple[float, float]] = []
        else:
            # Temp anchor -> graph target는 항상 직선 연결로 처리해서
            # temp 선택 이후 graph 클릭이 막히는 상태를 방지한다.
            gxy = (float(G.nodes[goal_nid]["x"]), float(G.nodes[goal_nid]["y"]))
            seg_pts = interp_line_points(sxy, gxy, RESAMPLE_DS)
            append_path_points(seg_pts)
            if not state["full_nodes"] or state["full_nodes"][-1] != goal_nid:
                state["full_nodes"].append(goal_nid)
            state["start_anchor"] = goal_nid
            state["goal_anchor"] = goal_nid
            state["used_temp"] = True
            draw_start_goal_markers()
            draw_path_xy(state["path_pts"])
            state["dragging"] = False
            state["drag_idx"] = -1
            draw_drag_marker()
            state["dirty"] = True
            set_text(
                f"Appended temp -> {goal_nid}. Current poses={len(state['path_pts'])} "
                "(middle-drag to edit, press 'S' to save)"
            )
            return

        try:
            path_nodes = astar_no_uturn(
                G, start_graph, goal_nid,
                forbid_backtrack=FORBID_BACKTRACK,
                max_turn_deg=MAX_TURN_DEG,
                turn_penalty=0.0,
                blocked_nodes=BLOCKED_INTERSECTION_NODE_IDS,
            )
        except Exception as e:
            set_text(f"Path error: {type(e).__name__}: {e}")
            return

        if state["full_nodes"] and path_nodes and path_nodes[0] == state["full_nodes"][-1]:
            state["full_nodes"].extend(path_nodes[1:])
        else:
            state["full_nodes"].extend(path_nodes)

        seg_pts, _, _, _ = build_dense_path_and_ids(
            G, path_nodes, edge_id_map, RESAMPLE_DS
        )
        if prefix_pts:
            append_path_points(prefix_pts)
        append_path_points(seg_pts)

        state["start_anchor"] = goal_nid
        state["goal_anchor"] = goal_nid
        draw_start_goal_markers()
        draw_path_xy(state["path_pts"])
        state["dragging"] = False
        state["drag_idx"] = -1
        draw_drag_marker()
        state["dirty"] = True
        set_text(
            f"Appended to {goal_nid}. Current poses={len(state['path_pts'])} "
            "(middle-drag to edit, press 'S' to save)"
        )

    def append_segment_to_temp(temp_id: str):
        start_anchor = state["start_anchor"]
        if start_anchor == temp_id:
            set_text(f"Same as start: {temp_id}")
            return
        sxy = anchor_xy(start_anchor)
        gxy = anchor_xy(temp_id)
        if sxy is None or gxy is None:
            set_text("Temp anchor resolve failed.")
            return
        seg_pts = interp_line_points(sxy, gxy, RESAMPLE_DS)
        append_path_points(seg_pts)
        state["start_anchor"] = temp_id
        state["goal_anchor"] = temp_id
        state["used_temp"] = True
        draw_start_goal_markers()
        draw_path_xy(state["path_pts"])
        state["dirty"] = True
        set_text(f"Appended to {temp_id}. Current poses={len(state['path_pts'])} (press 'S' to save)")

    def append_segment(anchor_id: str):
        if anchor_id in G.nodes:
            if anchor_id in BLOCKED_INTERSECTION_NODE_IDS:
                set_text(f"Blocked intersection node {anchor_id}. Use temp node instead.")
                return
            append_segment_to_graph(anchor_id)
        elif anchor_id in state["temp_nodes"]:
            append_segment_to_temp(anchor_id)
        else:
            set_text(f"Unknown anchor: {anchor_id}")

    def save_current_path():
        if len(state["full_nodes"]) < 2 or not state["path_pts"]:
            set_text("Nothing to save yet. Append at least one segment.")
            return
        smoothed_pts = smooth_and_resample_for_save(state["path_pts"])
        state["path_pts"] = smoothed_pts
        draw_path_xy(state["path_pts"])
        pts, yaws, node_ids_out, edge_ids = build_dense_path_and_ids(
            G, state["full_nodes"], edge_id_map, RESAMPLE_DS, pts_override=smoothed_pts
        )
        if state["used_temp"]:
            node_ids_out = [-1] * len(pts)
            edge_ids = [-1] * len(pts)
        save_path_csv(OUTPUT_PATH, pts, yaws, node_ids_out, edge_ids)
        state["dirty"] = False
        set_text(f"Saved (smoothed): {OUTPUT_PATH} (poses={len(pts)})")

    def on_button_press(event):
        if event.inaxes != ax or event.xdata is None or event.ydata is None:
            return

        # middle-click: start dragging nearest path point
        if event.button == 2:
            idx = nearest_path_index_px(
                state["path_pts"], float(event.xdata), float(event.ydata), H, DRAG_PICK_PX
            )
            if idx >= 0:
                state["dragging"] = True
                state["drag_idx"] = idx
                draw_drag_marker()
                set_text(f"Dragging point idx={idx}. Release to fix.")
            return

        # right-click: create temp node
        if event.button == 3:
            x_m, y_m = px_to_m(float(event.xdata), float(event.ydata), H)
            tid = f"tmp_{state['temp_counter']}"
            state["temp_counter"] += 1
            state["temp_nodes"][tid] = (x_m, y_m)
            draw_temp_nodes()
            set_text(f"Created temp node {tid}. Use Shift+Left-click near it to append path.")
            return

        # left-click: append by nearest node
        if event.button == 1:
            click_x = float(event.xdata)
            click_y = float(event.ydata)
            keymods = (event.key or "").lower().split("+")
            use_temp = "shift" in keymods

            tid = nearest_temp_anchor(click_x, click_y, TEMP_NODE_PICK_PX)
            gid, gd2 = nearest_graph_node_px(
                G, click_x, click_y, H, excluded_nodes=BLOCKED_INTERSECTION_NODE_IDS
            )

            choose_temp = False
            if use_temp and tid is not None:
                tx, ty = state["temp_nodes"][tid]
                tpx, tpy = m_to_px(tx, ty, H)
                td2 = (tpx - click_x) ** 2 + (tpy - click_y) ** 2
                # Shift+Left일 때만 temp 선택 허용
                if td2 <= TEMP_NODE_STICKY_PX * TEMP_NODE_STICKY_PX:
                    choose_temp = True

            if choose_temp:
                # 현재 시작 temp와 동일 노드를 다시 고른 경우에는 그래프 노드로 fallback
                if tid == state["start_anchor"] and gid is not None:
                    append_segment(gid)
                elif tid is not None:
                    append_segment(tid)
            elif gid is not None:
                append_segment(gid)

    def on_mouse_move(event):
        if not state["dragging"]:
            return
        if event.inaxes != ax or event.xdata is None or event.ydata is None:
            return
        idx = state["drag_idx"]
        if idx < 0 or idx >= len(state["path_pts"]):
            return
        x_m, y_m = px_to_m(float(event.xdata), float(event.ydata), H)
        state["path_pts"][idx] = (x_m, y_m)
        state["path_pts"] = smooth_path_local(
            state["path_pts"], idx, DRAG_SMOOTH_WINDOW, DRAG_SMOOTH_ALPHA, DRAG_SMOOTH_ITER
        )
        draw_path_xy(state["path_pts"])
        draw_drag_marker()
        state["dirty"] = True

    def on_button_release(event):
        if not state["dragging"]:
            return
        state["dragging"] = False
        draw_drag_marker()
        set_text("Point edit applied. Press 'S' to save.")

    def on_key(event):
        k = (event.key or "").lower()
        if not k:
            return
        parts = k.split("+")
        key = parts[-1]

        if key == "q":
            plt.close(fig)
            return

        if key == "r":
            state["start_anchor"] = START_NODE_ID
            state["goal_anchor"] = None
            state["full_nodes"] = [START_NODE_ID]
            state["path_pts"] = []
            state["dirty"] = False
            state["dragging"] = False
            state["drag_idx"] = -1
            state["temp_nodes"] = {}
            state["temp_counter"] = 1
            state["used_temp"] = False
            clear_path_line()
            snap_sc.set_offsets(EMPTY_OFFSETS)
            draw_temp_nodes()
            set_text("Reset.")
            draw_start_goal_markers()
            fig.canvas.draw_idle()
            return

        if key == "u":
            state["use_undirected"] = not state["use_undirected"]
            set_text(f"Undirected fallback: {state['use_undirected']}")
            return

        if key == "e":
            state["draw_edges"] = not state["draw_edges"]
            set_text(f"Edges overlay: {state['draw_edges']}")
            draw_edges_overlay()
            return

        if key == "s":
            save_current_path()
            return

        if key == "g":
            if len(state["path_pts"]) < 3:
                set_text("No path to smooth yet.")
                return
            state["path_pts"] = smooth_and_resample_for_save(state["path_pts"])
            draw_path_xy(state["path_pts"])
            state["dirty"] = True
            set_text("Applied global smooth+resample preview. Press 'S' to save.")
            return

    draw_start_goal_markers()
    draw_edges_overlay()
    draw_temp_nodes()
    set_text(
        "Ready. Left-click: append to nearest graph node (start=1 initially). "
        "Shift+Left-click: append temp node. Blocked nodes(13,74,30,115) are disabled. "
        "Right-click: add temp node. "
        "Middle-drag: move path point. 'S': save, 'G': smooth, 'R': reset."
    )

    fig.canvas.mpl_connect("button_press_event", on_button_press)
    fig.canvas.mpl_connect("motion_notify_event", on_mouse_move)
    fig.canvas.mpl_connect("button_release_event", on_button_release)
    fig.canvas.mpl_connect("key_press_event", on_key)

    plt.show()


if __name__ == "__main__":
    main()
