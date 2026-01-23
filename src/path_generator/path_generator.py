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
# MAP_IMAGE = "src/map/bfmc/track.png"
# GRAPHML = "src/map/bfmc/track.graphml"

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
START_NODE_ID = "14"
DRAW_ALL_NODES = True
NODE_DOT_SIZE = 8

# 디버깅 옵션
USE_UNDIRECTED_FALLBACK = False   # U 키로 토글 가능
DRAW_EDGES_OVERLAY = False        # E 키로 토글 가능

# 시각화 옵션
PATH_LINE_WIDTH = 4
PATH_LINE_ALPHA = 0.9


EMPTY_OFFSETS = np.empty((0, 2), dtype=float)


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


def nearest_node(G: nx.DiGraph, x_m: float, y_m: float) -> str:
    best = None
    best_d = 1e18
    for n, data in G.nodes(data=True):
        d = dist((x_m, y_m), (data["x"], data["y"]))
        if d < best_d:
            best_d = d
            best = n
    assert best is not None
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
):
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



def main():
    # matplotlib 기본 단축키에서 's'(save) 제거 (저장창 방지)
    mpl.rcParams["keymap.save"] = []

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
        "Click: set GOAL | 'P' then click: set START | 'E': toggle edges | 'U': toggle undirected fallback\n"
        "'R': reset | 'Q': quit"
    )
    ax.imshow(img)
    ax.set_xlim([0, W - 1])
    ax.set_ylim([H - 1, 0])

    if DRAW_ALL_NODES:
        xs = [nodes_px[n][0] for n in node_ids]
        ys = [nodes_px[n][1] for n in node_ids]
        ax.scatter(xs, ys, s=NODE_DOT_SIZE)

    # Path + markers
    path_line, = ax.plot([], [], "-", linewidth=PATH_LINE_WIDTH, alpha=PATH_LINE_ALPHA, zorder=6)
    start_sc = ax.scatter([], [], s=120, marker="o", zorder=7)
    goal_sc = ax.scatter([], [], s=160, marker="X", zorder=7)
    snap_sc = ax.scatter([], [], s=180, marker="+", zorder=7)

    state = {
        "start": start_id,
        "goal": None,
        "set_start_mode": False,
        "use_undirected": USE_UNDIRECTED_FALLBACK,
        "draw_edges": DRAW_EDGES_OVERLAY,
        "edge_lines": [],
        "text": None,
    }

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
        spx = nodes_px[state["start"]]
        start_sc.set_offsets(np.array([[spx[0], spx[1]]], dtype=float))

        # GOAL
        if state["goal"] is not None:
            gpx = nodes_px[state["goal"]]
            goal_sc.set_offsets(np.array([[gpx[0], gpx[1]]], dtype=float))
        else:
            goal_sc.set_offsets(EMPTY_OFFSETS)

        fig.canvas.draw_idle()

    def draw_snap_marker():
        if state["goal"] is None:
            snap_sc.set_offsets(EMPTY_OFFSETS)
        else:
            gpx = nodes_px[state["goal"]]
            snap_sc.set_offsets(np.array([[gpx[0], gpx[1]]], dtype=float))
        fig.canvas.draw_idle()

    def clear_path_line():
        path_line.set_data([], [])
        fig.canvas.draw_idle()

    def draw_path(path_nodes: list[str] | None):
        if not path_nodes:
            path_line.set_data([], [])
            fig.canvas.draw_idle()
            return

        xs, ys = [], []
        for nid in path_nodes:
            px, py = nodes_px[nid]
            xs.append(px)
            ys.append(py)

        path_line.set_data(xs, ys)
        fig.canvas.draw_idle()

    def compute_and_draw_path():
        clear_text()
        start = state["start"]
        goal = state["goal"]

        if goal is None:
            clear_path_line()
            draw_snap_marker()
            fig.canvas.draw_idle()
            return

        draw_snap_marker()

        try:
            if nx.has_path(G, start, goal):
                # path_nodes = astar_path(G, start, goal)
                path_nodes = astar_no_uturn(
                    G, start, goal,
                    forbid_backtrack=True,
                    max_turn_deg=120.0,   # 160~175 사이로 튜닝 추천
                    turn_penalty=0.0      # 페널티 방식 쓰려면 0.2~1.0 정도부터
                )

                used = "directed(A*)"
                graph_used: nx.Graph = G
            else:
                if not state["use_undirected"]:
                    draw_path(None)
                    set_text(
                        f"No directed path: {start} -> {goal}\n"
                        f"(방향 때문에 길이 없을 수 있음)  U로 undirected 토글해서 확인해봐."
                    )
                    return

                UG = G.to_undirected()
                if not nx.has_path(UG, start, goal):
                    draw_path(None)
                    set_text(f"No path even undirected: {start} -> {goal}\n(그래프가 끊겨있음/엣지 누락 가능)")
                    return

                # path_nodes = astar_path(UG, start, goal)
                path_nodes = astar_no_uturn(UG, start, goal, forbid_backtrack=True, max_turn_deg=120.0)

                used = "undirected(A*)"
                graph_used = UG

            draw_path(path_nodes)
            total_len = path_length(graph_used, path_nodes)
            set_text(f"Start={start}  Goal={goal}  Steps={len(path_nodes)}  Len={total_len:.3f}m  ({used})")

        except nx.NetworkXNoPath:
            draw_path(None)
            set_text(f"NoPath exception: {start} -> {goal}")
        except Exception as e:
            draw_path(None)
            set_text(f"Path error: {type(e).__name__}: {e}")

        fig.canvas.draw_idle()

    def on_click(event):
        if event.inaxes != ax or event.xdata is None or event.ydata is None:
            return

        x_m, y_m = px_to_m(float(event.xdata), float(event.ydata), H)
        nid = nearest_node(G, x_m, y_m)

        if state["set_start_mode"]:
            state["start"] = nid
            state["set_start_mode"] = False
            set_text(f"START set to node {nid}")
        else:
            state["goal"] = nid
            set_text(f"GOAL set to node {nid}")

        draw_start_goal_markers()
        compute_and_draw_path()

    def on_key(event):
        k = (event.key or "").lower()

        if k == "q":
            plt.close(fig)
            return

        if k == "p":  # START 선택 모드 (s 대신)
            state["set_start_mode"] = True
            clear_path_line()
            set_text("START set mode: click on the map to set START node.")
            fig.canvas.draw_idle()
            return

        if k == "r":
            state["start"] = START_NODE_ID
            state["goal"] = None
            state["set_start_mode"] = False
            clear_path_line()
            snap_sc.set_offsets(EMPTY_OFFSETS)
            set_text("Reset.")
            draw_start_goal_markers()
            fig.canvas.draw_idle()
            return

        if k == "u":
            state["use_undirected"] = not state["use_undirected"]
            set_text(f"Undirected fallback: {state['use_undirected']}")
            if state["goal"] is not None:
                compute_and_draw_path()
            return

        if k == "e":
            state["draw_edges"] = not state["draw_edges"]
            set_text(f"Edges overlay: {state['draw_edges']}")
            draw_edges_overlay()
            return

    draw_start_goal_markers()
    draw_edges_overlay()
    set_text("Ready. Click map to set GOAL. Press 'P' then click to set START.")

    fig.canvas.mpl_connect("button_press_event", on_click)
    fig.canvas.mpl_connect("key_press_event", on_key)

    plt.show()


if __name__ == "__main__":
    main()
