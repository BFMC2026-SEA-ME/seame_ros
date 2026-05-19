"""
BFMC 전역경로 생성기 (다중 waypoint 클릭 버전)
- bfmc_track2.png (pgm 변환, 0.01m/px) + track3.graphml 사용
- 클릭할 때마다 waypoint 추가, A*로 순서대로 연결
- 'S': CSV 저장 | 'Z': 마지막 waypoint 취소 | 'R': 전체 초기화
- 'E': 엣지 오버레이 토글 | 'Q': 종료
"""
from __future__ import annotations

import csv
import math
import heapq
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
import networkx as nx
import numpy as np

# =========================
# FILES
# =========================
MAP_IMAGE = "../map/bfmc/bfmc_track2.png"
GRAPHML   = "../map/bfmc/track5.graphml"
OUTPUT_CSV = "../map/bfmc/custom_path.csv"

# =========================
# Resolution (pgm 기준 0.01 m/px)
# =========================
RESOLUTION = 0.01  # m/px

# =========================
# Settings
# =========================
DRAW_ALL_NODES  = True
NODE_DOT_SIZE   = 6
PATH_LINE_WIDTH = 3
PATH_LINE_ALPHA = 0.9

EMPTY_OFFSETS = np.empty((0, 2), dtype=float)


def dist(a, b) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def m_to_px(x_m: float, y_m: float, H: int):
    px = x_m / RESOLUTION
    py = (H - 1) - (y_m / RESOLUTION)
    return px, py


def px_to_m(px: float, py: float, H: int):
    x_m = px * RESOLUTION
    y_m = ((H - 1) - py) * RESOLUTION
    return x_m, y_m


def load_graph(path: str) -> nx.DiGraph:
    G = nx.read_graphml(path)
    if isinstance(G, (nx.MultiDiGraph, nx.MultiGraph)):
        DG = nx.DiGraph()
        DG.add_nodes_from(G.nodes(data=True))
        for u, v, _, data in G.edges(keys=True, data=True):
            if not DG.has_edge(u, v):
                DG.add_edge(u, v, **data)
        G = DG
    for n, data in G.nodes(data=True):
        data["x"] = float(data["x"])
        data["y"] = float(data["y"])
    for u, v, data in G.edges(data=True):
        if "length" in data:
            data["length"] = float(data["length"])
        else:
            a = (G.nodes[u]["x"], G.nodes[u]["y"])
            b = (G.nodes[v]["x"], G.nodes[v]["y"])
            data["length"] = dist(a, b)
    print(f"Graph loaded: {G.number_of_nodes()} nodes, {G.number_of_edges()} edges")
    return G


def nearest_node(G: nx.DiGraph, x_m: float, y_m: float) -> str:
    best, best_d = None, 1e18
    for n, data in G.nodes(data=True):
        d = dist((x_m, y_m), (data["x"], data["y"]))
        if d < best_d:
            best_d = d
            best = n
    return best


def _angle_rad(G, prev, cur, nxt) -> float:
    ax, ay = G.nodes[prev]["x"], G.nodes[prev]["y"]
    bx, by = G.nodes[cur]["x"],  G.nodes[cur]["y"]
    cx, cy = G.nodes[nxt]["x"],  G.nodes[nxt]["y"]
    v1x, v1y = bx - ax, by - ay
    v2x, v2y = cx - bx, cy - by
    n1, n2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
    if n1 < 1e-9 or n2 < 1e-9:
        return 0.0
    c = max(-1.0, min(1.0, (v1x*v2x + v1y*v2y) / (n1 * n2)))
    return math.acos(c)


def astar_no_uturn(G, start, goal, max_turn_deg=120.0):
    max_turn = math.radians(max_turn_deg)

    def h(n):
        return dist((G.nodes[n]["x"], G.nodes[n]["y"]),
                    (G.nodes[goal]["x"], G.nodes[goal]["y"]))

    pq, best, parent = [], {}, {}
    s0 = (None, start)
    heapq.heappush(pq, (h(start), 0.0, s0))
    best[s0] = 0.0
    parent[s0] = None

    while pq:
        f, g, (prev, cur) = heapq.heappop(pq)
        if best.get((prev, cur), 1e18) < g:
            continue
        if cur == goal:
            out = []
            st = (prev, cur)
            while st:
                out.append(st[1])
                st = parent[st]
            out.reverse()
            return out
        for nxt in G.successors(cur):
            if prev is not None and nxt == prev:
                continue
            if prev is not None and _angle_rad(G, prev, cur, nxt) >= max_turn:
                continue
            w = float(G.edges[cur, nxt].get("length", dist(
                (G.nodes[cur]["x"], G.nodes[cur]["y"]),
                (G.nodes[nxt]["x"], G.nodes[nxt]["y"])
            )))
            ng = g + w
            ns = (cur, nxt)
            if ng < best.get(ns, 1e18):
                best[ns] = ng
                parent[ns] = (prev, cur)
                heapq.heappush(pq, (ng + h(nxt), ng, ns))

    raise nx.NetworkXNoPath(f"No path {start} -> {goal}")


def build_full_path(G, waypoints: list[str]) -> list[str]:
    """waypoints 순서대로 A*로 연결한 전체 노드 리스트 반환"""
    if len(waypoints) < 2:
        return list(waypoints)
    full = []
    for i in range(len(waypoints) - 1):
        seg = astar_no_uturn(G, waypoints[i], waypoints[i+1])
        if i > 0:
            seg = seg[1:]  # 중복 노드 제거
        full.extend(seg)
    return full


def save_csv(G, path_nodes: list[str], out_path: str):
    rows = []
    for i, nid in enumerate(path_nodes):
        x = G.nodes[nid]["x"]
        y = G.nodes[nid]["y"]
        # yaw: 다음 노드 방향
        if i < len(path_nodes) - 1:
            nx_ = G.nodes[path_nodes[i+1]]["x"]
            ny_ = G.nodes[path_nodes[i+1]]["y"]
            yaw = math.atan2(ny_ - y, nx_ - x)
        else:
            yaw = rows[-1][2] if rows else 0.0
        rows.append((x, y, yaw, int(nid) if nid.isdigit() else -1, -1))

    with open(out_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["x", "y", "yaw", "node_id", "edge_id"])
        for r in rows:
            w.writerow([f"{r[0]:.6f}", f"{r[1]:.6f}", f"{r[2]:.6f}", r[3], r[4]])

    print(f"Saved {len(rows)} points → {out_path}")


def main():
    mpl.rcParams["keymap.save"] = []

    img = plt.imread(str(Path(MAP_IMAGE)))
    H, W = img.shape[0], img.shape[1]
    G = load_graph(str(Path(GRAPHML)))

    node_ids = sorted(G.nodes, key=lambda s: int(s) if str(s).isdigit() else s)
    nodes_px = {nid: m_to_px(G.nodes[nid]["x"], G.nodes[nid]["y"], H) for nid in node_ids}

    fig, ax = plt.subplots(figsize=(14, 9))
    ax.set_title(
        "Click: waypoint 추가  |  Z: 마지막 취소  |  R: 전체 초기화  |  S: CSV 저장  |  E: 엣지 토글  |  Q: 종료",
        fontsize=9,
    )
    ax.imshow(img)
    ax.set_xlim([0, W - 1])
    ax.set_ylim([H - 1, 0])

    if DRAW_ALL_NODES:
        xs = [nodes_px[n][0] for n in node_ids]
        ys = [nodes_px[n][1] for n in node_ids]
        ax.scatter(xs, ys, s=NODE_DOT_SIZE, c="cyan", zorder=4, alpha=0.6)

    path_line,  = ax.plot([], [], "-", color="lime", linewidth=PATH_LINE_WIDTH,
                          alpha=PATH_LINE_ALPHA, zorder=6)
    wp_sc = ax.scatter([], [], s=120, marker="o", c="red", zorder=7)
    info_text = ax.text(10, 20, "waypoint를 클릭해서 추가하세요.",
                        fontsize=9, bbox=dict(facecolor="white", alpha=0.8), zorder=10)

    state = {
        "waypoints": [],   # 클릭한 노드 id 목록
        "full_path": [],   # A*로 이은 전체 노드 목록
        "edge_lines": [],
        "draw_edges": False,
    }

    def set_text(msg):
        info_text.set_text(msg)
        fig.canvas.draw_idle()

    def redraw():
        wps = state["waypoints"]
        # waypoint 마커
        if wps:
            oxs = [nodes_px[n][0] for n in wps]
            oys = [nodes_px[n][1] for n in wps]
            wp_sc.set_offsets(np.array(list(zip(oxs, oys)), dtype=float))
        else:
            wp_sc.set_offsets(EMPTY_OFFSETS)

        # 경로
        if len(wps) >= 2:
            try:
                full = build_full_path(G, wps)
                state["full_path"] = full
                pxs = [nodes_px[n][0] for n in full]
                pys = [nodes_px[n][1] for n in full]
                path_line.set_data(pxs, pys)
                total_len = sum(
                    dist((G.nodes[full[i]]["x"], G.nodes[full[i]]["y"]),
                         (G.nodes[full[i+1]]["x"], G.nodes[full[i+1]]["y"]))
                    for i in range(len(full)-1)
                )
                set_text(f"waypoints: {wps}  |  총 {len(full)} pts  |  {total_len:.2f} m")
            except Exception as e:
                set_text(f"경로 오류: {e}")
                path_line.set_data([], [])
        else:
            path_line.set_data([], [])
            state["full_path"] = []
            set_text(f"waypoints: {wps}  (2개 이상 클릭하면 경로 표시)")

        fig.canvas.draw_idle()

    def toggle_edges():
        for ln in state["edge_lines"]:
            ln.remove()
        state["edge_lines"].clear()
        state["draw_edges"] = not state["draw_edges"]
        if state["draw_edges"]:
            for u, v in G.edges():
                p1, p2 = nodes_px[u], nodes_px[v]
                (ln,) = ax.plot([p1[0], p2[0]], [p1[1], p2[1]],
                                linewidth=0.5, alpha=0.3, color="yellow", zorder=3)
                state["edge_lines"].append(ln)
        fig.canvas.draw_idle()

    def on_click(event):
        if event.inaxes != ax or event.xdata is None:
            return
        x_m, y_m = px_to_m(float(event.xdata), float(event.ydata), H)
        nid = nearest_node(G, x_m, y_m)
        state["waypoints"].append(nid)
        redraw()

    def on_key(event):
        k = (event.key or "").lower()
        if k == "q":
            plt.close(fig)
        elif k == "z":  # 마지막 waypoint 취소
            if state["waypoints"]:
                removed = state["waypoints"].pop()
                set_text(f"waypoint {removed} 취소")
                redraw()
        elif k == "r":  # 전체 초기화
            state["waypoints"].clear()
            state["full_path"].clear()
            redraw()
        elif k == "s":  # CSV 저장
            if len(state["full_path"]) < 2:
                set_text("저장할 경로가 없습니다. 먼저 waypoint를 2개 이상 클릭하세요.")
                return
            save_csv(G, state["full_path"], OUTPUT_CSV)
            set_text(f"저장 완료 → {OUTPUT_CSV}  ({len(state['full_path'])} pts)")
            fig.canvas.draw_idle()
        elif k == "e":
            toggle_edges()

    fig.canvas.mpl_connect("button_press_event", on_click)
    fig.canvas.mpl_connect("key_press_event", on_key)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
