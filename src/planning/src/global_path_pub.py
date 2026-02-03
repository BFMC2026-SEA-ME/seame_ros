#!/usr/bin/env python3
from __future__ import annotations

import math
from pathlib import Path
from typing import List, Tuple, Optional

import networkx as nx
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path as NavPath
from geometry_msgs.msg import PoseStamped

# ============================================================
# ✅ CONFIG: 여기만 수정하면 됨
# ============================================================
GRAPHML_PATH = "/home/team1/cmh/seame_ros/src/map/lab/lab_track_v1.graphml"  # TODO: 절대경로로 수정
FRAME_ID = "global"            # Path 메시지의 frame_id

START_NODE_ID = "1"
GOAL_NODE_ID = "167"          # 목적지 노드 번호(문자열로)

RESAMPLE_DS = 0.10            # [m] 0이면 리샘플링 끔
PUBLISH_RATE_HZ = 2.0         # Path 재발행 주기(스탬프 갱신용)
LATCHED_LIKE = True           # goal 바뀌기 전까진 재계산 안 함
TOPIC_NAME = "/global_path"   # 퍼블리시 토픽
# ============================================================


def dist(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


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

    return G


def astar_path(G: nx.Graph, start: str, goal: str) -> List[str]:
    def h(u: str, v: str) -> float:
        return dist(
            (G.nodes[u]["x"], G.nodes[u]["y"]),
            (G.nodes[v]["x"], G.nodes[v]["y"]),
        )
    return nx.astar_path(G, start, goal, heuristic=h, weight="length")


def resample_polyline(points: List[Tuple[float, float]], ds: float) -> List[Tuple[float, float]]:
    """등간격 리샘플링(컨트롤러 안정성↑). ds<=0이면 원본 반환."""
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


class GraphMLGlobalPathPublisher(Node):
    def __init__(self):
        super().__init__("graphml_global_path_publisher")

        # --- validate ---
        if not GRAPHML_PATH:
            raise RuntimeError("GRAPHML_PATH is empty")
        if not Path(GRAPHML_PATH).exists():
            raise FileNotFoundError(GRAPHML_PATH)

        # --- load graph ---
        self.G = load_graph(GRAPHML_PATH)

        if START_NODE_ID not in self.G.nodes:
            raise RuntimeError(f"START_NODE_ID={START_NODE_ID} not in graph nodes")
        if GOAL_NODE_ID not in self.G.nodes:
            raise RuntimeError(f"GOAL_NODE_ID={GOAL_NODE_ID} not in graph nodes")

        self.start = START_NODE_ID
        self.goal = GOAL_NODE_ID

        self.get_logger().info(
            f"Loaded graphml: {GRAPHML_PATH} | nodes={self.G.number_of_nodes()} edges={self.G.number_of_edges()}"
        )
        self.get_logger().info(
            f"Config: start={self.start}, goal={self.goal}, frame={FRAME_ID}, ds={RESAMPLE_DS}, topic={TOPIC_NAME}"
        )

        self.pub = self.create_publisher(NavPath, TOPIC_NAME, 10)

        self._cached_path: Optional[NavPath] = None
        self._built_once = False

        period = 1.0 / max(0.1, PUBLISH_RATE_HZ)
        self.timer = self.create_timer(period, self.on_timer)

    def build_path_msg(self) -> NavPath:
        node_list = astar_path(self.G, self.start, self.goal)
        pts = [(self.G.nodes[n]["x"], self.G.nodes[n]["y"]) for n in node_list]
        pts = resample_polyline(pts, RESAMPLE_DS)

        msg = NavPath()
        msg.header.frame_id = FRAME_ID
        msg.header.stamp = self.get_clock().now().to_msg()

        for x, y in pts:
            ps = PoseStamped()
            ps.header.frame_id = FRAME_ID
            ps.header.stamp = msg.header.stamp
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = 0.0
            ps.pose.orientation.w = 1.0  # pure pursuit에 필수 아님
            msg.poses.append(ps)

        return msg

    def on_timer(self):
        # 한 번만 만들고(혹은 LATCHED_LIKE=False면 매번 새로), 계속 publish
        if (not self._built_once) or (not LATCHED_LIKE) or (self._cached_path is None):
            try:
                self._cached_path = self.build_path_msg()
                self._built_once = True
                self.get_logger().info(f"Built path poses={len(self._cached_path.poses)}")
            except Exception as e:
                self.get_logger().error(f"Path build failed: {type(e).__name__}: {e}")
                return

        # stamp 갱신
        now = self.get_clock().now().to_msg()
        self._cached_path.header.stamp = now
        for ps in self._cached_path.poses:
            ps.header.stamp = now

        self.pub.publish(self._cached_path)


def main():
    rclpy.init()
    node = GraphMLGlobalPathPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
