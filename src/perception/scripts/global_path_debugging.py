#!/usr/bin/env python3
# coding: utf-8

import math
import heapq
import xml.etree.ElementTree as ET
import copy
import re
from pathlib import Path

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Path as NavPath
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Int32MultiArray
from ament_index_python.packages import get_package_share_directory


class GraphPathPublisher(Node):
    def __init__(self):
        super().__init__('graph_path_publisher')

        def _default_graph_path() -> str:
            for pkg in ("perception", "lab_test"):
                try:
                    share_dir = get_package_share_directory(pkg)
                except Exception:
                    continue
                candidate = Path(share_dir) / 'maps' / 'lab_track_v1.graphml'
                if candidate.exists():
                    return str(candidate)
            # fallback for workspace-only runs
            return str(
                (Path(__file__).resolve().parents[3] / 'src' / 'map' / 'lab' / 'lab_track_v1.graphml')
            )

        default_graph_path = _default_graph_path()

        # ===== 파라미터 =====
        self.declare_parameter(
            'file_path',
            default_graph_path
        )
        self.declare_parameter('start_node', '1')
        # self.declare_parameter('start_node', '139')
        # self.declare_parameter('goal_node', '243')  # 필요에 따라 바꾸기
        self.declare_parameter('goal_node', '12')  # 필요에 따라 바꾸기
        # 꼭 지나야 하는 노드들 (예: ['120', '205'] 또는 "120,205")
        # self.declare_parameter('must_pass_nodes', ['261', '54', '56','317','318','368','363',
                                                #    '386','343','399','404','425','419',
                                                #    '434','82','156','172','8','93',
                                                #    '80','6','31','25','121','27',
                                                #    '29','116','127','130','71','185',
                                                #    '42','198','288','226','228','239']) #packman node

        # self.declare_parameter('must_pass_nodes', ['379'])
        self.declare_parameter('must_pass_nodes', ['29','55','73'])

        # MPC용 dense path에서 샘플 간 거리 (m)
        # 값이 작을수록 더 촘촘하고 부드러운 path
        self.declare_parameter('mpc_resolution', 0.03)
        self.declare_parameter('publish_graph_markers', True)
        self.declare_parameter('publish_rate_hz', 10.0)

        self.file_path = self.get_parameter('file_path').value
        self.start_node = self.get_parameter('start_node').value
        self.goal_node = self.get_parameter('goal_node').value
        self.must_pass_nodes = self.normalize_must_pass_nodes(
            self.get_parameter('must_pass_nodes').value
        )
        self.mpc_resolution = float(self.get_parameter('mpc_resolution').value)
        self.publish_graph_markers = bool(
            self.get_parameter('publish_graph_markers').value
        )
        self.publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)

        # 전체 Path publisher (MPC에서 보는 path)
        self.path_pub = self.create_publisher(NavPath, 'track_path', 10)
        self.edge_ids_pub = self.create_publisher(
            Int32MultiArray, 'track_path_edge_ids', 10
        )
        self.node_ids_pub = self.create_publisher(
            Int32MultiArray, 'track_path_node_ids', 10
        )

        # lane을 강하게 쓸 구간만 따로 모은 Path publisher
        self.lane_strong_pub = self.create_publisher(
            NavPath, 'track_path_lane_strong', 10
        )
        self.marker_pub = self.create_publisher(MarkerArray, 'graph_markers', 1)

        # Path 데이터 저장 (dense 기준)
        self.path_waypoints = []      # [(x, y, yaw), ...]
        self.path_node_ids = []       # 그래프 상 노드 시퀀스
        self.path_edges = []          # [(src, dst)]
        self.path_edge_ids = []       # dense path 기준 edge_id 시퀀스
        self.path_node_ids_dense = []  # dense path 기준 node_id 시퀀스
        self.edge_id_map = {}
        self._next_edge_id = 0

        # 🔥 lane을 강하게 쓸 노드 ID 구간 (GraphML node id 기준)
        self.lane_strong_node_ids = set()
        for nid in range(244, 249):   # 244~248
            self.lane_strong_node_ids.add(str(nid))
        for nid in range(271, 289):   # 271~288
            self.lane_strong_node_ids.add(str(nid))

        self.get_logger().info(
            f"Lane-strong node IDs: {sorted(list(self.lane_strong_node_ids))}"
        )

        # Path 생성
        self.path_msg, self.lane_strong_path = self.build_path()
        self.graph_markers = None

        if self.path_msg is None:
            self.get_logger().error("Path build failed. No publishing will happen.")
        else:
            self.get_logger().info(
                f"Dense path built with {len(self.path_msg.poses)} poses "
                f"from {self.start_node} to {self.goal_node}. "
                "Will publish periodically on 'track_path'."
            )
            if self.lane_strong_path is not None:
                self.get_logger().info(
                    f"Lane-strong path has {len(self.lane_strong_path.poses)} poses."
                )
            if self.publish_graph_markers:
                self.graph_markers = self.build_graph_markers()

            # 🔁 publish_rate_hz 기준으로 퍼블리시
            timer_period = 1.0 / max(1.0, self.publish_rate_hz)
            self.timer = self.create_timer(timer_period, self.timer_callback)

    # ---------------- 타이머: Path 주기적으로 발행 ----------------
    def timer_callback(self):
        if self.path_msg is None:
            return

        now = self.get_clock().now().to_msg()

        # 전체 dense path
        self.path_msg.header.stamp = now
        self.path_pub.publish(self.path_msg)
        if self.path_edge_ids and len(self.path_edge_ids) == len(self.path_msg.poses):
            edge_ids_msg = Int32MultiArray()
            edge_ids_msg.data = list(self.path_edge_ids)
            self.edge_ids_pub.publish(edge_ids_msg)
        if (
            self.path_node_ids_dense
            and len(self.path_node_ids_dense) == len(self.path_msg.poses)
        ):
            node_ids_msg = Int32MultiArray()
            node_ids_msg.data = list(self.path_node_ids_dense)
            self.node_ids_pub.publish(node_ids_msg)

        # lane-strong 구간 path
        if self.lane_strong_path is not None:
            self.lane_strong_path.header.stamp = now
            self.lane_strong_pub.publish(self.lane_strong_path)
        if self.publish_graph_markers and self.graph_markers is not None:
            for m in self.graph_markers.markers:
                m.header.stamp = now
            self.marker_pub.publish(self.graph_markers)

    # ---------------- Path 생성 ----------------
    def build_path(self):
        # GraphML 읽기
        try:
            tree = ET.parse(self.file_path)
            root = tree.getroot()
        except Exception as e:
            self.get_logger().error(f"Failed to parse GraphML file: {e}")
            return None, None

        nodes_data = self.extract_nodes_data(root)          # [(id, x, y), ...]
        edges_all, edges_true, edge_id_map = self.extract_edges_data(root)
        self.edge_id_map = edge_id_map
        self._next_edge_id = max(edge_id_map.values(), default=-1) + 1

        # id -> (x, y) 매핑
        self.node_pos = {nid: (x, y) for nid, x, y in nodes_data}
        if not self.node_pos:
            self.get_logger().error("No nodes parsed from GraphML.")
            return None, None

        # 🔴 d2는 지금은 무시하고, 그래프 전체 edge 사용
        edges_use = edges_all
        if not edges_use:
            self.get_logger().error("No edges parsed from GraphML.")
            return None, None

        # adjacency list 구성 (단방향, 필요시 양방향으로 변경 가능)
        adj = {}
        for src, tgt, _ in edges_use:
            adj.setdefault(src, []).append(tgt)
            adj.setdefault(tgt, [])
            # adj.setdefault(tgt, []).append(src)

        if not adj:
            self.get_logger().error("Adjacency list is empty. Cannot build path.")
            return None, None

        # 시작/목표/필수 노드 존재 여부 체크
        if self.start_node not in adj:
            self.get_logger().error(
                f"Start node {self.start_node} not found in adjacency."
            )
            sample_keys = list(adj.keys())[:10]
            self.get_logger().info(f"Adjacency sample keys: {sample_keys}")
            return None, None

        if self.goal_node not in adj:
            self.get_logger().error(
                f"Goal node {self.goal_node} not found in adjacency."
            )
            sample_keys = list(adj.keys())[:10]
            self.get_logger().info(f"Adjacency sample keys: {sample_keys}")
            return None, None

        for nid in self.must_pass_nodes:
            if nid not in adj:
                self.get_logger().error(
                    f"Must-pass node {nid} not found in adjacency."
                )
                return None, None

        ordered_must_pass = self.order_must_pass_nodes_greedy(
            adj, self.start_node, self.must_pass_nodes
        )
        if ordered_must_pass is None:
            self.get_logger().error(
                "Could not order must-pass nodes (unreachable node found)."
            )
            return None, None

        self.get_logger().info(
            f"Running shortest path from {self.start_node} "
            f"via {ordered_must_pass} to {self.goal_node}."
        )

        # ===== Dijkstra (edge weight=1, 사실상 BFS) =====
        ordered_nodes = [self.start_node] + ordered_must_pass + [self.goal_node]
        node_path = []
        for i in range(len(ordered_nodes) - 1):
            seg_start = ordered_nodes[i]
            seg_goal = ordered_nodes[i + 1]
            seg_path = self.shortest_path(adj, seg_start, seg_goal)
            if seg_path is None or len(seg_path) == 0:
                self.get_logger().error(
                    f"No path found from {seg_start} to {seg_goal}."
                )
                return None, None
            if node_path and seg_path[0] == node_path[-1]:
                node_path.extend(seg_path[1:])
            else:
                node_path.extend(seg_path)
        if node_path is None or len(node_path) == 0:
            self.get_logger().error(
                f"No path found from {self.start_node} to {self.goal_node}."
            )
            return None, None

        self.get_logger().info(
            f"Shortest path length (nodes) = {len(node_path)}"
        )

        self.path_node_ids = node_path
        self.path_edges = list(zip(node_path[:-1], node_path[1:]))
        seg_edge_ids = [self.get_edge_id_for_pair(e) for e in self.path_edges]

        # ===== 원래 node 기반 좌표 배열 만들기 =====
        coords = []   # [(nid, x, y), ...]
        for nid in node_path:
            if nid not in self.node_pos:
                self.get_logger().warn(f"Node id {nid} has no position. Skipping.")
                continue
            coords.append((nid, *self.node_pos[nid]))

        if not coords:
            self.get_logger().error("No valid nodes with positions found on path.")
            return None, None

        # ===== MPC용 dense path (Cubic Hermite spline 기반) 생성 =====
        dense_x, dense_y, dense_strong_flags, dense_edge_ids, dense_node_ids = (
            self.build_dense_path_from_coords(coords, seg_edge_ids)
        )

        if not dense_x:
            self.get_logger().error("Dense path is empty after resampling.")
            return None, None

        # yaw 계산 (dense path 기준)
        yaws = []
        for i in range(len(dense_x) - 1):
            dx = dense_x[i + 1] - dense_x[i]
            dy = dense_y[i + 1] - dense_y[i]
            yaws.append(math.atan2(dy, dx))
        if yaws:
            yaws.append(yaws[-1])
        else:
            yaws.append(0.0)

        # ===== nav_msgs/Path 생성 =====
        path_msg = NavPath()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()

        lane_strong_path = NavPath()
        lane_strong_path.header.frame_id = 'map'
        lane_strong_path.header.stamp = path_msg.header.stamp

        self.path_waypoints = []
        self.path_edge_ids = []
        self.path_node_ids_dense = []

        for idx, (x, y, yaw, is_strong, edge_id, node_id) in enumerate(
            zip(
                dense_x,
                dense_y,
                yaws,
                dense_strong_flags,
                dense_edge_ids,
                dense_node_ids,
            )
        ):
            self.path_waypoints.append((x, y, yaw))
            self.path_edge_ids.append(edge_id)
            self.path_node_ids_dense.append(node_id)

            pose = PoseStamped()
            pose.header.frame_id = path_msg.header.frame_id
            pose.header.stamp.sec = 0
            pose.header.stamp.nanosec = idx  # dense path index

            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0

            qz = math.sin(yaw / 2.0)
            qw = math.cos(yaw / 2.0)
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw

            path_msg.poses.append(pose)

            # lane 변경 가능 구간으로 바꾸면 될 것 같음
            if is_strong:
                lane_strong_path.poses.append(copy.deepcopy(pose))

        if not path_msg.poses:
            self.get_logger().error("Path has no poses after building. Check GraphML.")
            return None, None
        if len(self.path_edge_ids) != len(path_msg.poses):
            self.get_logger().error(
                "Edge ID list length mismatch with path poses."
            )

        self.get_logger().info(
            f"Built dense waypoint list with {len(self.path_waypoints)} entries. "
            f"First waypoint: {self.path_waypoints[0]} | "
            f"Last waypoint: {self.path_waypoints[-1]}"
        )
        self.get_logger().info(f"path edges: {self.path_edges[:10]} ...")
        self.get_logger().info(
            f"Lane-strong dense pose count: {len(lane_strong_path.poses)}"
        )
        # 디버그용: lane-strong path 안의 일부 index 출력
        sample_indices = [
            p.header.stamp.nanosec for p in lane_strong_path.poses[:10]
        ]
        self.get_logger().info(
            f"Lane-strong sample indices (dense idx): {sample_indices}"
        )

        return path_msg, lane_strong_path

    # ---------------- dense path 생성 (Cubic Hermite spline) ----------------
    def build_dense_path_from_coords(self, coords, seg_edge_ids):
        """
        coords: [(nid, x, y), ...]
        mpc_resolution 간격으로 Cubic Hermite spline 기반 dense path 생성.
        각 점이 lane-strong 구간인지 여부도 함께 반환.
        """
        ds = self.mpc_resolution

        n = len(coords)
        if n == 0:
            return [], [], [], [], []

        node_ids = [c[0] for c in coords]
        xs = [c[1] for c in coords]
        ys = [c[2] for c in coords]

        # ---- 각 노드에서의 접선 (tx, ty) 계산 (Catmull-Rom 스타일) ----
        tx = []
        ty = []
        for i in range(n):
            if i == 0:
                dx = xs[1] - xs[0]
                dy = ys[1] - ys[0]
            elif i == n - 1:
                dx = xs[-1] - xs[-2]
                dy = ys[-1] - ys[-2]
            else:
                dx = 0.5 * (xs[i + 1] - xs[i - 1])
                dy = 0.5 * (ys[i + 1] - ys[i - 1])
            tx.append(dx)
            ty.append(dy)

        dense_x = []
        dense_y = []
        dense_strong_flags = []
        dense_edge_ids = []
        dense_node_ids = []

        # 노드가 하나뿐이면 그대로 반환
        if n == 1:
            dense_x.append(xs[0])
            dense_y.append(ys[0])
            dense_strong_flags.append(node_ids[0] in self.lane_strong_node_ids)
            dense_edge_ids.append(-1)
            dense_node_ids.append(self._to_int_id(node_ids[0]))
            return dense_x, dense_y, dense_strong_flags, dense_edge_ids, dense_node_ids

        # ---- 각 세그먼트마다 Cubic Hermite spline으로 샘플링 ----
        for i in range(n - 1):
            nid1 = node_ids[i]
            nid2 = node_ids[i + 1]
            edge_id = seg_edge_ids[i] if i < len(seg_edge_ids) else -1
            node_id_1 = self._to_int_id(nid1)
            node_id_2 = self._to_int_id(nid2)

            x0, y0 = xs[i], ys[i]
            x1, y1 = xs[i + 1], ys[i + 1]
            mx0, my0 = tx[i], ty[i]
            mx1, my1 = tx[i + 1], ty[i + 1]

            dx_seg = x1 - x0
            dy_seg = y1 - y0
            seg_len = math.hypot(dx_seg, dy_seg)
            if seg_len < 1e-6:
                continue

            # 이 세그먼트가 lane-strong 영역인지:
            seg_strong = (
                (nid1 in self.lane_strong_node_ids)
                or (nid2 in self.lane_strong_node_ids)
            )
            # 세그먼트를 ds 간격으로 나눔
            n_steps = max(1, int(seg_len / ds))

            for k in range(n_steps + 1):
                t = k / n_steps  # 0.0 ~ 1.0

                # Cubic Hermite basis functions
                t2 = t * t
                t3 = t2 * t
                h00 = 2.0 * t3 - 3.0 * t2 + 1.0
                h10 = t3 - 2.0 * t2 + t
                h01 = -2.0 * t3 + 3.0 * t2
                h11 = t3 - t2

                x = h00 * x0 + h10 * mx0 + h01 * x1 + h11 * mx1
                y = h00 * y0 + h10 * my0 + h01 * y1 + h11 * my1

                # 세그먼트 경계 중복 방지: 첫 세그먼트 제외,
                # 이후 세그먼트의 k == 0 은 이전 세그먼트 마지막 점과 동일하므로 스킵
                if i > 0 and k == 0:
                    continue

                dense_x.append(x)
                dense_y.append(y)
                dense_strong_flags.append(seg_strong)
                dense_edge_ids.append(edge_id)
                dense_node_ids.append(node_id_1 if t <= 0.5 else node_id_2)

        # 마지막 노드가 혹시 안 들어갔으면 추가(안전용)
        last_nid = node_ids[-1]
        lx = xs[-1]
        ly = ys[-1]
        if (not dense_x) or (abs(dense_x[-1] - lx) > 1e-6 or abs(dense_y[-1] - ly) > 1e-6):
            dense_x.append(lx)
            dense_y.append(ly)
            dense_strong_flags.append(last_nid in self.lane_strong_node_ids)
            dense_edge_ids.append(seg_edge_ids[-1] if seg_edge_ids else -1)
            dense_node_ids.append(self._to_int_id(last_nid))

        return dense_x, dense_y, dense_strong_flags, dense_edge_ids, dense_node_ids

    def _to_int_id(self, node_id):
        try:
            return int(node_id)
        except (TypeError, ValueError):
            return -1

    # ---------------- 노드 파싱 ----------------
    def extract_nodes_data(self, root):
        nodes_data = []
        ns = {'g': 'http://graphml.graphdrawing.org/xmlns'}

        for node in root.findall(".//g:node", ns):
            node_id = node.get('id')
            d0 = None
            d1 = None
            for data in node:
                key = data.get('key')
                if key == 'd0':
                    d0 = float(data.text)
                elif key == 'd1':
                    d1 = float(data.text)
            if d0 is not None and d1 is not None:
                nodes_data.append((node_id, d0, d1))
        return nodes_data

    # ---------------- 엣지 파싱 ----------------
    def extract_edges_data(self, root):
        """
        GraphML에서 edge 전체를 읽고:
        - d2 값은 일단 읽어두기만 하고, path 생성에는 사용하지 않는다.
        """
        edges_data = []
        edges_data_true = []
        edge_id_map = {}
        ns = {'g': 'http://graphml.graphdrawing.org/xmlns'}

        for idx, edge in enumerate(root.findall(".//g:edge", ns)):
            source_id = edge.get('source')
            target_id = edge.get('target')

            data_d2 = edge.find("g:data[@key='d2']", ns)
            d2_value = (data_d2 is not None and data_d2.text == 'True')

            if d2_value:
                edges_data_true.append((source_id, target_id, d2_value))

            edges_data.append((source_id, target_id, d2_value))

            edge_id_map[(source_id, target_id)] = idx

        return edges_data, edges_data_true, edge_id_map

    def get_edge_id_for_pair(self, edge_pair):
        edge_id = self.edge_id_map.get(edge_pair)
        if edge_id is None:
            edge_id = self._next_edge_id
            self.edge_id_map[edge_pair] = edge_id
            self._next_edge_id += 1
        return edge_id

    # ---------------- Dijkstra: 최단 노드 시퀀스 ----------------
    def shortest_path(self, adj, start, goal):
        """
        adj: {node_id: [neighbor_id, ...]}
        start, goal: node_id (string)
        return: [start, ..., goal] 혹은 None
        """
        dist = {nid: float('inf') for nid in adj.keys()}
        prev = {nid: None for nid in adj.keys()}
        dist[start] = 0.0

        pq = [(0.0, start)]  # (cost, node_id)

        while pq:
            cur_d, u = heapq.heappop(pq)
            if cur_d > dist[u]:
                continue
            if u == goal:
                break

            for v in adj.get(u, []):
                nd = cur_d + 1.0   # 모든 edge 가중치 1
                if nd < dist.get(v, float('inf')):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))

        if dist.get(goal, float('inf')) == float('inf'):
            return None

        path_ids = []
        cur = goal
        while cur is not None:
            path_ids.append(cur)
            cur = prev[cur]
        path_ids.reverse()
        return path_ids

    def order_must_pass_nodes_greedy(self, adj, start, must_pass_nodes):
        remaining = list(must_pass_nodes)
        ordered = []
        current = start

        while remaining:
            best_nid = None
            best_len = None
            for nid in remaining:
                path = self.shortest_path(adj, current, nid)
                if path is None:
                    continue
                plen = len(path)
                if best_len is None or plen < best_len:
                    best_len = plen
                    best_nid = nid
            if best_nid is None:
                return None
            ordered.append(best_nid)
            current = best_nid
            remaining.remove(best_nid)

        return ordered

    def normalize_must_pass_nodes(self, value):
        if value is None:
            return []
        if isinstance(value, str):
            tokens = [t for t in re.split(r"[,\s]+", value) if t]
            return [str(t) for t in tokens]
        if isinstance(value, (list, tuple)):
            return [str(v) for v in value if str(v)]
        return [str(value)]

    def build_graph_markers(self):
        if not self.path_node_ids or not self.path_edges:
            return None
        if not hasattr(self, 'node_pos') or not self.node_pos:
            return None

        marker_array = MarkerArray()
        now = self.get_clock().now().to_msg()

        # Edge lines for the path
        edge_marker = Marker()
        edge_marker.header.frame_id = 'map'
        edge_marker.header.stamp = now
        edge_marker.ns = 'path_edges'
        edge_marker.id = 0
        edge_marker.type = Marker.LINE_LIST
        edge_marker.action = Marker.ADD
        edge_marker.scale.x = 0.03
        edge_marker.color.r = 0.1
        edge_marker.color.g = 0.9
        edge_marker.color.b = 0.2
        edge_marker.color.a = 0.9

        for src, dst in self.path_edges:
            if src not in self.node_pos or dst not in self.node_pos:
                continue
            sx, sy = self.node_pos[src]
            dx, dy = self.node_pos[dst]
            edge_marker.points.append(Point(x=sx, y=sy, z=0.1))
            edge_marker.points.append(Point(x=dx, y=dy, z=0.1))

        marker_array.markers.append(edge_marker)

        # Node ID text markers
        marker_id = 1
        for nid in self.path_node_ids:
            if nid not in self.node_pos:
                continue
            x, y = self.node_pos[nid]

            text_marker = Marker()
            text_marker.header.frame_id = 'map'
            text_marker.header.stamp = now
            text_marker.ns = 'path_nodes_text'
            text_marker.id = marker_id
            marker_id += 1
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position.x = x
            text_marker.pose.position.y = y
            text_marker.pose.position.z = 0.2
            text_marker.scale.z = 0.18
            text_marker.color.r = 1.0
            text_marker.color.g = 0.9
            text_marker.color.b = 0.1
            text_marker.color.a = 1.0
            text_marker.text = str(nid)

            marker_array.markers.append(text_marker)

        return marker_array

def main(args=None):
    rclpy.init(args=args)
    node = GraphPathPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
