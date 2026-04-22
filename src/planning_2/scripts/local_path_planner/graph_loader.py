#!/usr/bin/env python3
# coding: utf-8

import xml.etree.ElementTree as ET
from typing import Dict, List, Tuple

NodePos = Dict[int, Tuple[float, float]]
EdgePair = Tuple[int, int]
Section = Tuple[int, int, int, int, bool]


def load_graph(file_path: str):
    try:
        tree = ET.parse(file_path)
        root = tree.getroot()
    except Exception as exc:
        raise RuntimeError(f"Failed to parse GraphML file: {exc}") from exc

    nodes: NodePos = {}
    edges: List[EdgePair] = []
    ns = {"g": "http://graphml.graphdrawing.org/xmlns"}

    for node in root.findall(".//g:node", ns):
        node_id = node.get("id")
        d0, d1 = None, None
        for data in node:
            key = data.get("key")
            if key == "d0":
                d0 = float(data.text)
            elif key == "d1":
                d1 = float(data.text)
        if node_id is not None and d0 is not None and d1 is not None:
            nodes[int(node_id)] = (d0, d1)

    for edge in root.findall(".//g:edge", ns):
        src, dst = edge.get("source"), edge.get("target")
        try:
            edges.append((int(src), int(dst)))
        except Exception:
            continue

    return nodes, edges


def build_adjacency(edges: List[EdgePair], bidirectional: bool):
    adj = {}
    for src, dst in edges:
        adj.setdefault(src, []).append(dst)
        if bidirectional:
            adj.setdefault(dst, []).append(src)
        else:
            adj.setdefault(dst, [])
    return adj


def build_section_index(sections: List[Section]):
    mapping = {}
    for section in sections:
        s_min, s_max, _, _, _ = section
        for nid in range(int(s_min), int(s_max) + 1):
            if nid not in mapping:
                mapping[nid] = section
    return mapping


def build_dst_nodes_cache(node_pos: NodePos, sections: List[Section]):
    cache = {}
    for section in sections:
        _, _, dst_min, dst_max, _ = section
        cache[section] = [
            nid for nid in node_pos.keys() if dst_min <= nid <= dst_max
        ]
    return cache
