"""Map matching and road network topology analysis."""

from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

import networkx as nx

from trajectory_cleaner import GpsPoint, haversine_m


@dataclass
class RoadNode:
    node_id: int
    lat: float
    lon: float


@dataclass
class MatchResult:
    matched_points: List[dict]
    coverage_pct: float
    median_lateral_error_m: float
    topology_hops: int
    bearing_changes: int


def load_road_graph(graph_csv: Path) -> nx.Graph:
    graph = nx.Graph()
    nodes: Dict[int, RoadNode] = {}

    with graph_csv.open() as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split(",")
            if parts[0] == "NODE":
                node = RoadNode(int(parts[1]), float(parts[2]), float(parts[3]))
                nodes[node.node_id] = node
                graph.add_node(node.node_id, lat=node.lat, lon=node.lon)
            elif parts[0] == "EDGE":
                u, v, w = int(parts[1]), int(parts[2]), float(parts[3])
                graph.add_edge(u, v, weight=w)

    graph.graph["nodes_meta"] = nodes
    return graph


def nearest_node(nodes: Dict[int, RoadNode], lat: float, lon: float) -> Tuple[int, float]:
    best_id = -1
    best_dist = float("inf")
    for node_id, node in nodes.items():
        dist = haversine_m(lat, lon, node.lat, node.lon)
        if dist < best_dist:
            best_dist = dist
            best_id = node_id
    return best_id, best_dist


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dlon = math.radians(lon2 - lon1)
    x = math.sin(dlon) * math.cos(p2)
    y = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dlon)
    return (math.degrees(math.atan2(x, y)) + 360.0) % 360.0


def count_bearing_changes(points: List[GpsPoint], threshold_deg: float = 35.0) -> int:
    if len(points) < 3:
        return 0
    changes = 0
    prev_bearing = bearing_deg(points[0].lat, points[0].lon, points[1].lat, points[1].lon)
    for i in range(1, len(points) - 1):
        b = bearing_deg(points[i].lat, points[i].lon, points[i + 1].lat, points[i + 1].lon)
        delta = abs(b - prev_bearing)
        delta = min(delta, 360.0 - delta)
        if delta >= threshold_deg:
            changes += 1
        prev_bearing = b
    return changes


def map_match_points(points: List[GpsPoint], graph: nx.Graph, snap_threshold_m: float = 35.0) -> MatchResult:
    nodes_meta: Dict[int, RoadNode] = graph.graph["nodes_meta"]
    matched = []
    lateral_errors = []

    for point in points:
        node_id, err = nearest_node(nodes_meta, point.lat, point.lon)
        if err <= snap_threshold_m:
            node = nodes_meta[node_id]
            matched.append(
                {
                    "timestamp": point.timestamp,
                    "raw_lat": point.lat,
                    "raw_lon": point.lon,
                    "matched_node": node_id,
                    "matched_lat": node.lat,
                    "matched_lon": node.lon,
                    "lateral_error_m": round(err, 2),
                }
            )
            lateral_errors.append(err)

    node_sequence = [m["matched_node"] for m in matched]
    deduped = []
    for node in node_sequence:
        if not deduped or deduped[-1] != node:
            deduped.append(node)

    topology_hops = max(len(deduped) - 1, 0)
    coverage = 100.0 * len(matched) / max(len(points), 1)
    median_err = float(sorted(lateral_errors)[len(lateral_errors) // 2]) if lateral_errors else 0.0

    return MatchResult(
        matched_points=matched,
        coverage_pct=round(coverage, 2),
        median_lateral_error_m=round(median_err, 2),
        topology_hops=topology_hops,
        bearing_changes=count_bearing_changes(points),
    )


def shortest_path_stats(graph: nx.Graph, start_node: int, goal_node: int) -> dict:
    path = nx.dijkstra_path(graph, start_node, goal_node, weight="weight")
    length = nx.dijkstra_path_length(graph, start_node, goal_node, weight="weight")
    return {"path_nodes": path, "path_length_m": round(length, 2), "path_hops": len(path)}


def export_geojson(raw: List[GpsPoint], matched: MatchResult, out_path: Path) -> None:
    def line_feature(coords, name, color):
        return {
            "type": "Feature",
            "properties": {"name": name, "stroke": color, "stroke-width": 3},
            "geometry": {"type": "LineString", "coordinates": coords},
        }

    raw_coords = [[p.lon, p.lat] for p in raw]
    matched_coords = [[m["matched_lon"], m["matched_lat"]] for m in matched.matched_points]

    payload = {
        "type": "FeatureCollection",
        "features": [
            line_feature(raw_coords, "raw_gps", "#e74c3c"),
            line_feature(matched_coords, "matched_gps", "#2ecc71"),
        ],
    }
    out_path.write_text(json.dumps(payload, indent=2))


def write_match_csv(matched: MatchResult, out_path: Path) -> None:
    with out_path.open("w", newline="") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=[
                "timestamp",
                "raw_lat",
                "raw_lon",
                "matched_node",
                "matched_lat",
                "matched_lon",
                "lateral_error_m",
            ],
        )
        writer.writeheader()
        writer.writerows(matched.matched_points)
