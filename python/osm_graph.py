"""OpenStreetMap road graph download and export for map matching."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Tuple

import networkx as nx
import osmnx as ox

from trajectory_cleaner import GpsPoint, haversine_m


def bbox_from_points(points: List[GpsPoint], buffer_deg: float = 0.01) -> tuple[float, float, float, float]:
    lats = [p.lat for p in points]
    lons = [p.lon for p in points]
    return max(lats) + buffer_deg, min(lats) - buffer_deg, max(lons) + buffer_deg, min(lons) - buffer_deg


def fetch_drive_graph(points: List[GpsPoint]) -> nx.MultiDiGraph:
    north, south, east, west = bbox_from_points(points)
    return ox.graph_from_bbox(bbox=(west, south, east, north), network_type="drive", simplify=True)


def export_graph_csv(graph: nx.MultiDiGraph, out_path: Path) -> dict[int, int]:
    """Export undirected weighted graph with compact integer node ids for C++."""
    id_map = {}
    reverse_map = {}
    next_id = 1
    lines = ["# type,id,lat_or_to,weight_m"]

    for node, data in graph.nodes(data=True):
        node_key = int(node)
        id_map[node_key] = next_id
        reverse_map[next_id] = node_key
        lines.append(f"NODE,{next_id},{data['y']},{data['x']}")
        next_id += 1

    seen = set()
    for u, v, data in graph.edges(data=True):
        mapped = tuple(sorted((id_map[int(u)], id_map[int(v)])))
        if mapped in seen:
            continue
        seen.add(mapped)
        weight = float(
            data.get(
                "length",
                haversine_m(graph.nodes[u]["y"], graph.nodes[u]["x"], graph.nodes[v]["y"], graph.nodes[v]["x"]),
            )
        )
        lines.append(f"EDGE,{mapped[0]},{mapped[1]},{weight:.2f}")

    out_path.write_text("\n".join(lines) + "\n")
    return id_map


def map_match_osm(points: List[GpsPoint], graph: nx.MultiDiGraph, snap_threshold_m: float = 40.0):
    """Snap GPS points to nearest OSM road nodes."""
    lons = [p.lon for p in points]
    lats = [p.lat for p in points]
    nearest = ox.nearest_nodes(graph, X=lons, Y=lats)

    matched = []
    lateral_errors = []
    for point, node_id in zip(points, nearest):
        node = graph.nodes[node_id]
        err = haversine_m(point.lat, point.lon, node["y"], node["x"])
        if err <= snap_threshold_m:
            matched.append(
                {
                    "timestamp": point.timestamp,
                    "raw_lat": point.lat,
                    "raw_lon": point.lon,
                    "matched_node": int(node_id),
                    "matched_lat": node["y"],
                    "matched_lon": node["x"],
                    "lateral_error_m": round(err, 2),
                }
            )
            lateral_errors.append(err)

    node_sequence = [m["matched_node"] for m in matched]
    deduped = []
    for node in node_sequence:
        if not deduped or deduped[-1] != node:
            deduped.append(node)

    coverage = 100.0 * len(matched) / max(len(points), 1)
    median_err = float(sorted(lateral_errors)[len(lateral_errors) // 2]) if lateral_errors else 0.0

    return {
        "matched_points": matched,
        "coverage_pct": round(coverage, 2),
        "median_lateral_error_m": round(median_err, 2),
        "topology_hops": max(len(deduped) - 1, 0),
        "bearing_changes": _count_bearing_changes(points),
        "deduped_nodes": deduped,
    }


def _count_bearing_changes(points: List[GpsPoint], threshold_deg: float = 35.0) -> int:
    if len(points) < 3:
        return 0
    changes = 0
    prev = _bearing(points[0].lat, points[0].lon, points[1].lat, points[1].lon)
    for i in range(1, len(points) - 1):
        b = _bearing(points[i].lat, points[i].lon, points[i + 1].lat, points[i + 1].lon)
        delta = abs(b - prev)
        delta = min(delta, 360.0 - delta)
        if delta >= threshold_deg:
            changes += 1
        prev = b
    return changes


def _bearing(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dlon = math.radians(lon2 - lon1)
    x = math.sin(dlon) * math.cos(p2)
    y = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dlon)
    return (math.degrees(math.atan2(x, y)) + 360.0) % 360.0


def shortest_path_undirected(graph: nx.MultiDiGraph, start: int, goal: int) -> dict:
    undirected = ox.convert.to_undirected(graph)
    path = nx.dijkstra_path(undirected, start, goal, weight="length")
    length = nx.dijkstra_path_length(undirected, start, goal, weight="length")
    return {"path_nodes": path, "path_length_m": round(length, 2), "path_hops": len(path)}
