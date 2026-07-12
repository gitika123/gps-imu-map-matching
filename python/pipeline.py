"""End-to-end GPS/IMU trajectory map-matching pipeline."""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from geolife_loader import load_geolife_plt
from map_matcher import export_geojson, load_road_graph, map_match_points, shortest_path_stats, write_match_csv
from osm_graph import export_graph_csv, fetch_drive_graph, map_match_osm, shortest_path_undirected
from trajectory_cleaner import GpsPoint, attach_imu_quality, clean_trajectory


ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data"
OUTPUT = ROOT / "outputs"
DOCS = ROOT / "docs" / "screenshots"
GEOLIFE = ROOT / "Geolife Trajectories 1.3"
DEFAULT_GEOLIFE_PLT = GEOLIFE / "Data/000/Trajectory/20081023025304.plt"


def load_gps_csv(path: Path) -> list[GpsPoint]:
    points = []
    with path.open() as f:
        reader = csv.DictReader(f)
        for row in reader:
            points.append(
                GpsPoint(
                    timestamp=float(row["timestamp"]),
                    lat=float(row["lat"]),
                    lon=float(row["lon"]),
                    user_id=row.get("user_id", "sample"),
                )
            )
    return points


def load_imu_csv(path: Path) -> np.ndarray:
    rows = []
    with path.open() as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append(
                [
                    float(row["timestamp"]),
                    float(row["accel_x"]),
                    float(row["accel_y"]),
                    float(row["accel_z"]),
                    float(row["gyro_x"]),
                    float(row["gyro_y"]),
                    float(row["gyro_z"]),
                ]
            )
    return np.array(rows, dtype=float)


def run_cpp_benchmark(graph_csv: Path, start_node: int, goal_node: int) -> dict:
    binary = ROOT / "cpp" / "route_search"
    if not binary.exists():
        return {"status": "cpp_binary_missing"}
    proc = subprocess.run(
        [str(binary), str(graph_csv), str(start_node), str(goal_node)],
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        return {"status": "cpp_failed", "stderr": proc.stderr.strip()}

    result = {"status": "ok"}
    for line in proc.stdout.splitlines():
        if "=" in line:
            key, value = line.split("=", 1)
            result[key] = value
    return result


def plot_trajectories(raw, cleaned, matched_points, out_png: Path, title: str) -> None:
    fig, ax = plt.subplots(figsize=(10, 7))
    if raw:
        ax.plot([p.lon for p in raw], [p.lat for p in raw], "r.-", alpha=0.4, label="Raw GPS", markersize=2)
    if cleaned:
        ax.plot([p.lon for p in cleaned], [p.lat for p in cleaned], "b.-", alpha=0.7, label="Cleaned GPS", markersize=2)
    if matched_points:
        ax.plot(
            [m["matched_lon"] for m in matched_points],
            [m["matched_lat"] for m in matched_points],
            "g.-",
            linewidth=2,
            label="Map-matched",
            markersize=2,
        )
    ax.set_xlabel("Longitude")
    ax.set_ylabel("Latitude")
    ax.set_title(title)
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_png, dpi=160)
    plt.close(fig)


def matched_to_result_dict(matched: dict):
    class Obj:
        matched_points = matched["matched_points"]
    return Obj()


def main() -> None:
    parser = argparse.ArgumentParser(description="GPS/IMU map-matching pipeline")
    parser.add_argument("--mode", choices=["sample", "geolife"], default="geolife")
    parser.add_argument("--geolife-plt", default=str(DEFAULT_GEOLIFE_PLT))
    parser.add_argument("--stride", type=int, default=2, help="Use every Nth Geolife point")
    parser.add_argument("--gps", default=str(DATA / "sample_trajectory.csv"))
    parser.add_argument("--imu", default=str(DATA / "sample_imu.csv"))
    parser.add_argument("--graph", default=str(DATA / "sample_road_graph.csv"))
    args = parser.parse_args()

    OUTPUT.mkdir(parents=True, exist_ok=True)
    DOCS.mkdir(parents=True, exist_ok=True)

    dataset_meta = {}
    imu_rows = np.array([])

    if args.mode == "geolife":
        plt_path = Path(args.geolife_plt)
        raw_points = load_geolife_plt(plt_path, stride=args.stride)
        cleaned_points, clean_stats = clean_trajectory(raw_points, max_dt_s=7200.0)

        dataset_meta = {
            "dataset": "Microsoft Geolife GPS Trajectories 1.3",
            "trajectory_file": str(plt_path.relative_to(ROOT)),
            "user_id": plt_path.parent.parent.name,
            "road_network": "OpenStreetMap drive network (OSMnx)",
            "location": "Beijing, China",
        }

        osm_graph = fetch_drive_graph(cleaned_points)
        graph_csv = OUTPUT / "osm_road_graph.csv"
        node_id_map = export_graph_csv(osm_graph, graph_csv)

        matched = map_match_osm(cleaned_points, osm_graph, snap_threshold_m=50.0)
        if matched["deduped_nodes"]:
            route_stats = shortest_path_undirected(
                osm_graph, matched["deduped_nodes"][0], matched["deduped_nodes"][-1]
            )
            cpp_start = node_id_map[int(route_stats["path_nodes"][0])]
            cpp_goal = node_id_map[int(route_stats["path_nodes"][-1])]
            cpp_stats = run_cpp_benchmark(graph_csv, cpp_start, cpp_goal)
        else:
            route_stats = {"path_nodes": [], "path_length_m": 0.0, "path_hops": 0}
            cpp_stats = {"status": "skipped"}

        title = "Geolife GPS Map Matching + OpenStreetMap (Beijing)"
    else:
        raw_points = load_gps_csv(Path(args.gps))
        imu_rows = load_imu_csv(Path(args.imu))
        graph = load_road_graph(Path(args.graph))
        cleaned_points, clean_stats = clean_trajectory(raw_points)
        matched_obj = map_match_points(cleaned_points, graph)
        matched = {
            "matched_points": matched_obj.matched_points,
            "coverage_pct": matched_obj.coverage_pct,
            "median_lateral_error_m": matched_obj.median_lateral_error_m,
            "topology_hops": matched_obj.topology_hops,
            "bearing_changes": matched_obj.bearing_changes,
            "deduped_nodes": [],
        }
        if matched_obj.matched_points:
            start_node = matched_obj.matched_points[0]["matched_node"]
            goal_node = matched_obj.matched_points[-1]["matched_node"]
            route_stats = shortest_path_stats(graph, start_node, goal_node)
            cpp_stats = run_cpp_benchmark(Path(args.graph), route_stats["path_nodes"][0], route_stats["path_nodes"][-1])
        else:
            route_stats = {"path_nodes": [], "path_length_m": 0.0, "path_hops": 0}
            cpp_stats = {"status": "skipped"}
        title = "GPS Trajectory Map Matching (Sample)"

    imu_quality = attach_imu_quality(cleaned_points, imu_rows)
    export_geojson(cleaned_points, matched_to_result_dict(matched), OUTPUT / "matched_trajectory.geojson")
    write_match_csv(matched_to_result_dict(matched), OUTPUT / "matched_trajectory.csv")
    plot_trajectories(raw_points, cleaned_points, matched["matched_points"], DOCS / "trajectory_map_matching.png", title)

    report = {
        **dataset_meta,
        "input_gps_points": len(raw_points),
        "cleaned_gps_points": len(cleaned_points),
        "cleaning_stats": clean_stats,
        "map_match_coverage_pct": matched["coverage_pct"],
        "median_lateral_error_m": matched["median_lateral_error_m"],
        "topology_hops": matched["topology_hops"],
        "bearing_changes": matched["bearing_changes"],
        "python_shortest_path_m": route_stats["path_length_m"],
        "python_shortest_path_hops": route_stats["path_hops"],
        "cpp_benchmark": cpp_stats,
        "imu_points": len(imu_rows),
        "imu_gps_pairs": len(imu_quality),
    }
    (OUTPUT / "benchmark_report.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
