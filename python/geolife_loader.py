"""Load Microsoft Geolife GPS trajectories from .plt files."""

from __future__ import annotations

from datetime import datetime
from pathlib import Path

from trajectory_cleaner import GpsPoint


def load_geolife_plt(path: Path, stride: int = 1, max_points: int | None = None) -> list[GpsPoint]:
    """Parse a Geolife .plt trajectory file into GpsPoint objects."""
    points: list[GpsPoint] = []
    user_id = path.parent.parent.name

    with path.open() as f:
        for _ in range(6):
            next(f, None)
        for idx, line in enumerate(f):
            if idx % stride != 0:
                continue
            parts = line.strip().split(",")
            if len(parts) < 7:
                continue
            lat, lon = float(parts[0]), float(parts[1])
            date_str, time_str = parts[5], parts[6]
            ts = datetime.strptime(f"{date_str} {time_str}", "%Y-%m-%d %H:%M:%S").timestamp()
            points.append(GpsPoint(timestamp=ts, lat=lat, lon=lon, user_id=user_id))
            if max_points and len(points) >= max_points:
                break
    return points
