"""Trajectory cleaning for GPS/IMU map-matching pipeline."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List

import numpy as np


@dataclass
class GpsPoint:
    timestamp: float
    lat: float
    lon: float
    user_id: str = "sample"


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    a = math.sin(dlat / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dlon / 2) ** 2
    return 2 * r * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def clean_trajectory(
    points: List[GpsPoint],
    max_speed_mps: float = 45.0,
    max_jump_m: float = 120.0,
    max_dt_s: float = 180.0,
) -> tuple[List[GpsPoint], dict]:
    """Remove GPS outliers using speed, distance jump, and timestamp gap rules."""
    if not points:
        return [], {"input_points": 0, "kept_points": 0, "dropped_points": 0}

    kept: List[GpsPoint] = [points[0]]
    dropped = 0
    reasons = {"speed": 0, "jump": 0, "timestamp": 0}

    for point in points[1:]:
        prev = kept[-1]
        dt = point.timestamp - prev.timestamp
        dist = haversine_m(prev.lat, prev.lon, point.lat, point.lon)

        if dt <= 0:
            dropped += 1
            reasons["timestamp"] += 1
            continue
        if dt > max_dt_s:
            dropped += 1
            reasons["timestamp"] += 1
            continue
        if dist > max_jump_m:
            dropped += 1
            reasons["jump"] += 1
            continue
        speed = dist / dt
        if speed > max_speed_mps:
            dropped += 1
            reasons["speed"] += 1
            continue
        kept.append(point)

    stats = {
        "input_points": len(points),
        "kept_points": len(kept),
        "dropped_points": dropped,
        "drop_rate_pct": round(100.0 * dropped / max(len(points), 1), 2),
        "drop_reasons": reasons,
    }
    return kept, stats


def attach_imu_quality(points: List[GpsPoint], imu_rows: np.ndarray) -> List[dict]:
    """Summarize IMU magnitude near each GPS timestamp for sensor QA."""
    if imu_rows.size == 0:
        return []

    ts = imu_rows[:, 0]
    accel = imu_rows[:, 1:4]
    gyro = imu_rows[:, 4:7]
    mag = np.linalg.norm(accel, axis=1) + np.linalg.norm(gyro, axis=1)

    enriched = []
    for p in points:
        idx = int(np.argmin(np.abs(ts - p.timestamp)))
        enriched.append(
            {
                "timestamp": p.timestamp,
                "lat": p.lat,
                "lon": p.lon,
                "imu_activity_score": float(mag[idx]),
            }
        )
    return enriched
