"""
terra_probe.integrations.ros2_nav2
==================================
Pure-Python dict/JSON builders for ROS 2 `nav2` and `sensor_msgs` payloads.

No `rclpy` dependency: the output is a plain dict matching the ROS 2
message schema, so it can be serialized to JSON for transport, replay, or
conversion to a real ROS message by a thin adapter in a live stack.
"""

from __future__ import annotations

import math
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

from ..core import GeoPoint, build_covariance_3d

__all__ = [
    "make_header",
    "make_time",
    "make_navsatfix",
    "make_pose",
    "make_pose_stamped",
    "make_path",
    "make_occupancy_grid",
    "cost_to_occupancy",
    "make_map_metadata",
]

_NS_PER_SEC = 1_000_000_000

# NavSatStatus constants (mirror sensor_msgs/NavSatStatus)
_NAVSAT_STATUS = {
    -1: "STATUS_NO_FIX",
    0: "STATUS_FIX",
    1: "STATUS_SBAS_FIX",
    2: "STATUS_GBAS_FIX",
}
_NAVSAT_SERVICE = {"GPS": 1, "GLONASS": 2, "COMPASS": 4, "GALILEO": 8}


# ---------------------------------------------------------------------------
# Time / header
# ---------------------------------------------------------------------------
def make_time(stamp_sec: Optional[float] = None) -> Dict[str, int]:
    """Return a `builtin_interfaces/Time` dict."""
    if stamp_sec is None:
        stamp_sec = time.time()
    if not math.isfinite(stamp_sec):
        raise ValueError("stamp_sec must be finite")
    sec = int(math.floor(stamp_sec))
    nanosec = int(round((stamp_sec - sec) * _NS_PER_SEC))
    if nanosec >= _NS_PER_SEC:
        sec += 1
        nanosec -= _NS_PER_SEC
    return {"sec": sec, "nanosec": nanosec}


def make_header(frame_id: str, stamp_sec: Optional[float] = None) -> Dict[str, Any]:
    if not frame_id:
        raise ValueError("frame_id must be non-empty")
    return {"stamp": make_time(stamp_sec), "frame_id": frame_id}


# ---------------------------------------------------------------------------
# NavSatFix
# ---------------------------------------------------------------------------
def make_navsatfix(
    point: GeoPoint,
    *,
    frame_id: str = "gnss",
    status: int = 0,
    services: Sequence[int] = (1,),
    stamp_sec: Optional[float] = None,
) -> Dict[str, Any]:
    """Build a `sensor_msgs/NavSatFix` dict from a GeoPoint.

    The 3x3 covariance is row-major, in ENU metres squared, matching the
    ROS convention. When the point's `integrity` includes NO_FIX, status is
    forced to -1 regardless of the caller's hint.
    """
    if not point.is_valid():
        status = -1
    if status not in _NAVSAT_STATUS:
        raise ValueError(f"invalid NavSatStatus status: {status}")

    cov = build_covariance_3d(point)
    flat = [cov[i][j] for i in range(3) for j in range(3)]
    cov_type = 3 if any(flat[i] != 0.0 for i in (1, 2, 3, 5, 6, 7)) else 2  # KNOWN or DIAGONAL

    svc = 0
    for s in services:
        svc |= int(s)

    return {
        "header": make_header(frame_id, stamp_sec),
        "status": {"status": status, "service": svc},
        "latitude": point.lat,
        "longitude": point.lon,
        "altitude": point.alt,
        "position_covariance": flat,
        "position_covariance_type": cov_type,
    }


# ---------------------------------------------------------------------------
# Pose / PoseStamped / Path
# ---------------------------------------------------------------------------
def make_pose(lon: float, lat: float, alt: float = 0.0, yaw: float = 0.0) -> Dict[str, Any]:
    """`geometry_msgs/Pose` in a local frame (metres expected by nav2)."""
    for name, v in (("lon", lon), ("lat", lat), ("alt", alt), ("yaw", yaw)):
        if not math.isfinite(v):
            raise ValueError(f"make_pose: {name} must be finite")
    cy = math.cos(yaw / 2.0)
    sy = math.sin(yaw / 2.0)
    return {
        "position": {"x": lon, "y": lat, "z": alt},
        "orientation": {"x": 0.0, "y": 0.0, "z": sy, "w": cy},
    }


def make_pose_stamped(
    lon: float,
    lat: float,
    alt: float = 0.0,
    yaw: float = 0.0,
    *,
    frame_id: str = "map",
    stamp_sec: Optional[float] = None,
) -> Dict[str, Any]:
    return {
        "header": make_header(frame_id, stamp_sec),
        "pose": make_pose(lon, lat, alt, yaw),
    }


def make_path(
    points: Sequence[Tuple[float, float]],
    *,
    frame_id: str = "map",
    alt: float = 0.0,
    stamp_sec: Optional[float] = None,
) -> Dict[str, Any]:
    """Build `nav_msgs/Path` from a sequence of (x, y) tuples in metres."""
    if not points:
        raise ValueError("path requires at least one point")
    return {
        "header": make_header(frame_id, stamp_sec),
        "poses": [
            make_pose_stamped(x, y, alt, 0.0, frame_id=frame_id, stamp_sec=stamp_sec)
            for x, y in points
        ],
    }


# ---------------------------------------------------------------------------
# OccupancyGrid
# ---------------------------------------------------------------------------
def cost_to_occupancy(cost: float) -> int:
    """Map a [0, 1] cost to a ROS occupancy value: -1 unknown, 0..100 occupancy."""
    if not math.isfinite(cost):
        return -1
    return max(0, min(100, int(round(cost * 100.0))))


def make_map_metadata(
    resolution: float,
    cols: int,
    rows: int,
    *,
    origin_x: float = 0.0,
    origin_y: float = 0.0,
    origin_yaw: float = 0.0,
    stamp_sec: Optional[float] = None,
) -> Dict[str, Any]:
    if resolution <= 0:
        raise ValueError("resolution must be > 0")
    if cols <= 0 or rows <= 0:
        raise ValueError("cols and rows must be > 0")
    return {
        "map_load_time": make_time(stamp_sec),
        "resolution": float(resolution),
        "width": int(cols),
        "height": int(rows),
        "origin": make_pose(origin_x, origin_y, 0.0, origin_yaw),
    }


def make_occupancy_grid(
    cost: Sequence[float],
    *,
    cols: int,
    rows: int,
    resolution: float,
    origin_x: float = 0.0,
    origin_y: float = 0.0,
    origin_yaw: float = 0.0,
    frame_id: str = "map",
    stamp_sec: Optional[float] = None,
) -> Dict[str, Any]:
    """Build `nav_msgs/OccupancyGrid` from a flat row-major cost layer.

    Cost is interpreted as [0, 1] where 1 is expensive; the occupancy value
    is therefore the cost itself scaled to 0..100 (nav2 treats higher values
    as more traversable-costly). NaN is mapped to -1 (unknown).
    """
    if len(cost) != cols * rows:
        raise ValueError(f"cost layer has {len(cost)} cells, expected {cols * rows}")
    return {
        "header": make_header(frame_id, stamp_sec),
        "info": make_map_metadata(
            resolution, cols, rows,
            origin_x=origin_x, origin_y=origin_y, origin_yaw=origin_yaw,
            stamp_sec=stamp_sec,
        ),
        "data": [cost_to_occupancy(c) for c in cost],
    }