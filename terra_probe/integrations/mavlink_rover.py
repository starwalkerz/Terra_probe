"""
terra_probe.integrations.mavlink_rover
======================================
Civilian geofence and waypoint export for MAVLink-based ground rovers.

The module's *primary* API is dicts matching `pymavlink`'s message schema.
Conversion to actual `MAVLink_message` objects or wire bytes is provided as
an opt-in helper that lazily imports `pymavlink`, so the module is importable
in environments without it.

Civilian guardrails are enforced at build time:
  - commands on a hard denylist (arming, disarm, takeoff, weapon-related) are
    rejected before a mission item is constructed;
  - any speed-change command is clamped to `MAX_SPEED_CAP_MPS`.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

from ..core import GeoPoint

__all__ = [
    "MAX_SPEED_CAP_MPS",
    "CIVILIAN_DENYLIST",
    "build_mission_item_int",
    "build_fence_point",
    "build_waypoint_mission",
    "build_geofence",
    "validate_civilian_mission",
    "to_mavlink_message",
    "to_mavlink_bytes",
]

# ---------------------------------------------------------------------------
# MAVLink constants (subset)
# ---------------------------------------------------------------------------
MAV_FRAME_GLOBAL = 0
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
MAV_FRAME_GLOBAL_INT = 5
MAV_FRAME_GLOBAL_RELATIVE_ALT_INT = 6

MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_RETURN_TO_LAUNCH = 20
MAV_CMD_NAV_LAND = 21
MAV_CMD_DO_CHANGE_SPEED = 178
MAV_CMD_DO_SET_HOME = 179

# Commands that must never be emitted by this module.
CIVILIAN_DENYLIST: frozenset = frozenset({
    400,  # MAV_CMD_COMPONENT_ARM_DISARM
    22,   # MAV_CMD_NAV_TAKEOFF
    183,  # MAV_CMD_DO_SET_SERVO
    184,  # MAV_CMD_DO_REPEAT_SERVO
    187,  # MAV_CMD_DO_SET_ACTUATOR
    300,  # MAV_CMD_MISSION_START (let the operator arm explicitly)
    176,  # MAV_CMD_DO_SET_MODE
    112,  # MAV_CMD_CONDITION_DELAY (not needed for rovers)
    5000, # MAV_CMD_NAV_VTOL_TAKEOFF
    5001, # MAV_CMD_NAV_VTOL_LAND
})

MAX_SPEED_CAP_MPS = 5.0


# ---------------------------------------------------------------------------
# Builders (dicts)
# ---------------------------------------------------------------------------
def _reject_denied(command: int) -> None:
    if command in CIVILIAN_DENYLIST:
        raise ValueError(f"command {command} is denied by civilian scope guard")


def build_mission_item_int(
    seq: int,
    lat: float,
    lon: float,
    alt: float = 0.0,
    *,
    command: int = MAV_CMD_NAV_WAYPOINT,
    frame: int = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
    current: int = 0,
    autocontinue: int = 1,
    param1: float = 0.0,
    param2: float = 2.0,   # acceptance radius (m)
    param3: float = 0.0,
    param4: float = 0.0,   # yaw (deg)
    target_system: int = 1,
    target_component: int = 1,
) -> Dict[str, Any]:
    """Return a `MISSION_ITEM_INT` dict (lat/lon in 1e7 degrees)."""
    _reject_denied(command)
    if seq < 0:
        raise ValueError("seq must be >= 0")
    for name, v in (("lat", lat), ("lon", lon), ("alt", alt)):
        if not math.isfinite(v):
            raise ValueError(f"{name} must be finite")
    if not (-90.0 <= lat <= 90.0):
        raise ValueError(f"lat out of range: {lat}")
    if not (-180.0 <= lon <= 180.0):
        raise ValueError(f"lon out of range: {lon}")
    return {
        "target_system": int(target_system),
        "target_component": int(target_component),
        "seq": int(seq),
        "frame": int(frame),
        "command": int(command),
        "current": int(current),
        "autocontinue": int(autocontinue),
        "param1": float(param1),
        "param2": float(param2),
        "param3": float(param3),
        "param4": float(param4),
        "x": int(round(lat * 1e7)),
        "y": int(round(lon * 1e7)),
        "z": float(alt),
    }


def build_fence_point(
    idx: int,
    count: int,
    lat: float,
    lon: float,
    alt: float = 0.0,
    *,
    target_system: int = 1,
    target_component: int = 1,
) -> Dict[str, Any]:
    """Return a `FENCE_POINT` dict. `idx` is 0-based; `count` is total vertices."""
    if idx < 0 or count <= 0 or idx >= count:
        raise ValueError(f"invalid fence index: idx={idx}, count={count}")
    for name, v in (("lat", lat), ("lon", lon), ("alt", alt)):
        if not math.isfinite(v):
            raise ValueError(f"{name} must be finite")
    if not (-90.0 <= lat <= 90.0) or not (-180.0 <= lon <= 180.0):
        raise ValueError("fence vertex out of range")
    return {
        "target_system": int(target_system),
        "target_component": int(target_component),
        "idx": int(idx),
        "count": int(count),
        "lat": float(lat),
        "lon": float(lon),
        "alt": float(alt),
    }


def build_waypoint_mission(
    points: Sequence[GeoPoint],
    *,
    home: Optional[GeoPoint] = None,
    speed_mps: Optional[float] = None,
    target_system: int = 1,
    target_component: int = 1,
) -> List[Dict[str, Any]]:
    """Build a civilian waypoint mission: waypoints, RTL, optional speed change."""
    if not points:
        raise ValueError("at least one waypoint is required")
    mission: List[Dict[str, Any]] = []
    seq = 0

    if home is not None:
        if not home.is_valid():
            raise ValueError("home GeoPoint is invalid (integrity flags)")
        mission.append(build_mission_item_int(
            seq, home.lat, home.lon, home.alt,
            command=MAV_CMD_DO_SET_HOME,
            frame=MAV_FRAME_GLOBAL,
            target_system=target_system,
            target_component=target_component,
        ))
        seq += 1

    for p in points:
        if not p.is_valid():
            raise ValueError(
                f"waypoint rejected (integrity={int(p.integrity)}); lat={p.lat} lon={p.lon}"
            )
        mission.append(build_mission_item_int(
            seq, p.lat, p.lon, p.alt,
            target_system=target_system,
            target_component=target_component,
        ))
        seq += 1

    if speed_mps is not None:
        if not math.isfinite(speed_mps) or speed_mps <= 0:
            raise ValueError("speed_mps must be finite and > 0")
        capped = min(float(speed_mps), MAX_SPEED_CAP_MPS)
        mission.append(build_mission_item_int(
            seq, points[0].lat, points[0].lon, 0.0,
            command=MAV_CMD_DO_CHANGE_SPEED,
            frame=MAV_FRAME_GLOBAL,
            param1=0.0,
            param2=capped,
            target_system=target_system,
            target_component=target_component,
        ))
        seq += 1

    last = points[-1]
    mission.append(build_mission_item_int(
        seq, last.lat, last.lon, last.alt,
        command=MAV_CMD_NAV_RETURN_TO_LAUNCH,
        target_system=target_system,
        target_component=target_component,
    ))
    return mission


def build_geofence(
    polygon: Sequence[Tuple[float, float]],
    *,
    target_system: int = 1,
    target_component: int = 1,
) -> List[Dict[str, Any]]:
    """Build a `FENCE_POINT` list from (lat, lon) vertex tuples.

    A polygon requires at least 3 vertices and is closed implicitly (do not
    repeat the first vertex).
    """
    if len(polygon) < 3:
        raise ValueError("a geofence polygon requires at least 3 vertices")
    out: List[Dict[str, Any]] = []
    for i, (lat, lon) in enumerate(polygon):
        out.append(build_fence_point(
            i, len(polygon), lat, lon,
            target_system=target_system, target_component=target_component,
        ))
    return out


# ---------------------------------------------------------------------------
# Civilian validation
# ---------------------------------------------------------------------------
def validate_civilian_mission(mission: Sequence[Dict[str, Any]]) -> List[str]:
    """Return a list of human-readable violations (empty if compliant)."""
    problems: List[str] = []
    seen_seq: set = set()
    last_seq = -1
    for i, item in enumerate(mission):
        cmd = item.get("command")
        if cmd in CIVILIAN_DENYLIST:
            problems.append(f"item {i}: denied command {cmd}")
        seq = item.get("seq")
        if seq in seen_seq:
            problems.append(f"item {i}: duplicate seq {seq}")
        seen_seq.add(seq)
        if seq != last_seq + 1:
            problems.append(f"item {i}: non-contiguous seq ({last_seq} -> {seq})")
        last_seq = seq
        if cmd == MAV_CMD_DO_CHANGE_SPEED:
            speed = item.get("param2", 0.0)
            if speed > MAX_SPEED_CAP_MPS + 1e-9:
                problems.append(
                    f"item {i}: speed {speed} exceeds cap {MAX_SPEED_CAP_MPS}"
                )
    return problems


# ---------------------------------------------------------------------------
# Optional pymavlink bridge
# ---------------------------------------------------------------------------
def _load_pymavlink():
    try:
        from pymavlink import mavutil  # noqa: F401  (lazy, only if requested)
        import pymavlink.dialects.v20.common as mavlink
        return mavlink
    except ImportError as exc:  # pragma: no cover
        raise ImportError(
            "pymavlink is required for MAVLink serialization; install with "
            "`pip install terra-probe[mavlink]`"
        ) from exc


def to_mavlink_message(msg_dict: Dict[str, Any]) -> Any:  # pragma: no cover
    """Convert a builder dict to a pymavlink message object."""
    mavlink = _load_pymavlink()
    cls = {
        "MISSION_ITEM_INT": mavlink.MAVLink_mission_item_int_message,
        "FENCE_POINT": mavlink.MAVLink_fence_point_message,
    }
    kind = msg_dict.get("_type")
    if kind not in cls:
        raise ValueError("msg_dict must include `_type` in {'MISSION_ITEM_INT','FENCE_POINT'}")
    kwargs = {k: v for k, v in msg_dict.items() if not k.startswith("_")}
    return cls[kind](**kwargs)


def to_mavlink_bytes(msg_dict: Dict[str, Any]) -> bytes:  # pragma: no cover
    """Serialize a builder dict to MAVLink wire bytes via pymavlink."""
    msg = to_mavlink_message(msg_dict)
    return msg.pack(mavutil_force_mavlink1=False) if hasattr(msg, "pack") else msg.pack()