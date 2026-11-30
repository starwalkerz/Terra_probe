"""
terra_probe.integrations.osm_tracks
===================================
Parse OpenStreetMap XML for linear track features (roads, paths, tracks)
and expose them as GeoPoints, GeoJSON, or nearby-neighbour queries.

Uses only the standard library (`xml.etree.ElementTree`).
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from ..core import GeoPoint, IntegrityFlag

__all__ = [
    "SAFE_HIGHWAY_TYPES",
    "OsmTrack",
    "load_tracks",
    "to_geopoints",
    "to_geojson",
    "find_nearby",
    "haversine_m",
]

# Highway values considered safe, civilian linear features for survey/inspection.
SAFE_HIGHWAY_TYPES: frozenset = frozenset({
    "track", "path", "footway", "bridleway", "cycleway", "service",
    "unclassified", "residential", "living_street", "pedestrian",
    "steps", "corridor", "road",
})

_EARTH_RADIUS_M = 6_371_008.8


# ---------------------------------------------------------------------------
# Data model
# ---------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class OsmTrack:
    """A single OSM way, filtered to a safe civilian linear feature."""

    way_id: int
    highway: str
    nodes: Tuple[Tuple[float, float], ...]  # ((lat, lon), ...)
    tags: Dict[str, str] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if len(self.nodes) < 2:
            raise ValueError(f"OsmTrack {self.way_id} needs at least 2 nodes")
        if self.highway not in SAFE_HIGHWAY_TYPES:
            raise ValueError(
                f"OsmTrack {self.way_id}: highway={self.highway!r} not in safe set"
            )

    def length_m(self) -> float:
        return sum(
            haversine_m(self.nodes[i][0], self.nodes[i][1],
                        self.nodes[i + 1][0], self.nodes[i + 1][1])
            for i in range(len(self.nodes) - 1)
        )


# ---------------------------------------------------------------------------
# Distance helper
# ---------------------------------------------------------------------------
def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in metres."""
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlam = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlam / 2) ** 2
    return 2 * _EARTH_RADIUS_M * math.asin(math.sqrt(a))


# ---------------------------------------------------------------------------
# Parser
# ---------------------------------------------------------------------------
def load_tracks(
    path: str | Path,
    *,
    highway_types: Optional[Iterable[str]] = None,
    max_nodes: int = 100_000,
) -> List[OsmTrack]:
    """Parse an OSM XML file and return safe civilian linear tracks.

    Only ways whose `highway` tag is in `highway_types` (or SAFE_HIGHWAY_TYPES
    by default) are returned. Node coordinates are captured once and reused
    across ways, which keeps memory proportional to the number of distinct
    nodes rather than to total way length.
    """
    tree = ET.parse(Path(path))
    root = tree.getroot()
    if root.tag != "osm":
        raise ValueError(f"expected <osm> root, got <{root.tag}>")

    allowed = frozenset(highway_types) if highway_types is not None else SAFE_HIGHWAY_TYPES
    if not allowed:
        raise ValueError("highway_types must not be empty")

    node_coords: Dict[int, Tuple[float, float]] = {}
    for n in root.iter("node"):
        if len(node_coords) >= max_nodes:
            raise ValueError(f"OSM file exceeds max_nodes={max_nodes}")
        nid = int(n.attrib["id"])
        node_coords[nid] = (float(n.attrib["lat"]), float(n.attrib["lon"]))

    tracks: List[OsmTrack] = []
    for w in root.iter("way"):
        wid = int(w.attrib["id"])
        tags = {t.attrib["k"]: t.attrib["v"] for t in w.findall("tag")}
        highway = tags.get("highway")
        if highway not in allowed:
            continue
        nd_ids = [int(nd.attrib["ref"]) for nd in w.findall("nd")]
        coords = tuple(node_coords[i] for i in nd_ids if i in node_coords)
        if len(coords) < 2:
            continue
        tracks.append(OsmTrack(way_id=wid, highway=highway, nodes=coords, tags=tags))
    return tracks


# ---------------------------------------------------------------------------
# Conversions
# ---------------------------------------------------------------------------
def to_geopoints(
    track: OsmTrack,
    *,
    sigma_m: float = 5.0,
    source_file: Optional[str] = None,
) -> List[GeoPoint]:
    """Convert an OsmTrack to GeoPoints preserving OSM identity in provenance."""
    if sigma_m <= 0:
        raise ValueError("sigma_m must be > 0")
    provenance = {
        "source": "osm",
        "way_id": track.way_id,
        "highway": track.highway,
        "tags": dict(track.tags),
    }
    if source_file:
        provenance["source_file"] = source_file
    return [
        GeoPoint(
            lon=lon, lat=lat, alt=0.0,
            sigma_lon=sigma_m, sigma_lat=sigma_m, sigma_alt=sigma_m,
            integrity=IntegrityFlag.NONE,
            provenance={**provenance, "vertex_index": i, "vertex_count": len(track.nodes)},
        )
        for i, (lat, lon) in enumerate(track.nodes)
    ]


def to_geojson(tracks: Sequence[OsmTrack]) -> Dict[str, Any]:
    """Return a FeatureCollection of LineStrings."""
    features: List[Dict[str, Any]] = []
    for t in tracks:
        coords = [[lon, lat] for lat, lon in t.nodes]  # GeoJSON is [lon, lat]
        features.append({
            "type": "Feature",
            "id": t.way_id,
            "properties": {
                "highway": t.highway,
                "length_m": round(t.length_m(), 2),
                **{k: v for k, v in t.tags.items() if k != "highway"},
            },
            "geometry": {"type": "LineString", "coordinates": coords},
        })
    return {"type": "FeatureCollection", "features": features}


def find_nearby(
    tracks: Sequence[OsmTrack],
    lon: float,
    lat: float,
    radius_m: float,
) -> List[OsmTrack]:
    """Return tracks whose nearest vertex is within `radius_m` of (lon, lat)."""
    if radius_m <= 0:
        raise ValueError("radius_m must be > 0")
    out: List[OsmTrack] = []
    for t in tracks:
        best = math.inf
        for vlat, vlon in t.nodes:
            d = haversine_m(lat, lon, vlat, vlon)
            if d < best:
                best = d
                if best <= radius_m:
                    break
        if best <= radius_m:
            out.append(t)
    return out