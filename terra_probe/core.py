# terra_probe/core.py
"""
terra_probe.core
================
Standalone geodetic-to-grid snapper, covariance builder, cost-layer combiner,
and CLI for Terra_Probe.

Design guardrails:
- Pure-Python core; no mandatory third-party runtime deps.
- Optional NumPy acceleration with a pure-Python fallback.
- Explicit integrity flags and NaN rejection at the boundary.
- Deterministic, provenance-preserving outputs.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass, field, asdict
from datetime import datetime, timezone
from enum import IntFlag
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple, Union

# ---------------------------------------------------------------------------
# Optional NumPy bridge
# ---------------------------------------------------------------------------
try:  # pragma: no cover - exercised only when numpy is installed
    import numpy as _np
    _HAS_NUMPY = True
except ImportError:  # pragma: no cover
    _HAS_NUMPY = False
    _np = None  # type: ignore


# ---------------------------------------------------------------------------
# Integrity flags
# ---------------------------------------------------------------------------
class IntegrityFlag(IntFlag):
    """Bit-packed integrity flags for geodetic observations."""

    NONE = 0
    NO_FIX = 1 << 0
    DEAD_RECKONING = 1 << 1
    LOW_SATELLITES = 1 << 2
    HIGH_HDOP = 1 << 3
    OUTLIER = 1 << 4
    MANUAL_OVERRIDE = 1 << 5
    NON_FINITE = 1 << 6
    OUT_OF_BOUNDS = 1 << 7


# ---------------------------------------------------------------------------
# Geodetic point
# ---------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class GeoPoint:
    """A single geodetic observation with covariance and integrity metadata."""

    lon: float
    lat: float
    alt: float = 0.0
    sigma_lon: float = 1.0  # metres
    sigma_lat: float = 1.0  # metres
    sigma_alt: float = 1.0  # metres
    rho_lonlat: float = 0.0
    rho_lonalt: float = 0.0
    rho_latlat: float = 0.0
    integrity: IntegrityFlag = IntegrityFlag.NONE
    timestamp: Optional[str] = None
    provenance: Dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        """Reject non-finite coordinates and non-positive sigmas."""
        for name, value in (
            ("lon", self.lon),
            ("lat", self.lat),
            ("alt", self.alt),
            ("sigma_lon", self.sigma_lon),
            ("sigma_lat", self.sigma_lat),
            ("sigma_alt", self.sigma_alt),
        ):
            if not math.isfinite(value):
                raise ValueError(f"GeoPoint.{name} must be finite, got {value!r}")
        if self.sigma_lon <= 0 or self.sigma_lat <= 0 or self.sigma_alt <= 0:
            raise ValueError("sigma_lon, sigma_lat, and sigma_alt must be > 0")

    def is_valid(self) -> bool:
        """Return False if the point carries a fatal integrity flag."""
        return not bool(
            self.integrity
            & (IntegrityFlag.NO_FIX | IntegrityFlag.NON_FINITE | IntegrityFlag.OUT_OF_BOUNDS)
        )


# ---------------------------------------------------------------------------
# Grid snapper
# ---------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class GeoTransform:
    """Minimal GDAL-style geotransform for an axis-aligned pixel grid.

    Attributes
    ----------
    x_origin : float
        Longitude of the upper-left corner of the upper-left pixel.
    y_origin : float
        Latitude of the upper-left corner of the upper-left pixel.
    pixel_width : float
        Pixel width in degrees (positive).
    pixel_height : float
        Pixel height in degrees (negative, as in GDAL).
    """

    x_origin: float
    y_origin: float
    pixel_width: float
    pixel_height: float  # negative

    def __post_init__(self) -> None:
        if self.pixel_width <= 0:
            raise ValueError("pixel_width must be > 0")
        if self.pixel_height >= 0:
            raise ValueError("pixel_height must be < 0 (GDAL convention)")

    def lonlat_to_pixel(self, lon: float, lat: float) -> Tuple[int, int]:
        """Return integer column/row for a lon/lat pair (floor, no rounding)."""
        col = math.floor((lon - self.x_origin) / self.pixel_width)
        row = math.floor((lat - self.y_origin) / self.pixel_height)
        return col, row

    def pixel_to_lonlat(self, col: int, row: int, center: bool = True) -> Tuple[float, float]:
        """Return lon/lat for a pixel, optionally at the pixel centre."""
        if center:
            return (
                self.x_origin + (col + 0.5) * self.pixel_width,
                self.y_origin + (row + 0.5) * self.pixel_height,
            )
        return (
            self.x_origin + col * self.pixel_width,
            self.y_origin + row * self.pixel_height,
        )


@dataclass(slots=True)
class GridSnapper:
    """Snap geodetic points to an axis-aligned lon/lat grid.

    The snapper is intentionally projection-agnostic; callers should pre-project
    points into the grid CRS. This keeps the core pure-Python and avoids a hard
    dependency on pyproj/GDAL.
    """

    transform: GeoTransform
    cols: int
    rows: int
    snap_to_center: bool = True

    def snap(self, point: GeoPoint) -> Optional[Tuple[int, int]]:
        """Return (col, row) if the point is inside the grid, else None."""
        if not point.is_valid():
            return None
        col, row = self.transform.lonlat_to_pixel(point.lon, point.lat)
        if 0 <= col < self.cols and 0 <= row < self.rows:
            return col, row
        return None

    def snap_many(self, points: Iterable[GeoPoint]) -> List[Optional[Tuple[int, int]]]:
        """Snap many points, preserving order and returning None for invalid/outside."""
        return [self.snap(p) for p in points]

    def snapped_point(self, point: GeoPoint) -> Optional[GeoPoint]:
        """Return a copy of the point with lon/lat moved to the snapped pixel centre."""
        cell = self.snap(point)
        if cell is None:
            return None
        lon, lat = self.transform.pixel_to_lonlat(*cell, center=self.snap_to_center)
        return GeoPoint(
            lon=lon,
            lat=lat,
            alt=point.alt,
            sigma_lon=point.sigma_lon,
            sigma_lat=point.sigma_lat,
            sigma_alt=point.sigma_alt,
            rho_lonlat=point.rho_lonlat,
            rho_lonalt=point.rho_lonalt,
            rho_latlat=point.rho_latlat,
            integrity=point.integrity,
            timestamp=point.timestamp,
            provenance={**point.provenance, "snapped": True},
        )


# ---------------------------------------------------------------------------
# Covariance builder
# ---------------------------------------------------------------------------
def build_covariance_2d(point: GeoPoint) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    """Return the 2x2 lon/lat covariance matrix in metres squared.

    The matrix is symmetric and uses the correlation coefficient rho_lonlat.
    Pure-Python fallback; no NumPy required.
    """
    var_lon = point.sigma_lon**2
    var_lat = point.sigma_lat**2
    cov_lonlat = point.rho_lonlat * point.sigma_lon * point.sigma_lat
    return ((var_lon, cov_lonlat), (cov_lonlat, var_lat))


def build_covariance_3d(point: GeoPoint) -> Tuple[Tuple[float, float, float], ...]:
    """Return the 3x3 lon/lat/alt covariance matrix in metres squared.

    Uses the three correlation coefficients exposed on GeoPoint.
    """
    var_lon = point.sigma_lon**2
    var_lat = point.sigma_lat**2
    var_alt = point.sigma_alt**2
    cov_lonlat = point.rho_lonlat * point.sigma_lon * point.sigma_lat
    cov_lonalt = point.rho_lonalt * point.sigma_lon * point.sigma_alt
    cov_latlat = point.rho_latlat * point.sigma_lat * point.sigma_alt  # note: lat-alt
    # The attribute name rho_latlat is kept for API stability, but it denotes
    # the lat-alt correlation in this context.
    return (
        (var_lon, cov_lonlat, cov_lonalt),
        (cov_lonlat, var_lat, cov_latlat),
        (cov_lonalt, cov_latlat, var_alt),
    )


@dataclass(slots=True)
class CovarianceBuilder:
    """Build covariance matrices for a collection of GeoPoints.

    Supports 2x2 (horizontal) or 3x3 (full) output and optional NumPy arrays.
    """

    dimension: int = 3  # 2 or 3
    as_numpy: bool = False

    def __post_init__(self) -> None:
        if self.dimension not in (2, 3):
            raise ValueError("dimension must be 2 or 3")
        if self.as_numpy and not _HAS_NUMPY:
            raise RuntimeError("NumPy is not installed; set as_numpy=False")

    def build(self, point: GeoPoint) -> Union[Tuple, Any]:
        if self.dimension == 2:
            mat = build_covariance_2d(point)
        else:
            mat = build_covariance_3d(point)
        if self.as_numpy:
            return _np.asarray(mat, dtype=float)  # type: ignore[union-attr]
        return mat

    def build_many(self, points: Iterable[GeoPoint]) -> List[Union[Tuple, Any]]:
        return [self.build(p) for p in points]


# ---------------------------------------------------------------------------
# Cost-layer combiner
# ---------------------------------------------------------------------------
class CostCombineMode(str):
    """String enum for cost-layer combination modes."""

    SUM = "sum"
    PRODUCT = "product"
    MAX = "max"
    MIN = "min"
    WEIGHTED = "weighted"


@dataclass(slots=True)
class CostLayerCombiner:
    """Combine multiple scalar cost layers on a common grid.

    Layers are represented as flat sequences (row-major) or as 2-D nested lists.
    The combiner is pure-Python and works with any numeric type that supports
    the chosen mode.
    """

    cols: int
    rows: int
    mode: str = CostCombineMode.SUM
    weights: Optional[Sequence[float]] = None
    nan_policy: str = "reject"  # "reject" or "ignore"

    def __post_init__(self) -> None:
        if self.mode not in {
            CostCombineMode.SUM,
            CostCombineMode.PRODUCT,
            CostCombineMode.MAX,
            CostCombineMode.MIN,
            CostCombineMode.WEIGHTED,
        }:
            raise ValueError(f"unsupported mode: {self.mode!r}")
        if self.mode == CostCombineMode.WEIGHTED and self.weights is None:
            raise ValueError("weights are required for weighted mode")
        if self.weights is not None and len(self.weights) == 0:
            raise ValueError("weights must not be empty")
        if self.nan_policy not in ("reject", "ignore"):
            raise ValueError("nan_policy must be 'reject' or 'ignore'")

    # -- helpers ---------------------------------------------------------
    def _flatten(self, layer: Union[Sequence[float], Sequence[Sequence[float]]]) -> List[float]:
        """Flatten a layer to a row-major list and validate shape."""
        flat: List[float] = []
        for row in layer:
            if isinstance(row, (list, tuple)):
                flat.extend(float(v) for v in row)
            else:
                flat.append(float(row))
        expected = self.cols * self.rows
        if len(flat) != expected:
            raise ValueError(
                f"layer has {len(flat)} values, expected {expected} "
                f"({self.cols} cols x {self.rows} rows)"
            )
        return flat

    def _validate_nan(self, layer: List[float], index: int) -> None:
        if self.nan_policy == "reject" and any(math.isnan(v) for v in layer):
            raise ValueError(f"layer {index} contains NaN values (nan_policy='reject')")

    # -- public API ------------------------------------------------------
    def combine(
        self, layers: Sequence[Union[Sequence[float], Sequence[Sequence[float]]]]
    ) -> List[float]:
        """Combine layers into a single flat cost surface."""
        if not layers:
            raise ValueError("at least one layer is required")
        flat_layers = [self._flatten(layer) for layer in layers]
        for i, flat in enumerate(flat_layers):
            self._validate_nan(flat, i)

        n_cells = self.cols * self.rows
        result: List[float] = [0.0] * n_cells

        for cell in range(n_cells):
            values = [flat[cell] for flat in flat_layers]
            if self.nan_policy == "ignore" and any(math.isnan(v) for v in values):
                result[cell] = float("nan")
                continue

            if self.mode == CostCombineMode.SUM:
                result[cell] = sum(values)
            elif self.mode == CostCombineMode.PRODUCT:
                prod = 1.0
                for v in values:
                    prod *= v
                result[cell] = prod
            elif self.mode == CostCombineMode.MAX:
                result[cell] = max(values)
            elif self.mode == CostCombineMode.MIN:
                result[cell] = min(values)
            elif self.mode == CostCombineMode.WEIGHTED:
                w = self.weights
                assert w is not None  # validated in __post_init__
                if len(w) != len(values):
                    raise ValueError(
                        f"weights length {len(w)} does not match layer count {len(values)}"
                    )
                result[cell] = sum(wi * vi for wi, vi in zip(w, values))
        return result

    def combine_to_grid(
        self, layers: Sequence[Union[Sequence[float], Sequence[Sequence[float]]]]
    ) -> List[List[float]]:
        """Return the combined result as a row-major 2-D nested list."""
        flat = self.combine(layers)
        return [flat[r * self.cols : (r + 1) * self.cols] for r in range(self.rows)]


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="terra-probe",
        description="Standalone geodetic grid snapping, covariance, and cost-layer fusion.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    # snap ---------------------------------------------------------------
    p_snap = sub.add_parser("snap", help="Snap GeoPoints to a grid.")
    p_snap.add_argument("--input", required=True, help="Path to JSON list of GeoPoint dicts.")
    p_snap.add_argument("--cols", type=int, required=True)
    p_snap.add_argument("--rows", type=int, required=True)
    p_snap.add_argument("--x-origin", type=float, required=True)
    p_snap.add_argument("--y-origin", type=float, required=True)
    p_snap.add_argument("--pixel-width", type=float, required=True)
    p_snap.add_argument("--pixel-height", type=float, required=True)
    p_snap.add_argument("--no-center", action="store_true", help="Snap to pixel corner.")
    p_snap.add_argument("--output", help="Optional output JSON path.")

    # covariance ---------------------------------------------------------
    p_cov = sub.add_parser("covariance", help="Build covariance matrices from GeoPoints.")
    p_cov.add_argument("--input", required=True)
    p_cov.add_argument("--dimension", type=int, choices=[2, 3], default=3)
    p_cov.add_argument("--numpy", action="store_true", help="Return NumPy arrays (requires numpy).")
    p_cov.add_argument("--output")

    # combine ------------------------------------------------------------
    p_comb = sub.add_parser("combine", help="Combine cost layers.")
    p_comb.add_argument("--cols", type=int, required=True)
    p_comb.add_argument("--rows", type=int, required=True)
    p_comb.add_argument("--mode", default=CostCombineMode.SUM, choices=[
        CostCombineMode.SUM,
        CostCombineMode.PRODUCT,
        CostCombineMode.MAX,
        CostCombineMode.MIN,
        CostCombineMode.WEIGHTED,
    ])
    p_comb.add_argument("--weights", nargs="+", type=float, default=None)
    p_comb.add_argument("--nan-policy", default="reject", choices=["reject", "ignore"])
    p_comb.add_argument("--layers", nargs="+", required=True, help="JSON files, each a 2-D array.")
    p_comb.add_argument("--output")

    return parser


def _load_json(path: str) -> Any:
    with open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)


def _write_json(data: Any, path: Optional[str]) -> None:
    text = json.dumps(data, indent=2, ensure_ascii=False)
    if path:
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(text + "\n")
    else:
        print(text)


def _points_from_json(payload: Any) -> List[GeoPoint]:
    if not isinstance(payload, list):
        raise ValueError("input JSON must be a list of GeoPoint objects")
    points: List[GeoPoint] = []
    for item in payload:
        if not isinstance(item, dict):
            raise ValueError("each GeoPoint must be a JSON object")
        integrity = IntegrityFlag(item.get("integrity", 0))
        points.append(
            GeoPoint(
                lon=float(item["lon"]),
                lat=float(item["lat"]),
                alt=float(item.get("alt", 0.0)),
                sigma_lon=float(item.get("sigma_lon", 1.0)),
                sigma_lat=float(item.get("sigma_lat", 1.0)),
                sigma_alt=float(item.get("sigma_alt", 1.0)),
                rho_lonlat=float(item.get("rho_lonlat", 0.0)),
                rho_lonalt=float(item.get("rho_lonalt", 0.0)),
                rho_latlat=float(item.get("rho_latlat", 0.0)),
                integrity=integrity,
                timestamp=item.get("timestamp"),
                provenance=item.get("provenance", {}),
            )
        )
    return points


def _cmd_snap(args: argparse.Namespace) -> int:
    points = _points_from_json(_load_json(args.input))
    transform = GeoTransform(
        x_origin=args.x_origin,
        y_origin=args.y_origin,
        pixel_width=args.pixel_width,
        pixel_height=args.pixel_height,
    )
    snapper = GridSnapper(
        transform=transform, cols=args.cols, rows=args.rows, snap_to_center=not args.no_center
    )
    out = []
    for p in points:
        snapped = snapper.snapped_point(p)
        out.append(
            {
                "input": asdict(p),
                "cell": snapper.snap(p),
                "snapped": asdict(snapped) if snapped is not None else None,
            }
        )
    _write_json({"snapped": out}, args.output)
    return 0


def _cmd_covariance(args: argparse.Namespace) -> int:
    points = _points_from_json(_load_json(args.input))
    builder = CovarianceBuilder(dimension=args.dimension, as_numpy=args.numpy)
    results = []
    for p in points:
        mat = builder.build(p)
        if args.numpy:
            results.append(mat.tolist())  # type: ignore[union-attr]
        else:
            results.append(mat)
    _write_json({"covariances": results}, args.output)
    return 0


def _cmd_combine(args: argparse.Namespace) -> int:
    layers = [_load_json(path) for path in args.layers]
    combiner = CostLayerCombiner(
        cols=args.cols,
        rows=args.rows,
        mode=args.mode,
        weights=args.weights,
        nan_policy=args.nan_policy,
    )
    grid = combiner.combine_to_grid(layers)
    _write_json({"grid": grid}, args.output)
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    try:
        if args.command == "snap":
            return _cmd_snap(args)
        if args.command == "covariance":
            return _cmd_covariance(args)
        if args.command == "combine":
            return _cmd_combine(args)
    except Exception as exc:
        print(f"terra-probe: error: {exc}", file=sys.stderr)
        return 1
    parser.error(f"unknown command: {args.command}")
    return 2


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())