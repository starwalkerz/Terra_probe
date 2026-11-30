"""
terra_probe.domains._common
===========================
Shared scaffolding for civilian domain annotation modules.

A "domain" is a pure-Python recipe that knows:
  1. Which input layers it requires (e.g. "slope", "ndmi", "ndwi").
  2. How to validate and normalize its parameters.
  3. How to fuse validated input layers into a scalar cost layer.
  4. How to stamp provenance (domain, version, params, civil-scope notice)
     onto the output.

The base is deliberately framework-free: it runs in notebooks, in the CLI, or
wired into the integrations tier without importing NumPy, GDAL, or ROS.
"""

from __future__ import annotations

import hashlib
import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field, asdict
from datetime import datetime, timezone
from typing import Any, Callable, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple, Type

from ..core import CostLayerCombiner, CostCombineMode

__all__ = [
    "CIVILIAN_SCOPE_NOTICE",
    "ParamSpec",
    "DomainResult",
    "Domain",
    "DOMAIN_REGISTRY",
    "register_domain",
    "get_domain",
    "list_domains",
    "check_layer",
    "normalize_minmax",
    "normalize_clip",
    "safe_divide",
    "slope_from_dem",
    "stamp_provenance",
]

CIVILIAN_SCOPE_NOTICE = (
    "Civilian-use annotation. Terra_Probe domains are scoped to non-combat "
    "survey, inspection, and environmental monitoring. Outputs must not be "
    "used for targeting, weaponization, or any EU dual-use prohibited purpose."
)

_VERSION = "1.0.0"


# ---------------------------------------------------------------------------
# Parameter schema
# ---------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class ParamSpec:
    """Declarative spec for a single domain parameter."""

    type: Type = float
    default: Any = None
    minimum: Optional[float] = None
    maximum: Optional[float] = None
    choices: Optional[Tuple[Any, ...]] = None
    doc: str = ""

    def validate(self, name: str, value: Any) -> Any:
        try:
            v = self.type(value) if self.type in (int, float, str, bool) else value
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{name}: cannot coerce {value!r} to {self.type.__name__}") from exc
        if self.type in (int, float):
            if not math.isfinite(v):
                raise ValueError(f"{name} must be finite, got {v!r}")
            if self.minimum is not None and v < self.minimum:
                raise ValueError(f"{name}={v} < minimum {self.minimum}")
            if self.maximum is not None and v > self.maximum:
                raise ValueError(f"{name}={v} > maximum {self.maximum}")
        if self.choices is not None and v not in self.choices:
            raise ValueError(f"{name}={v!r} not in choices {self.choices}")
        return v


# ---------------------------------------------------------------------------
# Result envelope
# ---------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class DomainResult:
    """Serializable output of a domain computation."""

    name: str
    cost: List[float]          # flat, row-major
    cols: int
    rows: int
    params: Dict[str, Any]
    provenance: Dict[str, Any]

    def to_json(self) -> Dict[str, Any]:
        return asdict(self)

    def to_grid(self) -> List[List[float]]:
        return [self.cost[r * self.cols : (r + 1) * self.cols] for r in range(self.rows)]


# ---------------------------------------------------------------------------
# Base class
# ---------------------------------------------------------------------------
class Domain(ABC):
    """Base class for all civilian domains."""

    name: str = "abstract"
    description: str = ""
    required_inputs: Tuple[str, ...] = ()
    param_spec: Dict[str, ParamSpec] = {}

    # -- public API ------------------------------------------------------
    def validate_params(self, params: Optional[Mapping[str, Any]]) -> Dict[str, Any]:
        """Merge user params with defaults, then validate each field."""
        params = dict(params or {})
        unknown = set(params) - set(self.param_spec)
        if unknown:
            raise ValueError(f"{self.name}: unknown parameter(s): {sorted(unknown)}")
        resolved: Dict[str, Any] = {}
        for key, spec in self.param_spec.items():
            value = params.get(key, spec.default)
            if value is None and spec.default is None:
                raise ValueError(f"{self.name}: required parameter '{key}' not provided")
            resolved[key] = spec.validate(key, value)
        return resolved

    @abstractmethod
    def compute(
        self,
        layers: Mapping[str, Sequence[float]],
        params: Mapping[str, Any],
        *,
        cols: int,
        rows: int,
    ) -> DomainResult:
        """Fuse the required input layers into a cost surface."""

    # -- helpers ---------------------------------------------------------
    def _check_inputs(self, layers: Mapping[str, Sequence[float]], cols: int, rows: int) -> None:
        missing = [k for k in self.required_inputs if k not in layers]
        if missing:
            raise ValueError(f"{self.name}: missing required layer(s): {missing}")
        for key in self.required_inputs:
            check_layer(key, layers[key], cols, rows)

    def _result(
        self,
        cost: Sequence[float],
        params: Mapping[str, Any],
        *,
        cols: int,
        rows: int,
        extras: Optional[Mapping[str, Any]] = None,
    ) -> DomainResult:
        provenance = stamp_provenance(self.name, params, inputs=self.required_inputs)
        if extras:
            provenance.update(extras)
        return DomainResult(
            name=self.name,
            cost=list(cost),
            cols=cols,
            rows=rows,
            params=dict(params),
            provenance=provenance,
        )


# ---------------------------------------------------------------------------
# Registry
# ---------------------------------------------------------------------------
DOMAIN_REGISTRY: Dict[str, Type[Domain]] = {}


def register_domain(cls: Type[Domain]) -> Type[Domain]:
    """Class decorator that registers a domain by its `name` attribute."""
    if not cls.name or cls.name == "abstract":
        raise ValueError(f"{cls.__name__} must define a non-empty `name`")
    if cls.name in DOMAIN_REGISTRY:
        raise ValueError(f"duplicate domain name: {cls.name!r}")
    DOMAIN_REGISTRY[cls.name] = cls
    return cls


def get_domain(name: str) -> Type[Domain]:
    if name not in DOMAIN_REGISTRY:
        raise KeyError(f"unknown domain {name!r}; known: {sorted(DOMAIN_REGISTRY)}")
    return DOMAIN_REGISTRY[name]


def list_domains() -> List[str]:
    return sorted(DOMAIN_REGISTRY)


# ---------------------------------------------------------------------------
# Layer helpers
# ---------------------------------------------------------------------------
def check_layer(name: str, layer: Sequence[float], cols: int, rows: int) -> None:
    """Reject NaN/inf and shape mismatches at the boundary."""
    if cols <= 0 or rows <= 0:
        raise ValueError("cols and rows must be > 0")
    expected = cols * rows
    if len(layer) != expected:
        raise ValueError(f"layer {name!r} has {len(layer)} cells, expected {expected}")
    for i, v in enumerate(layer):
        if not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f"layer {name!r} cell {i} is non-finite: {v!r}")


def normalize_minmax(layer: Sequence[float]) -> List[float]:
    """Min-max normalize to [0, 1]; degenerate layers map to 0.0."""
    lo, hi = min(layer), max(layer)
    if hi == lo:
        return [0.0] * len(layer)
    span = hi - lo
    return [(v - lo) / span for v in layer]


def normalize_clip(layer: Sequence[float], lo: float, hi: float) -> List[float]:
    """Clip to [lo, hi] then rescale to [0, 1]."""
    if hi <= lo:
        raise ValueError("hi must be > lo")
    span = hi - lo
    return [min(max(v - lo, 0.0), span) / span for v in layer]


def safe_divide(num: Sequence[float], den: Sequence[float], eps: float = 1e-9) -> List[float]:
    if len(num) != len(den):
        raise ValueError("numerator and denominator must have equal length")
    return [n / d if abs(d) > eps else 0.0 for n, d in zip(num, den)]


def slope_from_dem(
    elevation: Sequence[float],
    cols: int,
    rows: int,
    cell_size: float,
    *,
    units: str = "deg",
) -> List[float]:
    """Finite-difference slope from a flat row-major DEM.

    Uses central differences in the interior and one-sided differences on the
    boundary, which is adequate for cost-layer uses but is not a substitute for
    a proper DEM-derived slope product.
    """
    if cell_size <= 0:
        raise ValueError("cell_size must be > 0")
    if units not in ("deg", "rad", "pct"):
        raise ValueError("units must be 'deg', 'rad', or 'pct'")

    def at(c: int, r: int) -> float:
        return elevation[r * cols + c]

    out: List[float] = []
    for r in range(rows):
        for c in range(cols):
            if c == 0:
                dzdx = (at(c + 1, r) - at(c, r)) / cell_size if cols > 1 else 0.0
            elif c == cols - 1:
                dzdx = (at(c, r) - at(c - 1, r)) / cell_size
            else:
                dzdx = (at(c + 1, r) - at(c - 1, r)) / (2 * cell_size)

            if r == 0:
                dzdy = (at(c, r + 1) - at(c, r)) / cell_size if rows > 1 else 0.0
            elif r == rows - 1:
                dzdy = (at(c, r) - at(c, r - 1)) / cell_size
            else:
                dzdy = (at(c, r + 1) - at(c, r - 1)) / (2 * cell_size)

            rad = math.atan(math.hypot(dzdx, dzdy))
            if units == "rad":
                out.append(rad)
            elif units == "deg":
                out.append(math.degrees(rad))
            else:  # pct
                out.append(math.tan(rad) * 100.0)
    return out


def stamp_provenance(
    domain: str,
    params: Mapping[str, Any],
    *,
    inputs: Sequence[str],
    extras: Optional[Mapping[str, Any]] = None,
) -> Dict[str, Any]:
    """Deterministic provenance envelope for a domain result."""
    param_blob = repr(sorted((k, repr(v)) for k, v in params.items())).encode("utf-8")
    digest = hashlib.sha256(param_blob).hexdigest()[:16]
    prov: Dict[str, Any] = {
        "domain": domain,
        "terra_probe_version": _VERSION,
        "inputs": list(inputs),
        "params_digest": digest,
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "civilian_scope_notice": CIVILIAN_SCOPE_NOTICE,
    }
    if extras:
        prov.update(extras)
    return prov