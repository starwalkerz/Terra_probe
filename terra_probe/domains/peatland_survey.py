"""
terra_probe.domains.peatland_survey
===================================
Mire and wetland surface moisture and elevation transects for civilian
peatland surveys.

Cost is a *survey difficulty* layer: lower is easier to traverse or occupy.

  * moisture:      0 -> dry, 1 -> saturated. Feeds the sink risk directly.
  * elevation_m:   used to derive a low-ground factor. Higher ground is
                   preferred by default; set `elevation_preference="low"` to
                   invert for cases where you specifically want to visit the
                   lowest points (e.g. drainage-channel inspection).
  * slope_deg:     steep peat hags are slow and risky.

Degenerate elevation layers (all cells equal) yield a neutral 0.5 factor
instead of a misleading 1.0, so a flat DEM does not silently mark the whole
tile as low-ground.
"""

from __future__ import annotations

from typing import Any, Dict, List, Mapping, Sequence

from ._common import (
    Domain,
    DomainResult,
    ParamSpec,
    normalize_clip,
    register_domain,
)

__all__ = ["PeatlandSurveyDomain"]


@register_domain
class PeatlandSurveyDomain(Domain):
    """Survey difficulty for peatland / mire environments."""

    name = "peatland_survey"
    description = "Mire/wetland moisture and elevation survey cost."
    required_inputs = ("moisture", "elevation_m", "slope_deg")

    param_spec: Dict[str, ParamSpec] = {
        "moisture_weight": ParamSpec(
            float, default=0.55, minimum=0.0, maximum=1.0,
            doc="Weight on surface moisture (sink risk).",
        ),
        "elevation_weight": ParamSpec(
            float, default=0.25, minimum=0.0, maximum=1.0,
            doc="Weight on the low-elevation penalty.",
        ),
        "slope_weight": ParamSpec(
            float, default=0.20, minimum=0.0, maximum=1.0,
            doc="Weight on slope-driven traverse risk.",
        ),
        "slope_max_deg": ParamSpec(
            float, default=10.0, minimum=1.0,
            doc="Slope at which slope risk saturates.",
        ),
        "elevation_preference": ParamSpec(
            str, default="high", choices=("high", "low"),
            doc="'high' prefers high ground; 'low' prefers the lowest transect.",
        ),
        "clip_output": ParamSpec(bool, default=True),
    }

    def compute(
        self,
        layers: Mapping[str, Sequence[float]],
        params: Mapping[str, Any],
        *,
        cols: int,
        rows: int,
    ) -> DomainResult:
        p = self.validate_params(params)
        self._check_inputs(layers, cols, rows)

        moisture = normalize_clip(layers["moisture"], 0.0, 1.0)
        slope_norm = normalize_clip(layers["slope_deg"], 0.0, p["slope_max_deg"])

        elev = layers["elevation_m"]
        e_min, e_max = min(elev), max(elev)
        if e_max == e_min:
            low_factor = [0.5] * (cols * rows)
        elif p["elevation_preference"] == "high":
            span = e_max - e_min
            low_factor = [(e_max - v) / span for v in elev]
        else:  # "low"
            span = e_max - e_min
            low_factor = [(v - e_min) / span for v in elev]

        w_m = p["moisture_weight"]
        w_e = p["elevation_weight"]
        w_s = p["slope_weight"]
        clip = p["clip_output"]

        cost: List[float] = []
        for m, lo, sn in zip(moisture, low_factor, slope_norm):
            r = w_m * m + w_e * lo + w_s * sn
            if clip:
                r = 0.0 if r < 0.0 else (1.0 if r > 1.0 else r)
            cost.append(r)

        return self._result(
            cost, p, cols=cols, rows=rows,
            extras={"elevation_range_m": [e_min, e_max]},
        )