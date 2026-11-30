"""
terra_probe.domains.agroforestry_ugv
====================================
Canopy GNSS attenuation and understory resistance for a civilian UGV.

Inputs are assumed to be pre-normalized in [0, 1]:

  * canopy_cover:        0 -> open sky, 1 -> closed canopy.
  * understory_density:  0 -> clear forest floor, 1 -> dense shrub.
  * slope_deg:           terrain steepness.

GNSS degradation scales non-linearly with canopy, so the model uses a squared
canopy term (configurable via `canopy_exponent`) to keep open-sky cells
cheap while pushing dense-canopy cells toward the ceiling. Understory
resistance is linear.

The provenance block reports `gnss_degraded_cells`, i.e. the number of cells
whose canopy cover is at or above `gnss_fail_canopy`. That count is intended
for downstream mission-planning sanity checks; it does not affect the cost
surface.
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

__all__ = ["AgroforestryUgvDomain"]


@register_domain
class AgroforestryUgvDomain(Domain):
    """GNSS attenuation and understory resistance for a UGV."""

    name = "agroforestry_ugv"
    description = "Canopy GNSS attenuation and understory resistance."
    required_inputs = ("canopy_cover", "understory_density", "slope_deg")

    param_spec: Dict[str, ParamSpec] = {
        "canopy_weight": ParamSpec(
            float, default=0.45, minimum=0.0, maximum=1.0,
            doc="Weight on the canopy GNSS-attenuation penalty.",
        ),
        "understory_weight": ParamSpec(
            float, default=0.35, minimum=0.0, maximum=1.0,
            doc="Weight on understory mechanical resistance.",
        ),
        "slope_weight": ParamSpec(
            float, default=0.20, minimum=0.0, maximum=1.0,
            doc="Weight on slope-driven risk.",
        ),
        "canopy_exponent": ParamSpec(
            float, default=2.0, minimum=0.5, maximum=4.0,
            doc="Power applied to normalized canopy (>=1 emphasizes dense canopy).",
        ),
        "slope_max_deg": ParamSpec(
            float, default=20.0, minimum=1.0,
            doc="Slope at which slope risk saturates to 1.0.",
        ),
        "gnss_fail_canopy": ParamSpec(
            float, default=0.70, minimum=0.0, maximum=1.0,
            doc="Canopy threshold above which GNSS is reported as degraded.",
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

        canopy = normalize_clip(layers["canopy_cover"], 0.0, 1.0)
        understory = normalize_clip(layers["understory_density"], 0.0, 1.0)
        slope_norm = normalize_clip(layers["slope_deg"], 0.0, p["slope_max_deg"])

        exp = p["canopy_exponent"]
        w_c = p["canopy_weight"]
        w_u = p["understory_weight"]
        w_s = p["slope_weight"]
        clip = p["clip_output"]

        degraded = 0
        threshold = p["gnss_fail_canopy"]
        cost: List[float] = []

        for c, u, s in zip(canopy, understory, slope_norm):
            if c >= threshold:
                degraded += 1
            r = w_c * (c ** exp) + w_u * u + w_s * s
            if clip:
                r = 0.0 if r < 0.0 else (1.0 if r > 1.0 else r)
            cost.append(r)

        return self._result(
            cost, p, cols=cols, rows=rows,
            extras={"gnss_degraded_cells": degraded},
        )