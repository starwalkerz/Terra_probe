"""
terra_probe.domains.forestry_harvester
======================================
Soft-ground and bog bearing risk for civilian forestry harvesters.

Combines three field observations into a single traversal-cost layer:

  * NDMI  (Normalized Difference Moisture Index): high -> moist vegetation,
          low -> dry vegetation or bare soil.
  * NDWI  (Normalized Difference Water Index):  high -> open water / saturated soil.
  * slope_deg:                                  steep ground amplifies bearing risk.

Two coupled penalties are fused:

  * wetness         = 0.5*NDWI_norm + 0.5*NDMI_norm
  * bog_penalty     = wetness * flatness, where flatness is 1 when slope is below
                      `slope_flat_deg` and falls to 0 at `slope_steep_deg`.
  * bearing_risk    = normalize_clip(slope_deg, 0, slope_steep_deg)

cost = wet_weight*wetness + bog_weight*bog_penalty + bearing_weight*bearing_risk,
clipped to [0, 1] by default so it round-trips through CostLayerCombiner and
the ROS 2 OccupancyGrid integration without further rescaling.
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

__all__ = ["ForestryHarvesterDomain"]


def _flatness(slope_deg: float, flat_deg: float, steep_deg: float) -> float:
    """1.0 at or below `flat_deg`, 0.0 at or above `steep_deg`, linear between."""
    if slope_deg <= flat_deg:
        return 1.0
    if slope_deg >= steep_deg:
        return 0.0
    return (steep_deg - slope_deg) / (steep_deg - flat_deg)


@register_domain
class ForestryHarvesterDomain(Domain):
    """Bog and soft-ground bearing risk from NDMI, NDWI, and slope."""

    name = "forestry_harvester"
    description = "Soft-ground/bog bearing risk from NDMI, NDWI, and slope."
    required_inputs = ("ndmi", "ndwi", "slope_deg")

    param_spec: Dict[str, ParamSpec] = {
        "wet_weight": ParamSpec(
            float, default=0.40, minimum=0.0, maximum=1.0,
            doc="Weight on the combined wetness signal.",
        ),
        "bog_weight": ParamSpec(
            float, default=0.30, minimum=0.0, maximum=1.0,
            doc="Weight on the wet+flat bog-forming penalty.",
        ),
        "bearing_weight": ParamSpec(
            float, default=0.30, minimum=0.0, maximum=1.0,
            doc="Weight on the slope-driven bearing penalty.",
        ),
        "slope_flat_deg": ParamSpec(
            float, default=3.0, minimum=0.1,
            doc="Slope at or below which terrain counts as 'flat' for bog risk.",
        ),
        "slope_steep_deg": ParamSpec(
            float, default=15.0, minimum=1.0,
            doc="Slope at which bearing risk saturates to 1.0.",
        ),
        "clip_output": ParamSpec(
            bool, default=True,
            doc="Clamp the fused cost to [0, 1].",
        ),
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
        if p["slope_steep_deg"] <= p["slope_flat_deg"]:
            raise ValueError("slope_steep_deg must be > slope_flat_deg")
        self._check_inputs(layers, cols, rows)

        ndmi_norm = normalize_clip(layers["ndmi"], -1.0, 1.0)
        ndwi_norm = normalize_clip(layers["ndwi"], -1.0, 1.0)
        slope_norm = normalize_clip(layers["slope_deg"], 0.0, p["slope_steep_deg"])

        w_wet = p["wet_weight"]
        w_bog = p["bog_weight"]
        w_brg = p["bearing_weight"]
        clip = p["clip_output"]

        cost: List[float] = []
        for m, w, s, sn in zip(ndmi_norm, ndwi_norm, layers["slope_deg"], slope_norm):
            wetness = 0.5 * w + 0.5 * m
            bog = wetness * _flatness(s, p["slope_flat_deg"], p["slope_steep_deg"])
            r = w_wet * wetness + w_bog * bog + w_brg * sn
            if clip:
                r = 0.0 if r < 0.0 else (1.0 if r > 1.0 else r)
            cost.append(r)

        return self._result(cost, p, cols=cols, rows=rows)