"""
terra_probe.domains.solar_farm_patrol
=====================================
Array row inspection corridors for civilian solar-farm patrol.

Inputs are per-cell:

  * panel_density:  fraction of cell covered by panels in [0, 1].
  * row_gap_m:      clear gap between adjacent array rows, in metres.
  * slope_deg:      terrain steepness.

Cost is a *patrol difficulty* layer: lower is easier.

Two structural penalties dominate:

  * gap_risk: 0 when the gap is at or above `gap_comfort_m`, 1 when the gap is
              at or below `gap_min_m`, linear between. This is the primary
              signal because patrol robots must physically fit between rows.
  * panel coverage and slope act as secondary modifiers.

Provenance reports `infeasible_cells` (row_gap_m below `gap_min_m`) so planners
can flag sections that cannot be patrolled without leaving the array.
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

__all__ = ["SolarFarmPatrolDomain"]


@register_domain
class SolarFarmPatrolDomain(Domain):
    """Inspection-corridor difficulty for a solar farm."""

    name = "solar_farm_patrol"
    description = "Array row inspection corridor difficulty."
    required_inputs = ("panel_density", "row_gap_m", "slope_deg")

    param_spec: Dict[str, ParamSpec] = {
        "gap_weight": ParamSpec(
            float, default=0.50, minimum=0.0, maximum=1.0,
            doc="Weight on the row-gap clearance penalty.",
        ),
        "panel_weight": ParamSpec(
            float, default=0.25, minimum=0.0, maximum=1.0,
            doc="Weight on panel coverage.",
        ),
        "slope_weight": ParamSpec(
            float, default=0.25, minimum=0.0, maximum=1.0,
            doc="Weight on slope-driven risk.",
        ),
        "gap_min_m": ParamSpec(
            float, default=0.8, minimum=0.0,
            doc="Gap at or below which row traversal is infeasible.",
        ),
        "gap_comfort_m": ParamSpec(
            float, default=2.0, minimum=0.1,
            doc="Gap at or above which traversal carries no gap penalty.",
        ),
        "slope_max_deg": ParamSpec(
            float, default=12.0, minimum=1.0,
            doc="Slope at which slope risk saturates.",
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
        if p["gap_comfort_m"] <= p["gap_min_m"]:
            raise ValueError("gap_comfort_m must be > gap_min_m")
        self._check_inputs(layers, cols, rows)

        panel = normalize_clip(layers["panel_density"], 0.0, 1.0)
        slope_norm = normalize_clip(layers["slope_deg"], 0.0, p["slope_max_deg"])

        gap_min = p["gap_min_m"]
        gap_comfort = p["gap_comfort_m"]
        inv_span = 1.0 / (gap_comfort - gap_min)

        w_g = p["gap_weight"]
        w_p = p["panel_weight"]
        w_s = p["slope_weight"]
        clip = p["clip_output"]

        infeasible = 0
        cost: List[float] = []
        for gap, pd, sn in zip(layers["row_gap_m"], panel, slope_norm):
            if gap <= gap_min:
                gap_risk = 1.0
                infeasible += 1
            elif gap >= gap_comfort:
                gap_risk = 0.0
            else:
                gap_risk = (gap_comfort - gap) * inv_span

            r = w_g * gap_risk + w_p * pd + w_s * sn
            if clip:
                r = 0.0 if r < 0.0 else (1.0 if r > 1.0 else r)
            cost.append(r)

        return self._result(
            cost, p, cols=cols, rows=rows,
            extras={"infeasible_cells": infeasible},
        )