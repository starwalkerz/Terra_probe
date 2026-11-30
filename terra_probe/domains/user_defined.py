"""
terra_probe.domains.user_defined
================================
User-configured domain that fuses arbitrary named input layers with
weights, mode, and optional clamping.
"""

from __future__ import annotations

from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

from ..core import CostLayerCombiner, CostCombineMode
from ._common import (
    Domain,
    DomainResult,
    ParamSpec,
    check_layer,
    normalize_clip,
    register_domain,
)

_SAFE_MODES = (
    CostCombineMode.WEIGHTED,
    CostCombineMode.SUM,
    CostCombineMode.MAX,
    CostCombineMode.MIN,
)


@register_domain
class UserDefinedDomain(Domain):
    """Fuse user-named layers. Configure at construction, not per-call."""

    name = "user_defined"
    description = "Fuse user-named input layers into a cost surface."
    required_inputs: Tuple[str, ...] = ()

    param_spec: Dict[str, ParamSpec] = {
        "mode": ParamSpec(str, default=CostCombineMode.WEIGHTED, choices=_SAFE_MODES),
        "clamp": ParamSpec(bool, default=True),
    }

    def __init__(
        self,
        inputs: Sequence[str],
        weights: Optional[Sequence[float]] = None,
        *,
        clamp_range: Tuple[float, float] = (0.0, 1.0),
    ) -> None:
        if not inputs:
            raise ValueError("at least one input layer name is required")
        self.inputs: Tuple[str, ...] = tuple(inputs)
        self.required_inputs = self.inputs
        self.weights: Optional[Tuple[float, ...]] = (
            tuple(float(w) for w in weights) if weights is not None else None
        )
        if self.weights is not None and len(self.weights) != len(self.inputs):
            raise ValueError(
                f"weights length {len(self.weights)} does not match inputs {len(self.inputs)}"
            )
        if clamp_range[1] <= clamp_range[0]:
            raise ValueError("clamp_range upper must be > lower")
        self.clamp_range = (float(clamp_range[0]), float(clamp_range[1]))

    # ------------------------------------------------------------------
    def compute(
        self,
        layers: Mapping[str, Sequence[float]],
        params: Mapping[str, Any],
        *,
        cols: int,
        rows: int,
    ) -> DomainResult:
        validated = self.validate_params(params)
        mode = validated["mode"]
        self._check_inputs(layers, cols, rows)

        if mode == CostCombineMode.WEIGHTED and self.weights is None:
            raise ValueError("user_defined: weighted mode requires `weights` at construction")

        ordered: List[List[float]] = [list(layers[k]) for k in self.inputs]
        if validated["clamp"]:
            lo, hi = self.clamp_range
            ordered = [normalize_clip(layer, lo, hi) for layer in ordered]

        combiner = CostLayerCombiner(
            cols=cols,
            rows=rows,
            mode=mode,
            weights=list(self.weights) if mode == CostCombineMode.WEIGHTED else None,
            nan_policy="reject",
        )
        cost = combiner.combine(ordered)

        return self._result(
            cost,
            {**validated, "inputs": list(self.inputs), "weights": self.weights},
            cols=cols,
            rows=rows,
        )