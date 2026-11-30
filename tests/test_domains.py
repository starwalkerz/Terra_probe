"""Tests for terra_probe.domains."""

from __future__ import annotations

import pytest

from terra_probe.domains import (
    DOMAIN_REGISTRY,
    AgroforestryUgvDomain,
    ForestryHarvesterDomain,
    ParamSpec,
    PeatlandSurveyDomain,
    SolarFarmPatrolDomain,
    UserDefinedDomain,
    check_layer,
    get_domain,
    list_domains,
    normalize_clip,
    normalize_minmax,
    register_domain,
    safe_divide,
    slope_from_dem,
    stamp_provenance,
)


# ---------------------------------------------------------------------------
# Registry
# ---------------------------------------------------------------------------
def test_registry_contains_all_expected_domains():
    assert set(DOMAIN_REGISTRY) == {
        "user_defined",
        "forestry_harvester",
        "agroforestry_ugv",
        "peatland_survey",
        "solar_farm_patrol",
    }


def test_list_domains_sorted():
    assert list_domains() == sorted(DOMAIN_REGISTRY)


def test_get_domain_returns_class():
    assert get_domain("forestry_harvester") is ForestryHarvesterDomain


def test_get_domain_unknown_raises():
    with pytest.raises(KeyError):
        get_domain("nope")


def test_register_domain_duplicate_raises():
    class Dup:
        name = "forestry_harvester"

    with pytest.raises(ValueError, match="duplicate"):
        register_domain(Dup)


# ---------------------------------------------------------------------------
# ParamSpec
# ---------------------------------------------------------------------------
def test_paramspec_min_max():
    spec = ParamSpec(float, minimum=0.0, maximum=1.0)
    assert spec.validate("x", 0.5) == 0.5
    with pytest.raises(ValueError, match="minimum"):
        spec.validate("x", -0.1)
    with pytest.raises(ValueError, match="maximum"):
        spec.validate("x", 1.5)


def test_paramspec_choices():
    spec = ParamSpec(str, choices=("a", "b"))
    assert spec.validate("x", "a") == "a"
    with pytest.raises(ValueError, match="choices"):
        spec.validate("x", "c")


def test_paramspec_rejects_non_finite():
    with pytest.raises(ValueError, match="finite"):
        ParamSpec(float).validate("x", float("nan"))


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def test_normalize_minmax():
    assert normalize_minmax([1, 2, 3]) == [0.0, 0.5, 1.0]


def test_normalize_minmax_constant():
    assert normalize_minmax([5, 5, 5]) == [0.0, 0.0, 0.0]


def test_normalize_clip():
    assert normalize_clip([-5, 0, 5, 15], 0, 10) == [0.0, 0.0, 0.5, 1.0]


def test_safe_divide_zero():
    assert safe_divide([1.0, 2.0, 3.0], [1.0, 0.0, 2.0]) == [1.0, 0.0, 1.5]


def test_safe_divide_length_mismatch():
    with pytest.raises(ValueError):
        safe_divide([1.0], [1.0, 2.0])


def test_check_layer_rejects_nan():
    with pytest.raises(ValueError, match="non-finite"):
        check_layer("x", [0.0, float("nan")], cols=2, rows=1)


def test_check_layer_rejects_shape():
    with pytest.raises(ValueError, match="expected 4"):
        check_layer("x", [0.0, 0.0], cols=2, rows=2)


def test_slope_from_dem_flat():
    assert slope_from_dem([0, 0, 0, 0], cols=2, rows=2, cell_size=1.0) == [0.0, 0.0, 0.0, 0.0]


def test_slope_from_dem_gradient():
    # 1 col x 2 rows, elevation rises by 1 m over 1 m -> 45 degrees everywhere.
    result = slope_from_dem([0.0, 1.0], cols=1, rows=2, cell_size=1.0, units="deg")
    for v in result:
        assert v == pytest.approx(45.0)


def test_stamp_provenance_deterministic():
    p1 = stamp_provenance("t", {"a": 1, "b": 2}, inputs=["x"])
    p2 = stamp_provenance("t", {"b": 2, "a": 1}, inputs=["x"])
    assert p1["params_digest"] == p2["params_digest"]
    p3 = stamp_provenance("t", {"a": 1, "b": 3}, inputs=["x"])
    assert p1["params_digest"] != p3["params_digest"]
    assert "civilian_scope_notice" in p1
    assert p1["inputs"] == ["x"]


# ---------------------------------------------------------------------------
# UserDefinedDomain
# ---------------------------------------------------------------------------
def test_user_defined_rejects_empty_inputs():
    with pytest.raises(ValueError, match="at least one input"):
        UserDefinedDomain([])


def test_user_defined_rejects_weights_mismatch():
    with pytest.raises(ValueError, match="weights length"):
        UserDefinedDomain(["a", "b"], weights=[0.5])


def test_user_defined_weighted_mode():
    ud = UserDefinedDomain(["a", "b"], weights=[0.5, 0.5])
    result = ud.compute(
        {"a": [1.0, 2.0, 3.0], "b": [4.0, 5.0, 6.0]},
        {"clamp": False},
        cols=3, rows=1,
    )
    assert result.cost == pytest.approx([2.5, 3.5, 4.5])
    assert result.provenance["civilian_scope_notice"]


def test_user_defined_sum_mode_without_weights():
    ud = UserDefinedDomain(["a", "b"])
    result = ud.compute(
        {"a": [0.5, 0.5], "b": [0.5, 0.5]},
        {"mode": "sum"},
        cols=2, rows=1,
    )
    assert result.cost == pytest.approx([1.0, 1.0])


def test_user_defined_weighted_without_weights_raises():
    ud = UserDefinedDomain(["a", "b"])
    with pytest.raises(ValueError, match="weighted"):
        ud.compute({"a": [0.0], "b": [0.0]}, {}, cols=1, rows=1)


def test_user_defined_unknown_param_rejected():
    ud = UserDefinedDomain(["a"], weights=[1.0])
    with pytest.raises(ValueError, match="unknown parameter"):
        ud.compute({"a": [0.0]}, {"bogus": 1}, cols=1, rows=1)


# ---------------------------------------------------------------------------
# ForestryHarvesterDomain
# ---------------------------------------------------------------------------
def test_forestry_flat_wet_is_high_cost():
    """Wet, flat, saturated ground should sit near the ceiling."""
    d = ForestryHarvesterDomain()
    result = d.compute(
        {
            "ndmi": [1.0],
            "ndwi": [1.0],
            "slope_deg": [0.0],
        },
        {},
        cols=1, rows=1,
    )
    assert result.cost[0] == pytest.approx(0.40 * 1.0 + 0.30 * 1.0 + 0.30 * 0.0)


def test_forestry_steep_slope_zeros_bog_penalty():
    """On steep ground, bog_penalty collapses to zero even with wet input."""
    d = ForestryHarvesterDomain()
    result = d.compute(
        {"ndmi": [1.0], "ndwi": [1.0], "slope_deg": [30.0]},
        {},
        cols=1, rows=1,
    )
    # wetness=1.0 -> 0.40. bog=0 -> 0.0. bearing=1.0 -> 0.30. total=0.70.
    assert result.cost[0] == pytest.approx(0.70)


def test_forestry_slope_steep_le_flat_rejected():
    d = ForestryHarvesterDomain()
    with pytest.raises(ValueError, match="slope_steep_deg"):
        d.compute(
            {"ndmi": [0.0], "ndwi": [0.0], "slope_deg": [0.0]},
            {"slope_flat_deg": 10.0, "slope_steep_deg": 5.0},
            cols=1, rows=1,
        )


# ---------------------------------------------------------------------------
# AgroforestryUgvDomain
# ---------------------------------------------------------------------------
def test_agroforestry_gnss_degraded_count():
    d = AgroforestryUgvDomain()
    result = d.compute(
        {
            "canopy_cover":   [0.10, 0.70, 0.95],
            "understory_density": [0.0, 0.0, 0.0],
            "slope_deg":      [0.0, 0.0, 0.0],
        },
        {},
        cols=3, rows=1,
    )
    # threshold default 0.70 -> two cells at or above threshold
    assert result.provenance["gnss_degraded_cells"] == 2


def test_agroforestry_canopy_exponent_amplifies():
    d = AgroforestryUgvDomain()
    layers = {
        "canopy_cover": [0.5],
        "understory_density": [0.0],
        "slope_deg": [0.0],
    }
    linear = d.compute(layers, {"canopy_exponent": 1.0}, cols=1, rows=1)
    squared = d.compute(layers, {"canopy_exponent": 2.0}, cols=1, rows=1)
    assert squared.cost[0] < linear.cost[0]


# ---------------------------------------------------------------------------
# PeatlandSurveyDomain
# ---------------------------------------------------------------------------
def test_peatland_flat_dem_neutral_elevation():
    d = PeatlandSurveyDomain()
    result = d.compute(
        {
            "moisture": [0.0],
            "elevation_m": [50.0],
            "slope_deg": [0.0],
        },
        {},
        cols=1, rows=1,
    )
    # Constant DEM -> low_factor = 0.5, w_e = 0.25 -> contribution 0.125
    assert result.cost[0] == pytest.approx(0.125)
    assert result.provenance["elevation_range_m"] == [50.0, 50.0]


def test_peatland_elevation_preference_high_vs_low():
    d = PeatlandSurveyDomain()
    layers = {
        "moisture": [0.0, 0.0],
        "elevation_m": [100.0, 300.0],
        "slope_deg": [0.0, 0.0],
    }
    high = d.compute(layers, {"elevation_preference": "high"}, cols=2, rows=1)
    low = d.compute(layers, {"elevation_preference": "low"}, cols=2, rows=1)
    # 'high' penalizes low ground; 'low' penalizes high ground
    assert high.cost[0] > high.cost[1]
    assert low.cost[0] < low.cost[1]


# ---------------------------------------------------------------------------
# SolarFarmPatrolDomain
# ---------------------------------------------------------------------------
def test_solar_gap_interpolation_diagnostic():
    """The single most diagnostic test in the domains suite."""
    d = SolarFarmPatrolDomain()
    result = d.compute(
        {
            "panel_density": [0.0, 0.0, 0.0],
            "row_gap_m":     [0.5, 1.4, 5.0],
            "slope_deg":     [0.0, 0.0, 0.0],
        },
        {"gap_min_m": 0.8, "gap_comfort_m": 2.0},
        cols=3, rows=1,
    )
    # gap 0.5 <= 0.8 -> infeasible, gap_risk=1.0 -> cost = 0.50
    # gap 1.4 -> gap_risk = (2.0-1.4)/(2.0-0.8) = 0.5 -> cost = 0.25
    # gap 5.0 >= 2.0 -> gap_risk=0.0 -> cost = 0.0
    assert result.cost[0] == pytest.approx(0.50)
    assert result.cost[1] == pytest.approx(0.25)
    assert result.cost[2] == pytest.approx(0.00)
    assert result.provenance["infeasible_cells"] == 1


def test_solar_gap_comfort_le_min_rejected():
    d = SolarFarmPatrolDomain()
    with pytest.raises(ValueError, match="gap_comfort_m"):
        d.compute(
            {
                "panel_density": [0.0],
                "row_gap_m": [1.0],
                "slope_deg": [0.0],
            },
            {"gap_min_m": 2.0, "gap_comfort_m": 1.0},
            cols=1, rows=1,
        )


# ---------------------------------------------------------------------------
# Cross-domain invariants
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    "domain,layers",
    [
        (ForestryHarvesterDomain, {"ndmi": [0.0], "ndwi": [0.0], "slope_deg": [0.0]}),
        (AgroforestryUgvDomain, {"canopy_cover": [0.0], "understory_density": [0.0], "slope_deg": [0.0]}),
        (PeatlandSurveyDomain, {"moisture": [0.0], "elevation_m": [0.0], "slope_deg": [0.0]}),
        (SolarFarmPatrolDomain, {"panel_density": [0.0], "row_gap_m": [5.0], "slope_deg": [0.0]}),
    ],
)
def test_domain_provenance_preserved(domain, layers):
    d = domain()
    result = d.compute(layers, {}, cols=1, rows=1)
    prov = result.provenance
    assert prov["domain"] == d.name
    assert prov["terra_probe_version"] == "1.0.0"
    assert "civilian_scope_notice" in prov
    assert "params_digest" in prov
    assert "generated_at" in prov


@pytest.mark.parametrize(
    "domain,layers",
    [
        (ForestryHarvesterDomain, {"ndmi": [0.0], "ndwi": [0.0], "slope_deg": [0.0]}),
        (AgroforestryUgvDomain, {"canopy_cover": [0.0], "understory_density": [0.0], "slope_deg": [0.0]}),
        (PeatlandSurveyDomain, {"moisture": [0.0], "elevation_m": [0.0], "slope_deg": [0.0]}),
        (SolarFarmPatrolDomain, {"panel_density": [0.0], "row_gap_m": [5.0], "slope_deg": [0.0]}),
    ],
)
def test_domain_rejects_nan_input(domain, layers):
    d = domain()
    key = next(iter(layers))
    bad = {**layers, key: [float("nan")]}
    with pytest.raises(ValueError, match="non-finite"):
        d.compute(bad, {}, cols=1, rows=1)