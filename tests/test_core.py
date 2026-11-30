"""Tests for terra_probe.core."""

from __future__ import annotations

import json
import math

import pytest

from terra_probe import core
from terra_probe.core import (
    CostCombineMode,
    CostLayerCombiner,
    CovarianceBuilder,
    GeoPoint,
    GeoTransform,
    GridSnapper,
    IntegrityFlag,
    build_covariance_2d,
    build_covariance_3d,
    main,
)


# ---------------------------------------------------------------------------
# GeoPoint
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    "field,value",
    [
        ("lon", float("nan")),
        ("lat", float("inf")),
        ("alt", float("-inf")),
        ("sigma_lon", float("nan")),
    ],
)
def test_geopoint_rejects_non_finite(field, value):
    kwargs = {"lon": 0.0, "lat": 0.0, **{field: value}}
    with pytest.raises(ValueError, match="finite"):
        GeoPoint(**kwargs)


@pytest.mark.parametrize("field", ["sigma_lon", "sigma_lat", "sigma_alt"])
def test_geopoint_rejects_non_positive_sigma(field):
    with pytest.raises(ValueError, match="sigma"):
        GeoPoint(lon=0.0, lat=0.0, **{field: 0.0})


@pytest.mark.parametrize(
    "flag,valid",
    [
        (IntegrityFlag.NONE, True),
        (IntegrityFlag.DEAD_RECKONING, True),
        (IntegrityFlag.LOW_SATELLITES, True),
        (IntegrityFlag.HIGH_HDOP, True),
        (IntegrityFlag.OUTLIER, True),
        (IntegrityFlag.MANUAL_OVERRIDE, True),
        (IntegrityFlag.NO_FIX, False),
        (IntegrityFlag.NON_FINITE, False),
        (IntegrityFlag.OUT_OF_BOUNDS, False),
        (IntegrityFlag.NO_FIX | IntegrityFlag.OUTLIER, False),
    ],
)
def test_geopoint_is_valid(flag, valid):
    assert GeoPoint(lon=0.0, lat=0.0, integrity=flag).is_valid() is valid


# ---------------------------------------------------------------------------
# GeoTransform
# ---------------------------------------------------------------------------
def test_geotransform_rejects_positive_pixel_height():
    with pytest.raises(ValueError, match="pixel_height"):
        GeoTransform(x_origin=0.0, y_origin=0.0, pixel_width=0.01, pixel_height=0.01)


def test_geotransform_rejects_non_positive_pixel_width():
    with pytest.raises(ValueError, match="pixel_width"):
        GeoTransform(x_origin=0.0, y_origin=0.0, pixel_width=0.0, pixel_height=-0.01)


def test_geotransform_roundtrip_center():
    gt = GeoTransform(x_origin=0.0, y_origin=0.0, pixel_width=0.01, pixel_height=-0.01)
    col, row = gt.lonlat_to_pixel(0.015, -0.015)
    assert (col, row) == (1, 1)
    lon, lat = gt.pixel_to_lonlat(col, row, center=True)
    assert lon == pytest.approx(0.015)
    assert lat == pytest.approx(-0.015)


# ---------------------------------------------------------------------------
# GridSnapper
# ---------------------------------------------------------------------------
@pytest.fixture
def snapper():
    return GridSnapper(
        transform=GeoTransform(0.0, 0.0, 0.01, -0.01),
        cols=10,
        rows=10,
    )


def test_snapper_inside(snapper):
    p = GeoPoint(lon=0.005, lat=-0.005)
    assert snapper.snap(p) == (0, 0)


def test_snapper_outside_above(snapper):
    assert snapper.snap(GeoPoint(lon=0.005, lat=0.005)) is None


def test_snapper_outside_right(snapper):
    assert snapper.snap(GeoPoint(lon=0.20, lat=-0.005)) is None


def test_snapper_invalid_point(snapper):
    p = GeoPoint(lon=0.005, lat=-0.005, integrity=IntegrityFlag.NO_FIX)
    assert snapper.snap(p) is None


def test_snapper_snap_many_preserves_order_and_nones(snapper):
    points = [
        GeoPoint(lon=0.005, lat=-0.005),                         # inside
        GeoPoint(lon=5.0, lat=5.0),                              # outside
        GeoPoint(lon=0.05, lat=-0.05),                           # inside
        GeoPoint(lon=0.005, lat=-0.005, integrity=IntegrityFlag.NO_FIX),  # invalid
    ]
    assert snapper.snap_many(points) == [(0, 0), None, (5, 5), None]


def test_snapper_snapped_point_preserves_provenance(snapper):
    original = GeoPoint(
        lon=0.005, lat=-0.005, alt=12.0,
        sigma_lon=2.0, sigma_lat=2.0, sigma_alt=3.0,
        timestamp="2026-01-01T00:00:00Z",
        provenance={"source": "unit-test"},
    )
    snapped = snapper.snapped_point(original)
    assert snapped is not None
    assert snapped.lon == pytest.approx(0.005)
    assert snapped.lat == pytest.approx(-0.005)
    assert snapped.alt == original.alt
    assert snapped.sigma_lon == original.sigma_lon
    assert snapped.timestamp == original.timestamp
    assert snapped.provenance["source"] == "unit-test"
    assert snapped.provenance["snapped"] is True


# ---------------------------------------------------------------------------
# Covariance
# ---------------------------------------------------------------------------
def test_build_covariance_2d_values():
    p = GeoPoint(lon=0.0, lat=0.0, sigma_lon=2.0, sigma_lat=3.0, rho_lonlat=0.5)
    cov = build_covariance_2d(p)
    assert cov[0][0] == pytest.approx(4.0)
    assert cov[1][1] == pytest.approx(9.0)
    assert cov[0][1] == pytest.approx(3.0)
    assert cov[1][0] == cov[0][1]


def test_build_covariance_3d_symmetric():
    p = GeoPoint(
        lon=0.0, lat=0.0,
        sigma_lon=1.0, sigma_lat=2.0, sigma_alt=3.0,
        rho_lonlat=0.1, rho_lonalt=0.2, rho_latlat=0.3,
    )
    cov = build_covariance_3d(p)
    for i in range(3):
        for j in range(3):
            assert cov[i][j] == pytest.approx(cov[j][i])


def test_covariance_builder_rejects_bad_dim():
    with pytest.raises(ValueError, match="dimension"):
        CovarianceBuilder(dimension=4)


def test_covariance_builder_as_numpy_requires_numpy(monkeypatch):
    monkeypatch.setattr(core, "_HAS_NUMPY", False)
    with pytest.raises(RuntimeError, match="NumPy"):
        CovarianceBuilder(as_numpy=True)


# ---------------------------------------------------------------------------
# CostLayerCombiner
# ---------------------------------------------------------------------------
def test_combine_sum():
    c = CostLayerCombiner(cols=2, rows=2, mode=CostCombineMode.SUM)
    assert c.combine([[[1, 2], [3, 4]], [[10, 20], [30, 40]]]) == [11, 22, 33, 44]


def test_combine_weighted():
    c = CostLayerCombiner(cols=2, rows=2, mode=CostCombineMode.WEIGHTED, weights=[0.5, 0.5])
    assert c.combine([[[1, 2], [3, 4]], [[10, 20], [30, 40]]]) == [5.5, 11.0, 16.5, 22.0]


def test_combine_max_min_product():
    layers = [[[1, 2], [3, 4]], [[4, 3], [2, 1]]]
    assert CostLayerCombiner(cols=2, rows=2, mode="max").combine(layers) == [4, 3, 3, 4]
    assert CostLayerCombiner(cols=2, rows=2, mode="min").combine(layers) == [1, 2, 2, 1]
    assert CostLayerCombiner(cols=2, rows=2, mode="product").combine(layers) == [4, 6, 6, 4]


def test_combine_empty_layers_rejected():
    with pytest.raises(ValueError, match="at least one layer"):
        CostLayerCombiner(cols=2, rows=2).combine([])


def test_combine_shape_mismatch():
    with pytest.raises(ValueError, match="expected 4"):
        CostLayerCombiner(cols=2, rows=2).combine([[[1, 2, 3]]])


def test_combine_weighted_without_weights_rejected():
    with pytest.raises(ValueError, match="weights"):
        CostLayerCombiner(cols=2, rows=2, mode="weighted")


def test_combine_weighted_length_mismatch():
    c = CostLayerCombiner(cols=2, rows=2, mode="weighted", weights=[0.5])
    with pytest.raises(ValueError, match="weights length"):
        c.combine([[[1, 2], [3, 4]], [[5, 6], [7, 8]]])


def test_combine_nan_reject():
    with pytest.raises(ValueError, match="NaN"):
        CostLayerCombiner(cols=2, rows=1).combine([[[1.0, float("nan")]]])


def test_combine_nan_ignore():
    c = CostLayerCombiner(cols=2, rows=1, nan_policy="ignore")
    out = c.combine([[[1.0, float("nan")]]])
    assert out[0] == 1.0
    assert math.isnan(out[1])


def test_combine_to_grid_shape():
    c = CostLayerCombiner(cols=2, rows=2, mode="sum")
    grid = c.combine_to_grid([[[1, 2], [3, 4]]])
    assert grid == [[1, 2], [3, 4]]


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def _write_json(path, payload):
    path.write_text(json.dumps(payload))


def test_cli_snap_success(tmp_path, capsys):
    inp = tmp_path / "in.json"
    _write_json(inp, [{"lon": 0.005, "lat": -0.005}])
    out = tmp_path / "out.json"
    rc = main([
        "snap", "--input", str(inp),
        "--cols", "10", "--rows", "10",
        "--x-origin", "0", "--y-origin", "0",
        "--pixel-width", "0.01", "--pixel-height", "-0.01",
        "--output", str(out),
    ])
    assert rc == 0
    result = json.loads(out.read_text())
    assert result["snapped"][0]["cell"] == [0, 0]


def test_cli_snap_rejects_nan(tmp_path, capsys):
    inp = tmp_path / "in.json"
    inp.write_text(json.dumps([{"lon": float("nan"), "lat": 0.0}]))
    rc = main([
        "snap", "--input", str(inp),
        "--cols", "10", "--rows", "10",
        "--x-origin", "0", "--y-origin", "0",
        "--pixel-width", "0.01", "--pixel-height", "-0.01",
    ])
    assert rc == 1
    assert "finite" in capsys.readouterr().err.lower()


def test_cli_covariance_dim_2_and_3(tmp_path):
    inp = tmp_path / "in.json"
    _write_json(inp, [{"lon": 0.0, "lat": 0.0, "sigma_lon": 2.0, "sigma_lat": 3.0}])
    out = tmp_path / "out.json"

    rc = main(["covariance", "--input", str(inp), "--dimension", "2", "--output", str(out)])
    assert rc == 0
    mat = json.loads(out.read_text())["covariances"][0]
    assert len(mat) == 2 and len(mat[0]) == 2

    rc = main(["covariance", "--input", str(inp), "--dimension", "3", "--output", str(out)])
    assert rc == 0
    mat = json.loads(out.read_text())["covariances"][0]
    assert len(mat) == 3 and len(mat[0]) == 3


def test_cli_combine_sum(tmp_path):
    l1 = tmp_path / "l1.json"
    l2 = tmp_path / "l2.json"
    _write_json(l1, [[1, 2], [3, 4]])
    _write_json(l2, [[10, 20], [30, 40]])
    out = tmp_path / "out.json"
    rc = main([
        "combine", "--cols", "2", "--rows", "2",
        "--mode", "sum", "--layers", str(l1), str(l2),
        "--output", str(out),
    ])
    assert rc == 0
    assert json.loads(out.read_text())["grid"] == [[11, 22], [33, 44]]


def test_cli_combine_weighted(tmp_path):
    l1 = tmp_path / "l1.json"
    l2 = tmp_path / "l2.json"
    _write_json(l1, [[1, 2], [3, 4]])
    _write_json(l2, [[10, 20], [30, 40]])
    out = tmp_path / "out.json"
    rc = main([
        "combine", "--cols", "2", "--rows", "2",
        "--mode", "weighted", "--weights", "0.5", "0.5",
        "--layers", str(l1), str(l2), "--output", str(out),
    ])
    assert rc == 0
    assert json.loads(out.read_text())["grid"] == [[5.5, 11.0], [16.5, 22.0]]


def test_cli_combine_weighted_without_weights_fails(tmp_path, capsys):
    l1 = tmp_path / "l1.json"
    _write_json(l1, [[1, 2], [3, 4]])
    rc = main([
        "combine", "--cols", "2", "--rows", "2",
        "--mode", "weighted", "--layers", str(l1),
    ])
    assert rc == 1
    assert "weights" in capsys.readouterr().err.lower()