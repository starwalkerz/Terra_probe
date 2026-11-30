# Terra_Probe

[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)](https://www.python.org/)
[![Typed](https://img.shields.io/badge/typing-strict-blue.svg)](py.typed)

**Standalone geodetic-to-grid utility for civilian terrain survey.**

Terra_Probe snaps geodetic observations to an axis-aligned grid, propagates
their covariance, fuses them into cost layers, and exports the result as
`nav2` `OccupancyGrid` / `NavSatFix` payloads, MAVLink geofences and missions,
or OpenStreetMap linear tracks. It is the third stage of a small pipeline of
independent, composable tools — a peer of `Geo_Probe` and `Galileo_probe`,
not a dependency of either.

---

## ⚠️ Civilian scope

Terra_Probe is scoped to **non-combat survey, inspection, and environmental
monitoring**. The MAVLink integration carries a hard denylist for arming,
takeoff, and actuator commands; the ROS 2 integration demotes `NavSatFix`
status whenever an input observation is flagged invalid; and every domain
result embeds a `civilian_scope_notice` in its provenance block.

Do not use this library — or any output derived from it — for targeting,
weaponization, or any EU dual-use prohibited purpose. See
[`ARCHITECTURE.md`](ARCHITECTURE.md#civilian-guardrails) for the full set of
design guardrails.

---

## What it is

- A **pure-Python core** with no mandatory third-party dependencies.
- A **geodetic grid snapper** that respects `GeoPoint` integrity flags.
- A **covariance propagator** that turns per-axis sigmas and correlations into
  2×2 or 3×3 matrices in metres squared, matching the ROS `NavSatFix` schema.
- A **cost-layer combiner** with `sum`, `product`, `max`, `min`, and
  `weighted` modes, plus explicit NaN policy.
- A **registry of civilian domains** — forestry, agroforestry, peatland, and
  solar-farm patrol — each of which computes one cost layer from named input
  arrays.
- A **set of exporters** — ROS 2 dicts, MAVLink dicts (with optional wire
  serialization), and OSM linear-track parsing.

## What it is not

- Not a projection library. Projection to the grid CRS is the caller's
  responsibility; Terra_Probe deliberately does not import `pyproj` or GDAL.
- Not a ROS 2 node. `ros2_nav2` emits plain dicts matching the ROS 2 message
  schemas; a thin adapter in a live stack converts them to real messages.
- Not a MAVLink protocol library. `mavlink_rover` emits plain dicts and only
  touches `pymavlink` if you explicitly call the wire-serialization helpers.
- Not a decision-making system. It produces cost surfaces. What you do with
  them, and whether you do it responsibly, is up to you.

---

## Installation

The core tier is installable with zero dependencies:

```bash
pip install terra-probe
```

Optional extras:

| Extra     | Pulls in          | Use it for                                     |
| --------- | ----------------- | ---------------------------------------------- |
| `raster`  | `numpy>=1.24`     | Faster covariance and grid work.               |
| `ros2`    | *(nothing)*       | Marker for "I am on the ROS 2 tier".           |
| `mavlink` | `pymavlink>=2.4`  | Serializing waypoints and fences to the wire.  |
| `dev`     | pytest, ruff, mypy| Development and CI.                            |

```bash
pip install "terra-probe[raster]"
pip install "terra-probe[mavlink]"
pip install "terra-probe[dev]"
```

> The `ros2` extra is deliberately empty — `ros2_nav2` produces pure-Python
> dicts and imports nothing from `rclpy`. The extra exists so pipelines can
> declare `pip install "terra-probe[ros2]"` as a meaningful statement of
> intent without implying a dependency that isn't there.

> The `mavlink` extra is what `mavlink_rover._load_pymavlink`'s error message
> refers to. If you see `ImportError: pymavlink is required ...`, run
> `pip install "terra-probe[mavlink]"` and retry.

---

## Quickstart

### Snap points to a grid

```python
from terra_probe.core import GeoPoint, GeoTransform, GridSnapper, IntegrityFlag

snapper = GridSnapper(
    transform=GeoTransform(
        x_origin=24.90,
        y_origin=60.15,
        pixel_width=0.0001,   # ~10 m in latitude
        pixel_height=-0.0001, # negative, GDAL convention
    ),
    cols=1000,
    rows=1000,
)

point = GeoPoint(
    lon=24.9050,
    lat=60.1480,
    sigma_lon=1.2,
    sigma_lat=1.2,
    integrity=IntegrityFlag.NONE,
    provenance={"source": "field-survey-2026-04"},
)

snapped = snapper.snapped_point(point)
if snapped is not None:
    print(snapped.lon, snapped.lat, snapped.provenance["snapped"])
```

### Build a covariance matrix

```python
from terra_probe.core import CovarianceBuilder

builder = CovarianceBuilder(dimension=3)
cov = builder.build(point)  # 3x3 nested tuples, metres squared
```

### Fuse cost layers

```python
from terra_probe.core import CostLayerCombiner

combiner = CostLayerCombiner(cols=4, rows=1, mode="weighted", weights=[0.6, 0.4])
cost = combiner.combine([
    [0.1, 0.4, 0.7, 0.9],
    [0.0, 0.5, 1.0, 0.5],
])
# -> flat row-major list
```

### Run a domain

```python
from terra_probe.domains import ForestryHarvesterDomain

domain = ForestryHarvesterDomain()
result = domain.compute(
    {
        "ndmi":      [0.2, 0.5, 0.8],
        "ndwi":      [0.1, 0.3, 0.7],
        "slope_deg": [1.0, 4.0, 12.0],
    },
    params={},
    cols=3, rows=1,
)
print(result.cost)               # fused cost layer
print(result.provenance)         # domain, version, digest, civilian notice
```

### Export to ROS 2 `OccupancyGrid`

```python
from terra_probe.integrations.ros2_nav2 import make_occupancy_grid

grid = make_occupancy_grid(
    result.cost,
    cols=3, rows=1,
    resolution=10.0,          # metres per pixel
    origin_x=24.90, origin_y=60.15,
)
```

### Export a civilian geofence to MAVLink dicts

```python
from terra_probe.integrations.mavlink_rover import build_geofence, validate_civilian_mission

fence = build_geofence([
    (60.15, 24.90),
    (60.15, 24.92),
    (60.17, 24.92),
    (60.17, 24.90),
])
assert validate_civilian_mission(fence) == []
```

### Parse OSM tracks

```python
from terra_probe.integrations.osm_tracks import load_tracks, to_geopoints

tracks = load_tracks("region.osm")
points = to_geopoints(tracks[0], sigma_m=5.0)
```

---

## The three-tier architecture

```
┌────────────────────────────────────────────────────────────────────┐
│ Tier 3 — integrations                                              │
│   ros2_nav2       NavSatFix / OccupancyGrid / Path dicts           │
│   mavlink_rover   waypoints, geofences, civilian guardrails        │
│   osm_tracks      OSM XML → OsmTrack / GeoPoint / GeoJSON          │
│   → exporters. No new numeric logic. No hidden I/O.                │
├────────────────────────────────────────────────────────────────────┤
│ Tier 2 — domains                                                   │
│   forestry_harvester · agroforestry_ugv · peatland_survey          │
│   solar_farm_patrol · user_defined                                 │
│   → pure functions: inputs in, one cost layer out. Provenance      │
│     is stamped on every result. Civilian notice is always present. │
├────────────────────────────────────────────────────────────────────┤
│ Tier 1 — core                                                      │
│   GeoPoint · GeoTransform · GridSnapper                            │
│   CovarianceBuilder · CostLayerCombiner · CLI                      │
│   → no imports from tiers 2 or 3. Zero mandatory dependencies.    │
└────────────────────────────────────────────────────────────────────┘
```

**Tier 1** has no imports from tiers 2 or 3 — it is the dependency floor.
**Tier 2** imports from tier 1 only, and produces `DomainResult` objects with
embedded provenance. **Tier 3** imports from tier 1 (and occasionally tier 2
for convenience) but never adds new numeric logic — it only reshapes data into
the schema a downstream system expects. The arrow only points downward.

See [`ARCHITECTURE.md`](ARCHITECTURE.md) for the data-flow diagram, invariants,
and civilian guardrail rationale.

---

## The pipeline

Terra_Probe is the fusion stage of a small family of independently usable
tools. Two upstream producers supply its inputs, and Terra_Probe joins them:

```
  Geo_Probe                 Galileo_probe
  ─────────                 ─────────────
  orbital cost rasters      decimeter HAS/OSNMA
  + GeoTransform            GeoPoint poses
  (raster layer inputs)     (covariance + integrity)
        │                         │
        └────────────┬────────────┘
                     ▼
                Terra_Probe
                ───────────
                grid snap
                covariance
                cost fusion
                ROS 2 / MAVLink costmap
```

- **Geo_Probe** produces orbital cost rasters and the `GeoTransform` that
  aligns them to a shared pixel grid. These become the raster layers that a
  Terra_Probe domain fuses.
- **Galileo_probe** produces decimeter-accurate HAS/OSNMA `GeoPoint` poses,
  with covariance, integrity flags, and provenance already populated. These
  are the point observations that Terra_Probe snaps onto the grid.
- **Terra_Probe** snaps Galileo_probe's points to Geo_Probe's raster grid,
  propagates covariance, fuses domain-specific cost layers, and exports the
  result as ROS 2 `OccupancyGrid` / `NavSatFix`, MAVLink geofences and
  waypoints, or GeoJSON.

Any stage is useful on its own. The three tools share a data model (the
`GeoPoint` contract and the `GeoTransform` convention) but are not runtime
dependencies of one another. Terra_Probe runs on bare `GeoPoint` lists and
bare layers with neither upstream installed; Geo_Probe and Galileo_probe can
run without Terra_Probe ever being imported.
---

## CLI

Three subcommands, each taking JSON input and producing JSON output:

```bash
# Snap a list of GeoPoints to a grid
terra-probe snap \
  --input points.json \
  --cols 1000 --rows 1000 \
  --x-origin 24.90 --y-origin 60.15 \
  --pixel-width 0.0001 --pixel-height -0.0001 \
  --output snapped.json

# Build covariance matrices
terra-probe covariance \
  --input points.json \
  --dimension 3 \
  --output covariances.json

# Combine cost layers
terra-probe combine \
  --cols 4 --rows 1 \
  --mode weighted --weights 0.6 0.4 \
  --layers layer_a.json layer_b.json \
  --output cost.json
```

Run `terra-probe <subcommand> --help` for full options.

---

## Domains

| Domain              | Inputs                                          | What it computes                             |
| ------------------- | ----------------------------------------------- | -------------------------------------------- |
| `forestry_harvester`| `ndmi`, `ndwi`, `slope_deg`                     | Bog and soft-ground bearing risk.            |
| `agroforestry_ugv`  | `canopy_cover`, `understory_density`, `slope_deg` | GNSS attenuation and understory resistance. |
| `peatland_survey`   | `moisture`, `elevation_m`, `slope_deg`          | Survey difficulty for mires and wetlands.    |
| `solar_farm_patrol` | `panel_density`, `row_gap_m`, `slope_deg`       | Array-row inspection corridor difficulty.    |
| `user_defined`      | user-named layers + weights                     | Weighted/sum/max/min fusion of any layers.   |

Every domain:

- validates its inputs against `ParamSpec` bounds before touching a cell;
- rejects NaN and infinity at the boundary (`check_layer`);
- emits a `DomainResult` with a `provenance` dict that includes the domain
  name, Terra_Probe version, a hash of the parameters, and the civilian-scope
  notice;
- clips its output to `[0, 1]` by default, so it round-trips through
  `CostLayerCombiner` and `make_occupancy_grid` without rescaling.

#### Feeding onboard terrain stacks (grid_map / nav2)

Terra_Probe is designed as a lightweight **pre-mission and batch geodetic prior**, not a replacement for high-frequency onboard C++ terrain libraries such as ANYbotics' grid_map or nav2_costmap_2d. In a live field robotics stack, Terra_Probe fuses orbital moisture, snow, and canopy layers (Geo_Probe), decimeter GNSS observations (Galileo_probe), and OpenStreetMap tracks into a georeferenced OccupancyGrid and NavSatFix baseline—which onboard grid_map or nav2 nodes can ingest as a global cost layer while updating local LiDAR or depth-camera obstacles in real time.

---

## Testing

```bash
pip install -e ".[dev]"
pytest tests/ -v
```

The suite covers:

- `tests/test_core.py` — finite-value rejection, integrity-flag semantics,
  geotransform round-trips, snapper order preservation, covariance symmetry,
  combiner NaN policies, and CLI success/failure paths.
- `tests/test_domains.py` — registry completeness, `ParamSpec` bounds, helper
  purity, one targeted numeric test per domain, and cross-domain invariants
  (every domain rejects NaN; every domain stamps provenance).
- `tests/test_integrations.py` — ROS 2 schema correctness, `NavSatFix`
  integrity propagation, MAVLink denylist and speed cap, OSM highway-type
  filtering, and GeoJSON coordinate ordering.

---

## License

MIT — see [`LICENSE`](LICENSE).
