# Architecture

This document describes Terra_Probe's three-tier boundary, the invariants
enforced at each layer, and the civilian-design guardrails that shape the
public API. It is the reference for anyone adding a domain, an integration, or
a new core primitive.

---

## Design philosophy

Terra_Probe inherits its philosophy from [`Geo_Probe`][geo] and
[`Galileo_probe`][gal]: a small, dependency-light library whose value comes
from being **composable, standalone, and honest about its boundaries**. Each of
the three tools solves one class of problem well. None of them reaches into
another's domain. All three share a small data contract (the `GeoPoint` model)
and refuse to grow beyond it.

Three principles follow from that:

1. **Standard library first.** The core imports nothing beyond `argparse`,
   `json`, `math`, `dataclasses`, `hashlib`, and friends. NumPy is a soft
   bridge — the core works without it, and uses it only if it happens to be
   installed. No tier imports `rclpy`, `pyproj`, GDAL, or `pymavlink`
   eagerly.
2. **Reject bad data at the boundary.** Every numeric field on `GeoPoint` is
   checked for finiteness at construction. Every layer handed to a domain goes
   through `check_layer`, which rejects NaN, infinity, and shape mismatches.
   Nothing is silently coerced or dropped.
3. **Provenance travels with the data.** Every `DomainResult` carries a
   `provenance` dict with the domain name, the version of Terra_Probe that
   produced it, a hash of the parameters, and the civilian-scope notice.
   `GridSnapper.snapped_point` preserves the input's provenance and adds a
   `"snapped": True` marker. Nothing loses its lineage.

[geo]: https://github.com/starwalkerz/Geo_Probe
[gal]: https://github.com/starwalkerz/Galileo_probe

---

## The three-tier boundary

```
┌──────────────────────────────────────────────────────────────────────┐
│ Tier 3 — integrations                                                │
│                                                                      │
│   ros2_nav2       sensor_msgs/NavSatFix, nav_msgs/OccupancyGrid,     │
│                   geometry_msgs/Pose, nav_msgs/Path                  │
│   mavlink_rover   MISSION_ITEM_INT, FENCE_POINT, civilian guardrails │
│   osm_tracks      OSM XML → OsmTrack → GeoPoint / GeoJSON            │
│                                                                      │
│   imports:  tier 1 (and tier 2 for convenience)                      │
│   exports:  dicts, JSON, GeoJSON, optional MAVLink wire bytes        │
│   forbids:  new numeric logic, hidden file I/O, eager third-party    │
└──────────────────────────────────────────────────────────────────────┘
                                ▲
                                │ imports
                                │
┌──────────────────────────────────────────────────────────────────────┐
│ Tier 2 — domains                                                     │
│                                                                      │
│   forestry_harvester   agroforestry_ugv   peatland_survey            │
│   solar_farm_patrol    user_defined                                  │
│                                                                      │
│   imports:  tier 1 only                                              │
│   exports:  DomainResult (cost layer + provenance)                   │
│   forbids:  side effects, file I/O, framework imports                │
└──────────────────────────────────────────────────────────────────────┘
                                ▲
                                │ imports
                                │
┌──────────────────────────────────────────────────────────────────────┐
│ Tier 1 — core                                                        │
│                                                                      │
│   GeoPoint, GeoTransform, GridSnapper, IntegrityFlag                 │
│   build_covariance_2d/3d, CovarianceBuilder                          │
│   CostLayerCombiner, CostCombineMode                                 │
│   CLI (argparse subcommands: snap, covariance, combine)              │
│                                                                      │
│   imports:  standard library only (numpy is optional, never required)│
│   exports:  the GeoPoint contract and the numeric primitives         │
│   forbids:  any import from tier 2 or tier 3                         │
└──────────────────────────────────────────────────────────────────────┘
```

The arrow is **strictly one-directional**. Tier 1 must not import tier 2 or
tier 3 under any circumstance. Tier 3 may import tier 2 (for example, to
receive a `DomainResult` directly), but should not *recompute* any of tier 2's
logic — it should only reshape it into an output schema.

### Why the boundary matters

- **Testability.** Tier 1 can be tested without any optional dependency
  installed. Tier 2 can be tested with nothing but tier 1. Tier 3 is tested
  against fixed dict fixtures, not against a running ROS 2 graph or a live
  MAVLink link.
- **Reuse.** A user who only wants covariance math pulls in one function, not
  the whole tool. A user who only wants the CLI installs `terra-probe` and
  gets no extras.
- **Civilian scope enforcement.** The denylist, speed cap, and integrity
  override live at the tier boundary — not scattered through the numerical
  code — so they can be audited and, if necessary, modified in one place.

---

## Data flow

A typical pipeline, top to bottom, moves a `GeoPoint` through three tiers:

```
   Geo_Probe                          Galileo_probe
   (anchors, obs)                     (covariance audit)
        │                                    ▲
        │                                    │
        ▼                                    │
  GeoPoint(lon, lat, alt, sigma_*, rho_*, integrity, provenance)
        │
        │  ┌─────────────────────────────────────────────────┐
        └─▶│ Tier 1: GridSnapper.snap / snapped_point        │
           │         → (col, row) + snapped GeoPoint         │
           │                                                  │
           │ CovarianceBuilder.build                          │
           │         → 3×3 covariance (m²)                   │
           └─────────────────────────────────────────────────┘
        │
        │  ┌─────────────────────────────────────────────────┐
        ├─▶│ Tier 2: Domain.compute(layers, params)          │
           │         → DomainResult(cost, cols, rows,        │
           │                        params, provenance)      │
           └─────────────────────────────────────────────────┘
        │
        │  ┌─────────────────────────────────────────────────┐
        └─▶│ Tier 3: ros2_nav2.make_occupancy_grid(cost)     │
           │         mavlink_rover.build_waypoint_mission(…) │
           │         osm_tracks.to_geojson(tracks)           │
           └─────────────────────────────────────────────────┘
```

Each stage is **composable but not coupled**. You can run snapping without
covariance, covariance without fusion, or fusion without export. Nothing in the
pipeline assumes the previous stage ran.

---

## Invariants

The following properties are enforced by construction, not by convention. Each
has a corresponding test in `tests/`:

| Invariant | Enforced by | Tested in |
| --- | --- | --- |
| `GeoPoint` coordinates and sigmas are finite; sigmas are strictly positive | `GeoPoint.__post_init__` | `test_geopoint_rejects_non_finite`, `test_geopoint_rejects_non_positive_sigma` |
| `GeoPoint.is_valid()` is `False` for `NO_FIX`, `NON_FINITE`, and `OUT_OF_BOUNDS` | `IntegrityFlag` bitmask | `test_geopoint_is_valid` |
| `GeoTransform` follows the GDAL sign convention (`pixel_height < 0`) | `GeoTransform.__post_init__` | `test_geotransform_rejects_positive_pixel_height` |
| `GridSnapper.snap` returns `None` for invalid or out-of-bounds points | `GridSnapper.snap` | `test_snapper_invalid_point`, `test_snapper_outside_right` |
| Covariance matrices are symmetric | `build_covariance_3d` | `test_build_covariance_3d_symmetric` |
| `CostLayerCombiner` rejects shape mismatch before combining | `_flatten` | `test_combine_shape_mismatch` |
| NaN is rejected unless `nan_policy="ignore"` | `_validate_nan` | `test_combine_nan_reject`, `test_combine_nan_ignore` |
| Every domain rejects NaN in any input | `Domain._check_inputs` → `check_layer` | `test_domain_rejects_nan_input` |
| Every domain result carries a civilian-scope notice | `stamp_provenance` | `test_domain_provenance_preserved` |
| `NavSatFix.status` is demoted to `-1` when the point is invalid | `make_navsatfix` | `test_make_navsatfix_forces_no_fix_on_invalid_point` |
| MAVLink builders refuse denylisted commands | `_reject_denied` | `test_build_mission_item_int_denied_command` |
| MAVLink speeds are capped at `MAX_SPEED_CAP_MPS` | `build_waypoint_mission` + `validate_civilian_mission` | `test_build_waypoint_mission_caps_speed` |
| OSM tracks filter to `SAFE_HIGHWAY_TYPES` | `OsmTrack.__post_init__` + `load_tracks` | `test_load_tracks_filters_unsafe_highway` |
| GeoJSON coordinates are `[lon, lat]`, not `[lat, lon]` | `to_geojson` | `test_to_geojson` |

If you add a new primitive, a new domain, or a new integration, add at least
one test that asserts the corresponding invariant. The suite is small enough
that every invariant should be visible from the `tests/` directory alone.

---

## Civilian guardrails

Terra_Probe is scoped to civilian survey, inspection, and environmental
monitoring. The following guardrails are **hard constraints in the code**, not
documentation-only warnings:

### 1. MAVLink command denylist

`mavlink_rover.CIVILIAN_DENYLIST` blocks arming (`400`), takeoff (`22`),
actuator control (`183`, `184`, `187`), mission start (`300`), mode changes
(`176`), and VTOL takeoff/land (`5000`, `5001`) at *construction* time.
`build_mission_item_int` raises `ValueError` before producing a dict, so a
denylisted command never reaches a caller's hands. `validate_civilian_mission`
re-checks every mission for the same constraints, giving two independent
guardrails.

### 2. Speed cap

`MAX_SPEED_CAP_MPS = 5.0` is applied to every `DO_CHANGE_SPEED` command at
build time and re-checked in `validate_civilian_mission`. Ground rovers moving
faster than 5 m/s are not in the intended civilian-survey use case, and the cap
is a defense against accidental misuse (a caller passing `speed_mps=99.0` will
get 5.0 with no warning; the mission validator will confirm the cap).

### 3. GNSS integrity propagation

`ros2_nav2.make_navsatfix` forces `status = STATUS_NO_FIX` whenever
`GeoPoint.is_valid()` returns `False`, regardless of what the caller passes as
`status`. A downstream consumer that checks `NavSatFix.status` will never
receive a "fixed" solution built from a point with `NO_FIX`,
`NON_FINITE`, or `OUT_OF_BOUNDS` in its integrity flags.

`mavlink_rover.build_waypoint_mission` raises `ValueError` if any waypoint
`GeoPoint` is invalid. It will not silently drop or clamp an invalid waypoint.

### 4. Provenance civilian notice

`stamp_provenance` embeds `CIVILIAN_SCOPE_NOTICE` into every domain result's
`provenance` dict. This means any artifact produced by any domain carries a
machine-readable statement of its intended scope, and a reviewer can grep for
the notice across a pipeline's outputs.

### 5. OSM highway allowlist

`osm_tracks.SAFE_HIGHWAY_TYPES` is an *allowlist*, not a denylist. Only
`track`, `path`, `footway`, `bridleway`, `cycleway`, `service`, `unclassified`,
`residential`, `living_street`, `pedestrian`, `steps`, `corridor`, and `road`
are loaded by default. Motorways, trunk roads, primary/secondary highways, and
similar feature classes are excluded, even though a caller can override the
allowlist if they have a legitimate need.

### What these guardrails are not

They are **not** a substitute for careful review. A determined caller can
construct a `MISSION_ITEM_INT` dict by hand and bypass every guardrail in this
library. The guardrails exist so that accidental misuse is difficult and
deliberate misuse leaves an audit trail — not to make the library impossible to
misuse in principle.

If you find a way to produce output from Terra_Probe that clearly violates the
civilian scope statement above, that is a bug. Please report it.

---

## Extension points

### Adding a domain

1. Create `terra_probe/domains/my_domain.py`.
2. Subclass `Domain`, set `name`, `required_inputs`, and `param_spec`.
3. Implement `compute(layers, params, *, cols, rows)` — read your inputs, call
   `self._check_inputs` before reading, and return `self._result(cost, params,
   cols=cols, rows=rows, extras={...})`.
4. Decorate the class with `@register_domain`.
5. Add one import line to `terra_probe/domains/__init__.py`.
6. Add one test to `tests/test_domains.py` that asserts a specific numeric
   result and one that asserts NaN rejection (the parametrised cross-domain
   tests will cover the rest for free if you add your domain to their lists).

You should **not** need to modify `_common.py`. If you find yourself wanting to,
that is a signal that the chassis is missing an abstraction that more than one
domain needs — raise it before adding it.

### Adding an integration

1. Create `terra_probe/integrations/my_target.py`.
2. Import from tier 1 for any numeric primitives you need; do not recompute
   covariance or snapping locally.
3. Emit plain dicts, JSON-serializable data, or wire bytes. No file I/O. No
   network. No `os.environ` reads.
4. If your integration requires a third-party library for serialization,
   lazy-import it inside a `_load_xxx()` helper and raise a clear `ImportError`
   pointing at the corresponding extra.
5. Add one import line to `terra_probe/integrations/__init__.py`.
6. Add schema tests to `tests/test_integrations.py` — assert the exact field
   names and value ranges your target expects.

### Adding a core primitive

Core changes have the highest bar. A new primitive should be:

- Implementable in pure Python without third-party imports.
- Testable without any optional dependency installed.
- Used by at least one domain or integration, or by the CLI.
- Documented in this file's invariants table, with a corresponding test.

If a proposed core change would require NumPy, pyproj, or GDAL to be installed,
it does not belong in core — it belongs in an integration.

---

## Versioning

Terra_Probe follows semantic versioning. The `1.0.0` release establishes:

- The `GeoPoint` field set and its validation contract.
- The `IntegrityFlag` bit assignments (they are stable across minor versions;
  new flags are added with new bits, never by renumbering).
- The `DomainResult` schema (`name`, `cost`, `cols`, `rows`, `params`,
  `provenance`).
- The public surface of `terra_probe.core`, `terra_probe.domains`, and
  `terra_probe.integrations` as listed in their `__all__` declarations.

Additions to any of those — a new domain, a new integration, a new integrity
flag — are minor-version changes. Removals or breaking changes are major-version
changes, and will be accompanied by a migration note in the changelog.