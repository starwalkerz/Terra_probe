"""Tests for terra_probe.integrations."""

from __future__ import annotations

import json
import math

import pytest

from terra_probe.core import GeoPoint, IntegrityFlag
from terra_probe.integrations import mavlink_rover, osm_tracks, ros2_nav2


# ===========================================================================
# ros2_nav2
# ===========================================================================
def test_make_time_basic():
    t = ros2_nav2.make_time(1234.5)
    assert t == {"sec": 1234, "nanosec": 500_000_000}


def test_make_time_nanosec_carry():
    t = ros2_nav2.make_time(1.9999999999)
    assert t == {"sec": 2, "nanosec": 0}


def test_make_header():
    h = ros2_nav2.make_header("map", stamp_sec=0.0)
    assert h["frame_id"] == "map"
    assert h["stamp"] == {"sec": 0, "nanosec": 0}


def test_make_navsatfix_valid():
    p = GeoPoint(lon=24.9, lat=60.1, alt=15.0, sigma_lon=1.0, sigma_lat=1.0, sigma_alt=2.0)
    msg = ros2_nav2.make_navsatfix(p, frame_id="gnss")
    assert msg["latitude"] == pytest.approx(60.1)
    assert msg["longitude"] == pytest.approx(24.9)
    assert msg["altitude"] == pytest.approx(15.0)
    assert msg["status"]["status"] == 0
    assert len(msg["position_covariance"]) == 9
    # all off-diagonals are zero -> DIAGONAL (2)
    assert msg["position_covariance_type"] == 2


def test_make_navsatfix_known_covariance_when_correlated():
    p = GeoPoint(
        lon=0.0, lat=0.0,
        sigma_lon=1.0, sigma_lat=1.0, sigma_alt=1.0,
        rho_lonlat=0.5,
    )
    msg = ros2_nav2.make_navsatfix(p)
    assert msg["position_covariance_type"] == 3  # KNOWN


def test_make_navsatfix_forces_no_fix_on_invalid_point():
    p = GeoPoint(lon=0.0, lat=0.0, integrity=IntegrityFlag.NO_FIX)
    msg = ros2_nav2.make_navsatfix(p, status=0)
    assert msg["status"]["status"] == -1


def test_make_pose_structure():
    pose = ros2_nav2.make_pose(1.0, 2.0, 3.0, yaw=0.0)
    assert pose["position"] == {"x": 1.0, "y": 2.0, "z": 3.0}
    assert pose["orientation"]["w"] == pytest.approx(1.0)


def test_make_pose_rejects_nan():
    with pytest.raises(ValueError, match="finite"):
        ros2_nav2.make_pose(float("nan"), 0.0)


def test_make_path():
    path = ros2_nav2.make_path([(0.0, 0.0), (1.0, 1.0)])
    assert len(path["poses"]) == 2
    assert path["poses"][1]["pose"]["position"]["x"] == 1.0


def test_make_path_empty_raises():
    with pytest.raises(ValueError, match="at least one"):
        ros2_nav2.make_path([])


def test_cost_to_occupancy():
    assert ros2_nav2.cost_to_occupancy(0.0) == 0
    assert ros2_nav2.cost_to_occupancy(0.5) == 50
    assert ros2_nav2.cost_to_occupancy(1.5) == 100
    assert ros2_nav2.cost_to_occupancy(-0.1) == 0
    assert ros2_nav2.cost_to_occupancy(float("nan")) == -1


def test_make_occupancy_grid_shape_mismatch():
    with pytest.raises(ValueError, match="expected"):
        ros2_nav2.make_occupancy_grid([0.0, 0.5], cols=3, rows=1, resolution=0.1)


def test_make_occupancy_grid_values():
    grid = ros2_nav2.make_occupancy_grid(
        [0.0, 0.5, float("nan")],
        cols=3, rows=1, resolution=0.1,
    )
    assert grid["data"] == [0, 50, -1]
    assert grid["info"]["width"] == 3
    assert grid["info"]["height"] == 1


def test_make_map_metadata_invalid_resolution():
    with pytest.raises(ValueError, match="resolution"):
        ros2_nav2.make_map_metadata(0.0, 10, 10)


# ===========================================================================
# mavlink_rover
# ===========================================================================
def test_build_mission_item_int_valid():
    item = mavlink_rover.build_mission_item_int(0, 60.1, 24.9, alt=10.0)
    assert item["seq"] == 0
    assert item["x"] == int(round(60.1 * 1e7))
    assert item["y"] == int(round(24.9 * 1e7))
    assert item["command"] == mavlink_rover.MAV_CMD_NAV_WAYPOINT


def test_build_mission_item_int_denied_command():
    with pytest.raises(ValueError, match="denied"):
        mavlink_rover.build_mission_item_int(0, 0.0, 0.0, command=400)


def test_build_mission_item_int_out_of_range_lat():
    with pytest.raises(ValueError, match="lat"):
        mavlink_rover.build_mission_item_int(0, 91.0, 0.0)


def test_build_fence_point_valid():
    fp = mavlink_rover.build_fence_point(0, 4, 60.0, 24.0)
    assert fp["idx"] == 0
    assert fp["count"] == 4


def test_build_fence_point_invalid_idx():
    with pytest.raises(ValueError, match="fence index"):
        mavlink_rover.build_fence_point(4, 4, 0.0, 0.0)


def test_build_waypoint_mission_with_home_and_speed():
    p = GeoPoint(lon=24.9, lat=60.1, alt=10.0)
    mission = mavlink_rover.build_waypoint_mission([p], home=p, speed_mps=10.0)
    # 4 items: SET_HOME, WAYPOINT, CHANGE_SPEED, RTL
    assert [m["command"] for m in mission] == [
        mavlink_rover.MAV_CMD_DO_SET_HOME,
        mavlink_rover.MAV_CMD_NAV_WAYPOINT,
        mavlink_rover.MAV_CMD_DO_CHANGE_SPEED,
        mavlink_rover.MAV_CMD_NAV_RETURN_TO_LAUNCH,
    ]


def test_build_waypoint_mission_caps_speed():
    p = GeoPoint(lon=24.9, lat=60.1)
    mission = mavlink_rover.build_waypoint_mission([p], speed_mps=99.0)
    speed_item = next(m for m in mission if m["command"] == mavlink_rover.MAV_CMD_DO_CHANGE_SPEED)
    assert speed_item["param2"] == pytest.approx(mavlink_rover.MAX_SPEED_CAP_MPS)


def test_build_waypoint_mission_rejects_invalid_point():
    p = GeoPoint(lon=24.9, lat=60.1, integrity=IntegrityFlag.NO_FIX)
    with pytest.raises(ValueError, match="integrity"):
        mavlink_rover.build_waypoint_mission([p])


def test_build_waypoint_mission_empty_raises():
    with pytest.raises(ValueError, match="at least one"):
        mavlink_rover.build_waypoint_mission([])


def test_build_geofence_too_few_vertices():
    with pytest.raises(ValueError, match="at least 3"):
        mavlink_rover.build_geofence([(60.0, 24.0), (60.1, 24.1)])


def test_build_geofence_shape():
    fence = mavlink_rover.build_geofence([(60.0, 24.0), (60.0, 24.1), (60.1, 24.1)])
    assert len(fence) == 3
    assert [f["idx"] for f in fence] == [0, 1, 2]
    assert all(f["count"] == 3 for f in fence)


def _valid_mission():
    p = GeoPoint(lon=24.9, lat=60.1, alt=10.0)
    return mavlink_rover.build_waypoint_mission([p], home=p, speed_mps=2.0)


def test_validate_civilian_mission_clean():
    assert mavlink_rover.validate_civilian_mission(_valid_mission()) == []


def test_validate_civilian_mission_detects_denied_command():
    mission = _valid_mission()
    mission.append({"seq": 99, "command": 400, "param2": 0.0})
    problems = mavlink_rover.validate_civilian_mission(mission)
    assert any("denied" in p for p in problems)


def test_validate_civilian_mission_detects_speed_over_cap():
    mission = _valid_mission()
    for item in mission:
        if item["command"] == mavlink_rover.MAV_CMD_DO_CHANGE_SPEED:
            item["param2"] = 10.0
    problems = mavlink_rover.validate_civilian_mission(mission)
    assert any("exceeds cap" in p for p in problems)


def test_validate_civilian_mission_detects_non_contiguous_seq():
    mission = _valid_mission()
    mission[1]["seq"] = 5  # was 1
    problems = mavlink_rover.validate_civilian_mission(mission)
    assert any("non-contiguous" in p for p in problems)


def test_validate_civilian_mission_detects_duplicate_seq():
    mission = _valid_mission()
    mission.append({"seq": 0, "command": mavlink_rover.MAV_CMD_NAV_WAYPOINT})
    problems = mavlink_rover.validate_civilian_mission(mission)
    assert any("duplicate" in p for p in problems)


# ===========================================================================
# osm_tracks
# ===========================================================================
@pytest.fixture
def osm_xml_file(tmp_path):
    content = """<?xml version="1.0" encoding="UTF-8"?>
<osm version="0.6">
  <node id="1" lat="60.0" lon="24.0"/>
  <node id="2" lat="60.001" lon="24.001"/>
  <node id="3" lat="60.002" lon="24.002"/>
  <way id="100">
    <nd ref="1"/>
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="track"/>
    <tag k="name" v="Test Track"/>
  </way>
  <way id="101">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="motorway"/>
  </way>
</osm>"""
    p = tmp_path / "test.osm"
    p.write_text(content)
    return p


def test_haversine_self_is_zero():
    assert osm_tracks.haversine_m(60.0, 24.0, 60.0, 24.0) == 0.0


def test_haversine_quarter_circumference():
    d = osm_tracks.haversine_m(0.0, 0.0, 0.0, 90.0)
    expected = math.pi / 2 * 6_371_008.8
    assert abs(d - expected) < 1.0


def test_load_tracks_filters_unsafe_highway(osm_xml_file):
    tracks = osm_tracks.load_tracks(osm_xml_file)
    assert len(tracks) == 1
    assert tracks[0].way_id == 100
    assert tracks[0].highway == "track"
    assert tracks[0].tags["name"] == "Test Track"


def test_load_tracks_empty_highway_types_raises(osm_xml_file):
    with pytest.raises(ValueError, match="must not be empty"):
        osm_tracks.load_tracks(osm_xml_file, highway_types=[])


def test_load_tracks_max_nodes_enforced(osm_xml_file):
    with pytest.raises(ValueError, match="max_nodes"):
        osm_tracks.load_tracks(osm_xml_file, max_nodes=1)


def test_load_tracks_rejects_non_osm_root(tmp_path):
    p = tmp_path / "bad.osm"
    p.write_text("<not-osm/>")
    with pytest.raises(ValueError, match="<osm>"):
        osm_tracks.load_tracks(p)


def test_to_geopoints_provenance(osm_xml_file):
    tracks = osm_tracks.load_tracks(osm_xml_file)
    points = osm_tracks.to_geopoints(tracks[0], sigma_m=3.0, source_file="test.osm")
    assert len(points) == 3
    p0 = points[0]
    assert p0.provenance["way_id"] == 100
    assert p0.provenance["highway"] == "track"
    assert p0.provenance["vertex_index"] == 0
    assert p0.provenance["vertex_count"] == 3
    assert p0.provenance["source_file"] == "test.osm"
    assert p0.sigma_lon == pytest.approx(3.0)


def test_to_geojson(osm_xml_file):
    tracks = osm_tracks.load_tracks(osm_xml_file)
    geojson = osm_tracks.to_geojson(tracks)
    assert geojson["type"] == "FeatureCollection"
    assert len(geojson["features"]) == 1
    feature = geojson["features"][0]
    assert feature["geometry"]["type"] == "LineString"
    assert feature["properties"]["highway"] == "track"
    # GeoJSON coordinates are [lon, lat], not [lat, lon]
    assert feature["geometry"]["coordinates"][0] == [24.0, 60.0]


def test_find_nearby(osm_xml_file):
    tracks = osm_tracks.load_tracks(osm_xml_file)
    near = osm_tracks.find_nearby(tracks, lon=24.0001, lat=60.0001, radius_m=500.0)
    assert len(near) == 1
    far = osm_tracks.find_nearby(tracks, lon=0.0, lat=0.0, radius_m=1.0)
    assert far == []


def test_find_nearby_radius_validated(osm_xml_file):
    tracks = osm_tracks.load_tracks(osm_xml_file)
    with pytest.raises(ValueError, match="radius_m"):
        osm_tracks.find_nearby(tracks, 0.0, 0.0, 0.0)