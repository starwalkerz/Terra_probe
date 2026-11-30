"""
terra_probe.integrations
========================
Export targets for Terra_Probe cost surfaces and waypoints.

Each submodule is importable on its own; `mavlink_rover` lazily imports
`pymavlink` only when serialization is requested.
"""

from . import mavlink_rover, osm_tracks, ros2_nav2

__all__ = ["mavlink_rover", "osm_tracks", "ros2_nav2"]