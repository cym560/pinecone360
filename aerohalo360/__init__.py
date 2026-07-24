"""
AeroHalo360 - ROS2-based 360° LiDAR obstacle avoidance bridge for ArduPilot.

Converts Livox MID360 point clouds into MAVLink OBSTACLE_DISTANCE messages
for ArduPilot Proximity, Simple Avoidance, and BendyRuler.

Key components:
  pipeline      — Pure numpy/scipy processing pipeline (no ROS dependency)
  processor_node — ROS2 node: PointCloud2 → 72-sector distances
  mavlink_node   — ROS2 node: distances → OBSTACLE_DISTANCE MAVLink
  watchdog_node  — ROS2 node: health monitoring with mode-aware degraded behavior
"""

from aerohalo360.pipeline import (
    AeroHaloPipeline,
    FlightState,
    PipelineStats,
    TemporalFilter,
    OccupancyGrid,
    NUM_SECTORS,
    SECTOR_DEG,
    MAX_DISTANCE_M,
    INVALID_CM,
)

__all__ = [
    "AeroHaloPipeline",
    "FlightState",
    "PipelineStats",
    "TemporalFilter",
    "OccupancyGrid",
    "NUM_SECTORS",
    "SECTOR_DEG",
    "MAX_DISTANCE_M",
    "INVALID_CM",
]
