# Copyright 2026 TFG-Turtlebot3 contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for converting map ray angles to LaserScan indices."""

import math

import pytest
import rclpy
from leg_detector_msgs.msg import LegArray
from leg_detector.local_occupancy_grid_mapping import OccupancyGridMapping
from sensor_msgs.msg import LaserScan


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    """Initialize ROS with a small grid for mapping integration checks."""
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            "fixed_frame:=base_scan",
            "-p",
            "local_map_cells_per_side:=60",
        ]
    )
    yield
    rclpy.shutdown()


def _make_scan(angle_min: float, increment: float, count: int) -> LaserScan:
    scan = LaserScan()
    scan.angle_min = angle_min
    scan.angle_increment = increment
    scan.ranges = [1.0] * count
    return scan


def test_full_circle_uses_scan_angle_origin() -> None:
    """Map angles to the corresponding rays when a scan starts at zero."""
    increment = 2.0 * math.pi / 360
    scan = _make_scan(0.0, increment, 360)

    assert OccupancyGridMapping._scan_index_for_angle(scan, 0.0) == 0
    assert OccupancyGridMapping._scan_index_for_angle(scan, math.pi / 2) == 90
    assert OccupancyGridMapping._scan_index_for_angle(scan, -math.pi / 2) == 270


def test_partial_scan_rejects_angles_outside_coverage() -> None:
    """Do not map rays that the partial scan does not contain."""
    increment = (1.5 * math.pi) / 768
    scan = _make_scan(-0.75 * math.pi, increment, 769)

    assert OccupancyGridMapping._scan_index_for_angle(scan, 0.0) == 384
    assert OccupancyGridMapping._scan_index_for_angle(scan, math.pi) is None


def test_mapping_marks_front_obstacle_in_occupancy_grid() -> None:
    """Publish occupied cells at the front ray using row-major grid data."""

    class Recorder:
        def __init__(self) -> None:
            self.message = None

        def publish(self, message) -> None:
            self.message = message

    node = OccupancyGridMapping()
    recorder = Recorder()
    node.map_publisher = recorder
    scan = _make_scan(0.0, 2.0 * math.pi / 360, 360)
    scan.header.frame_id = "base_scan"
    scan.angle_max = scan.angle_increment * 359
    scan.range_min = 0.12
    scan.range_max = 3.5
    scan.ranges = [float("inf")] * 360
    scan.ranges[0] = 1.0
    non_leg_clusters = LegArray()
    non_leg_clusters.header = scan.header

    try:
        for _ in range(10):
            node.laser_and_leg_callback(scan, non_leg_clusters)
        grid = recorder.message
        x = round((1.0 - grid.info.origin.position.x) / grid.info.resolution)
        y = round((0.0 - grid.info.origin.position.y) / grid.info.resolution)
        assert grid.data[x + y * grid.info.width] >= 50
    finally:
        node.destroy_node()
