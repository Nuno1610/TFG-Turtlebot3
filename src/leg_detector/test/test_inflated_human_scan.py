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

"""Tests for converting tracked people into inflated scan obstacles."""

import math

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from leg_detector.inflated_human_scan import InflatedHumanScanNode
from leg_detector_msgs.msg import Person, PersonArray
from sensor_msgs.msg import LaserScan


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def test_inflated_scan_transforms_people_and_uses_circle_intersection() -> None:
    node = InflatedHumanScanNode()
    node.inflation_radius = 0.2

    transform = TransformStamped()
    transform.header.frame_id = "base_scan"
    transform.child_frame_id = "odom"
    transform.transform.translation.x = -1.0
    transform.transform.rotation.w = 1.0
    node.tf_buffer.set_transform_static(transform, "test")

    class Recorder:
        message = None

        def publish(self, message) -> None:
            self.message = message

    recorder = Recorder()
    node.scan_publisher = recorder

    scan = LaserScan()
    scan.header.frame_id = "base_scan"
    scan.angle_min = -math.pi
    scan.angle_increment = 2.0 * math.pi / 360
    scan.range_min = 0.1
    scan.range_max = 5.0
    scan.ranges = [5.0] * 360

    people = PersonArray()
    people.header.frame_id = "odom"
    person = Person()
    person.pose.position.x = 2.0
    people.people.append(person)

    try:
        node.inflated_human_callback(scan, people)
        assert recorder.message.ranges[180] == pytest.approx(0.8)
        assert scan.ranges[180] == 5.0
    finally:
        node.destroy_node()
