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

"""Tests for transforms that arrive just after the scan timestamp."""

import threading

import pytest
import rclpy
import tf2_geometry_msgs  # noqa: F401
import tf2_ros
from geometry_msgs.msg import PointStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from tf2_ros import TransformBroadcaster


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def test_transform_waits_for_future_stamped_tf() -> None:
    node = rclpy.create_node("tf_transform_wait_test")
    buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(buffer, node)
    broadcaster = TransformBroadcaster(node)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin)
    spin_thread.start()

    target_frame = "tf_wait_test_map"
    source_frame = "tf_wait_test_scan"

    def publish_transform(stamp: Time, translation_x: float) -> None:
        transform = TransformStamped()
        transform.header.stamp = stamp.to_msg()
        transform.header.frame_id = target_frame
        transform.child_frame_id = source_frame
        transform.transform.translation.x = translation_x
        transform.transform.rotation.w = 1.0
        broadcaster.sendTransform(transform)

    try:
        publish_transform(node.get_clock().now(), 0.0)
        assert buffer.can_transform(
            target_frame,
            source_frame,
            Time(),
            timeout=Duration(seconds=1.0),
        )

        future_stamp = node.get_clock().now() + Duration(seconds=0.05)

        def publish_future_transform() -> None:
            publish_transform(future_stamp, 1.25)
            timer.cancel()

        timer = node.create_timer(0.01, publish_future_transform)
        point = PointStamped()
        point.header.frame_id = source_frame
        point.header.stamp = future_stamp.to_msg()
        transformed = buffer.transform(
            point,
            target_frame,
            timeout=Duration(seconds=0.1),
        )
        assert transformed.point.x == pytest.approx(1.25)
    finally:
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()
