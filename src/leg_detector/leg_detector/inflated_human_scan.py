#!/usr/bin/env python3
"""Inflate tracked people into a LaserScan obstacle representation."""

from copy import deepcopy
from math import asin, atan2, hypot, isfinite

import message_filters
import numpy as np
import rclpy
import tf2_geometry_msgs
import tf2_ros
from geometry_msgs.msg import PointStamped
from leg_detector_msgs.msg import PersonArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class InflatedHumanScanNode(Node):
    def __init__(self) -> None:
        super().__init__("inflated_human_scan_node")
        self.declare_parameter("inflation_radius", 1.0)
        self.inflation_radius = float(self.get_parameter("inflation_radius").value)
        if self.inflation_radius <= 0.0:
            raise ValueError("inflation_radius must be positive")

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.scan_subscriber = message_filters.Subscriber(
            self, LaserScan, "scan", qos_profile=qos_profile_sensor_data
        )
        self.people_subscriber = message_filters.Subscriber(
            self, PersonArray, "people_tracked", qos_profile=qos_profile_sensor_data
        )
        self.synchronizer = message_filters.ApproximateTimeSynchronizer(
            [self.scan_subscriber, self.people_subscriber], queue_size=200, slop=0.1
        )
        self.synchronizer.registerCallback(self.inflated_human_callback)
        self.scan_publisher = self.create_publisher(
            LaserScan, "inflated_human_scan", 20
        )

    def inflated_human_callback(self, scan: LaserScan, people_tracked: PersonArray) -> None:
        updated_scan = deepcopy(scan)
        for person in people_tracked.people:
            position = PointStamped()
            position.header = people_tracked.header
            position.point = person.pose.position
            try:
                position = self.tf_buffer.transform(
                    position, scan.header.frame_id
                )
            except tf2_ros.TransformException as error:
                self.get_logger().warning(str(error))
                continue
            self.inflate_human_position(
                updated_scan, position.point.x, position.point.y
            )
        self.scan_publisher.publish(updated_scan)

    def inflate_human_position(
        self, scan: LaserScan, x_human: float, y_human: float
    ) -> None:
        distance = hypot(x_human, y_human)
        if distance <= self.inflation_radius or scan.angle_increment == 0.0:
            return

        angle = atan2(y_human, x_human)
        tangent_angle = asin(self.inflation_radius / distance)
        ray_angles = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
        delta_angles = np.arctan2(
            np.sin(ray_angles - angle), np.cos(ray_angles - angle)
        )
        visible = np.abs(delta_angles) <= tangent_angle
        visible_indices = np.flatnonzero(visible)
        discriminant = self.inflation_radius**2 - (
            distance * np.sin(delta_angles[visible])
        ) ** 2
        ranges = distance * np.cos(delta_angles[visible]) - np.sqrt(
            np.maximum(0.0, discriminant)
        )

        for index, inflated_range in zip(visible_indices, ranges):
            inflated_range = min(
                max(float(inflated_range), scan.range_min), scan.range_max
            )
            if not isfinite(scan.ranges[index]) or scan.ranges[index] > inflated_range:
                scan.ranges[index] = inflated_range


def main(args=None) -> None:
    rclpy.init(args=args)
    node = InflatedHumanScanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
