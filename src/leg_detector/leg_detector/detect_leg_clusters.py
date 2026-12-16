#!/usr/bin/env python3
"""Detect leg-shaped clusters in LaserScan messages."""

import os
from math import hypot
from typing import List, Tuple

import cv2
import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401
import tf2_ros
from geometry_msgs.msg import PointStamped
from leg_detector_msgs.msg import Leg, LegArray
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker

try:
    from .cluster_features import ClusterFeatures
    from .laser_processor import ScanProcessor
except ImportError:
    from cluster_features import ClusterFeatures
    from laser_processor import ScanProcessor


class DetectLegClusters(Node):
    def __init__(self) -> None:
        super().__init__("detect_leg_clusters")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("fixed_frame", "laser")
        self.declare_parameter("forest_file", "")
        self.declare_parameter("detection_threshold", 0.75)
        self.declare_parameter("cluster_dist_euclid", 0.13)
        self.declare_parameter("min_points_per_cluster", 3)
        self.declare_parameter("max_detect_distance", 10.0)
        self.declare_parameter("marker_display_lifetime", 0.2)
        self.declare_parameter("use_scan_header_stamp_for_tfs", False)
        self.declare_parameter("max_detected_clusters", -1)

        self.fixed_frame = self.get_parameter("fixed_frame").value
        forest_file = self.get_parameter("forest_file").value
        if not forest_file or not os.path.exists(forest_file):
            raise FileNotFoundError(f"Random forest file not found: {forest_file}")
        self.forest = cv2.ml.RTrees_load(forest_file)
        self.feature_count = self.forest.getVarCount()
        self.detection_threshold = float(self.get_parameter("detection_threshold").value)
        self.cluster_distance = float(self.get_parameter("cluster_dist_euclid").value)
        self.minimum_cluster_size = int(self.get_parameter("min_points_per_cluster").value)
        self.maximum_distance = float(self.get_parameter("max_detect_distance").value)
        self.use_scan_stamp = bool(
            self.get_parameter("use_scan_header_stamp_for_tfs").value
        )
        self.maximum_clusters = int(self.get_parameter("max_detected_clusters").value)
        self.previous_marker_count = 0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.marker_publisher = self.create_publisher(Marker, "visualization_marker", 20)
        self.leg_publisher = self.create_publisher(
            LegArray, "detected_leg_clusters", 20
        )
        self.scan_subscription = self.create_subscription(
            LaserScan,
            self.get_parameter("scan_topic").value,
            self.laser_callback,
            qos_profile_sensor_data,
        )
        self.features = ClusterFeatures()

    def laser_callback(self, scan: LaserScan) -> None:
        processor = ScanProcessor(scan)
        processor.splitConnected(self.cluster_distance)
        processor.removeLessThan(self.minimum_cluster_size)

        detected = LegArray()
        detected.header = scan.header
        candidates: List[Tuple[float, Leg]] = []
        transform_time = (
            rclpy.time.Time.from_msg(scan.header.stamp)
            if self.use_scan_stamp
            else rclpy.time.Time()
        )
        if not self.tf_buffer.can_transform(
            self.fixed_frame, scan.header.frame_id, transform_time
        ):
            self.get_logger().debug("No transform available for scan")
            self.leg_publisher.publish(detected)
            return

        for cluster in processor.getClusters():
            position = cluster.getPosition()
            relative_distance = hypot(position.x, position.y)
            if relative_distance >= self.maximum_distance:
                continue

            values = self.features.calcClusterFeatures(cluster, scan)
            if len(values) != self.feature_count:
                self.get_logger().error(
                    f"Classifier expects {self.feature_count} features, got {len(values)}"
                )
                continue
            probability = self._leg_probability(values)
            if probability <= self.detection_threshold:
                continue

            stamped_position = PointStamped()
            stamped_position.header = scan.header
            stamped_position.point = position
            try:
                transformed = self.tf_buffer.transform(
                    stamped_position,
                    self.fixed_frame,
                    timeout=Duration(seconds=0.1),
                )
            except tf2_ros.TransformException as error:
                self.get_logger().warning(str(error))
                continue

            leg = Leg()
            leg.position = transformed.point
            leg.confidence = probability
            candidates.append((hypot(leg.position.x, leg.position.y), leg))

        candidates.sort(key=lambda candidate: candidate[0])
        if self.maximum_clusters >= 0:
            candidates = candidates[: self.maximum_clusters]

        for marker_id, (_, leg) in enumerate(candidates, start=1):
            detected.legs.append(leg)
            marker = Marker()
            marker.header = scan.header
            marker.header.frame_id = self.fixed_frame
            marker.ns = "LEGS"
            marker.id = marker_id
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position = leg.position
            marker.pose.position.z = 0.2
            marker.scale.x = marker.scale.y = marker.scale.z = 0.13
            marker.color.a = 1.0
            marker.color.r = marker.color.g = marker.color.b = leg.confidence
            self.marker_publisher.publish(marker)

        for marker_id in range(len(candidates) + 1, self.previous_marker_count + 1):
            marker = Marker()
            marker.header = scan.header
            marker.header.frame_id = self.fixed_frame
            marker.ns = "LEGS"
            marker.id = marker_id
            marker.action = Marker.DELETE
            self.marker_publisher.publish(marker)
        self.previous_marker_count = len(candidates)
        self.leg_publisher.publish(detected)

    def _leg_probability(self, values: List[float]) -> float:
        samples = np.asarray([values], dtype=np.float32)
        votes = self.forest.getVotes(samples, 0)
        if votes.shape[0] > 1:
            negative_votes = float(votes[1, 0])
            positive_votes = float(votes[1, 1])
        else:
            negative_votes = float(votes[0, 0])
            positive_votes = float(votes[0, 1])
        total = positive_votes + negative_votes
        return positive_votes / total if total else 0.0

def main(args=None) -> None:
    rclpy.init(args=args)
    node = DetectLegClusters()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
