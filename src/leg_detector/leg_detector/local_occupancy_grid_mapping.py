#!/usr/bin/env python3
"""Publish a local occupancy grid while excluding tracked legs."""

from math import atan2, cos, exp, fmod, floor, hypot, isfinite, isnan, log, pi, sin

import message_filters
import numpy as np
import rclpy
import tf2_geometry_msgs
import tf2_ros
from geometry_msgs.msg import PointStamped, PoseStamped
from leg_detector_msgs.msg import LegArray
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

try:
    from .laser_processor import ScanProcessor
except ImportError:
    from laser_processor import ScanProcessor

ALPHA = 0.2
BETA = 0.1
OBSTACLE = 0.7
FREE_SPACE = 0.4
UNKNOWN = 0.5
MIN_PROB = 0.001
MAX_PROB = 1.0 - MIN_PROB


class OccupancyGridMapping(Node):
    def __init__(self) -> None:
        super().__init__("OccupancyGridMapping")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("fixed_frame", "laser")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("local_map_topic", "local_map")
        self.declare_parameter("local_map_resolution", 0.05)
        self.declare_parameter("local_map_cells_per_side", 400)
        self.declare_parameter("invalid_measurements_are_free_space", False)
        self.declare_parameter("unseen_is_free_space", True)
        self.declare_parameter("use_scan_header_stamp_for_tfs", False)
        self.declare_parameter("shift_threshold", 1.0)
        self.declare_parameter("reliable_inf_range", 5.0)
        self.declare_parameter("cluster_dist_euclid", 0.13)
        self.declare_parameter("min_points_per_cluster", 3)

        self.fixed_frame = self.get_parameter("fixed_frame").value
        self.resolution = float(self.get_parameter("local_map_resolution").value)
        self.width = int(self.get_parameter("local_map_cells_per_side").value)
        self.invalid_as_free = bool(
            self.get_parameter("invalid_measurements_are_free_space").value
        )
        self.unseen_as_free = bool(self.get_parameter("unseen_is_free_space").value)
        self.use_scan_stamp = bool(
            self.get_parameter("use_scan_header_stamp_for_tfs").value
        )
        self.shift_threshold = float(self.get_parameter("shift_threshold").value)
        self.reliable_inf_range = float(self.get_parameter("reliable_inf_range").value)
        self.cluster_distance = float(self.get_parameter("cluster_dist_euclid").value)
        self.minimum_cluster_size = int(self.get_parameter("min_points_per_cluster").value)

        self.l0 = self.logit(UNKNOWN)
        self.l_min = self.logit(MIN_PROB)
        self.l_max = self.logit(MAX_PROB)
        initial_value = self.l_min if self.unseen_as_free else self.l0
        self.log_odds = np.full((self.width, self.width), initial_value, dtype=float)
        self.grid_center_found = False
        self.grid_center_x = 0.0
        self.grid_center_y = 0.0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.scan_subscriber = message_filters.Subscriber(
            self, LaserScan, self.get_parameter("scan_topic").value,
            qos_profile=qos_profile_sensor_data,
        )
        self.legs_subscriber = message_filters.Subscriber(
            self, LegArray, "non_leg_clusters", qos_profile=qos_profile_sensor_data
        )
        self.synchronizer = message_filters.ApproximateTimeSynchronizer(
            [self.scan_subscriber, self.legs_subscriber], queue_size=100, slop=0.1
        )
        self.synchronizer.registerCallback(self.laser_and_leg_callback)
        self.map_publisher = self.create_publisher(
            OccupancyGrid, self.get_parameter("local_map_topic").value, 10
        )

    def laser_and_leg_callback(self, scan: LaserScan, non_leg_clusters: LegArray) -> None:
        transform_time = (
            rclpy.time.Time.from_msg(scan.header.stamp)
            if self.use_scan_stamp
            else rclpy.time.Time()
        )
        if not self.tf_buffer.can_transform(
            self.fixed_frame, scan.header.frame_id, transform_time
        ):
            return

        non_legs = []
        for leg in non_leg_clusters.legs:
            point = PointStamped()
            point.header = non_leg_clusters.header
            point.header.frame_id = self.fixed_frame
            point.point = leg.position
            try:
                non_legs.append(
                    self.tf_buffer.transform(point, scan.header.frame_id).point
                )
            except tf2_ros.TransformException as error:
                self.get_logger().warning(str(error))

        processor = ScanProcessor(scan)
        processor.splitConnected(self.cluster_distance)
        processor.removeLessThan(self.minimum_cluster_size)
        human_samples = np.zeros(len(scan.ranges), dtype=bool)
        for cluster in processor.getClusters():
            center = cluster.getPosition()
            is_human = True
            for index, non_leg in enumerate(non_legs):
                if hypot(center.x - non_leg.x, center.y - non_leg.y) < 0.1:
                    non_legs.pop(index)
                    is_human = False
                    break
            for sample in cluster:
                human_samples[sample.index] = is_human

        laser_pose = PoseStamped()
        laser_pose.header = scan.header
        laser_pose.pose.orientation.w = 1.0
        try:
            laser_pose = self.tf_buffer.transform(laser_pose, self.fixed_frame)
        except tf2_ros.TransformException as error:
            self.get_logger().warning(str(error))
            return

        laser_x = laser_pose.pose.position.x
        laser_y = laser_pose.pose.position.y
        laser_yaw = self._yaw(laser_pose.pose.orientation)
        if not self.grid_center_found:
            self.grid_center_found = True
            self.grid_center_x = laser_x
            self.grid_center_y = laser_y

        if hypot(self.grid_center_x - laser_x, self.grid_center_y - laser_y) > self.shift_threshold:
            translate_x = -round((self.grid_center_x - laser_x) / self.resolution)
            translate_y = -round((self.grid_center_y - laser_y) / self.resolution)
            translated = np.full_like(self.log_odds, self.l_min if self.unseen_as_free else self.l0)
            source_x = np.arange(self.width) + translate_x
            source_y = np.arange(self.width) + translate_y
            valid_x = (source_x >= 0) & (source_x < self.width)
            valid_y = (source_y >= 0) & (source_y < self.width)
            translated[np.ix_(valid_x, valid_y)] = self.log_odds[
                np.ix_(source_x[valid_x], source_y[valid_y])
            ]
            self.log_odds = translated
            self.grid_center_x = laser_x
            self.grid_center_y = laser_y

        for i in range(self.width):
            for j in range(self.width):
                x = i * self.resolution + self.grid_center_x - self.width / 2.0 * self.resolution - laser_x
                y = j * self.resolution + self.grid_center_y - self.width / 2.0 * self.resolution - laser_y
                distance = hypot(x, y)
                angle = self.between_pi_and_neg_pi(atan2(y, x) - laser_yaw)
                update = UNKNOWN
                index = self._scan_index_for_angle(scan, angle)
                if index is not None:
                    measurement = scan.ranges[index]
                    valid = (
                        scan.range_min <= measurement <= scan.range_max
                        or (not isfinite(measurement) and measurement > 0.0)
                    )
                    if valid:
                        measured_distance = measurement
                        ray_angle = scan.angle_min + index * scan.angle_increment
                        angle_delta = self.between_pi_and_neg_pi(angle - ray_angle)
                        distance_delta = distance - measured_distance
                        if (
                            distance > scan.range_max
                            or distance > measured_distance + ALPHA / 2.0
                            or abs(angle_delta) > BETA / 2.0
                            or (not isfinite(measurement) and distance > self.reliable_inf_range)
                        ):
                            update = UNKNOWN
                        elif measured_distance < scan.range_max and abs(distance_delta) < ALPHA / 2.0 and not human_samples[index]:
                            update = OBSTACLE
                        else:
                            update = FREE_SPACE
                    else:
                        update = FREE_SPACE if self.invalid_as_free else UNKNOWN
                self.log_odds[i, j] = np.clip(
                    self.log_odds[i, j] + self.logit(update) - self.l0,
                    self.l_min,
                    self.l_max,
                )

        message = OccupancyGrid()
        message.header.stamp = scan.header.stamp
        message.header.frame_id = self.fixed_frame
        message.info.resolution = self.resolution
        message.info.width = self.width
        message.info.height = self.width
        message.info.origin.position.x = self.grid_center_x - self.width / 2.0 * self.resolution
        message.info.origin.position.y = self.grid_center_y - self.width / 2.0 * self.resolution
        message.data = [
            int(self.inverse_logit(self.log_odds[x, y]) * 100)
            for y in range(self.width)
            for x in range(self.width)
        ]
        self.map_publisher.publish(message)

    @staticmethod
    def _scan_index_for_angle(scan: LaserScan, angle: float) -> int | None:
        sample_count = len(scan.ranges)
        increment = scan.angle_increment
        if sample_count == 0 or increment == 0.0:
            return None

        step = abs(increment)
        if increment > 0.0:
            relative_angle = (angle - scan.angle_min) % (2.0 * pi)
        else:
            relative_angle = (scan.angle_min - angle) % (2.0 * pi)

        scan_span = step * (sample_count - 1)
        if relative_angle > scan_span + step / 2.0:
            return None

        index = int(floor(relative_angle / step + 0.5))
        return index if 0 <= index < sample_count else None

    @staticmethod
    def logit(probability: float) -> float:
        return log(probability / (1.0 - probability))

    @staticmethod
    def inverse_logit(value: float) -> float:
        return 1.0 / (1.0 + exp(-value))

    @staticmethod
    def between_pi_and_neg_pi(angle: float) -> float:
        value = fmod(angle, 2.0 * pi)
        return value if value < pi else value - 2.0 * pi

    @staticmethod
    def _yaw(quaternion) -> float:
        return atan2(
            2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
            1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OccupancyGridMapping()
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
