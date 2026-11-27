#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


class InitialPosePublisher(Node):
    def __init__(self) -> None:
        super().__init__("initial_pose_publisher")
        self.declare_parameter("x", -2.0)
        self.declare_parameter("y", -0.5)
        self.declare_parameter("yaw", 0.0)
        self.declare_parameter("delay", 5.0)
        self.attempts = 0
        self.elapsed_ticks = 0
        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.timer = self.create_timer(1.0, self.publish_pose)

    def publish_pose(self) -> None:
        self.elapsed_ticks += 1
        if self.elapsed_ticks < int(self.get_parameter("delay").value):
            return
        if self.attempts >= 10:
            self.timer.cancel()
            return
        yaw = float(self.get_parameter("yaw").value)
        message = PoseWithCovarianceStamped()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x = float(self.get_parameter("x").value)
        message.pose.pose.position.y = float(self.get_parameter("y").value)
        message.pose.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(yaw / 2.0)
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = 0.0685
        self.publisher.publish(message)
        self.get_logger().info(
            "Published initial pose attempt %d x=%.2f y=%.2f yaw=%.2f",
            self.attempts + 1,
            message.pose.pose.position.x,
            message.pose.pose.position.y,
            yaw,
        )
        self.attempts += 1


def main(args=None) -> None:
    rclpy.init(args=args)
    node = InitialPosePublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
