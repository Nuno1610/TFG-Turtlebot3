#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class InitialPosePublisher(Node):
    def __init__(self) -> None:
        super().__init__("initial_pose_publisher")
        self.declare_parameter("x", -2.0)
        self.declare_parameter("y", -0.5)
        self.declare_parameter("yaw", 0.0)
        self.declare_parameter("delay", 5.0)
        self.attempts = 0
        self.max_attempts = 60
        self.elapsed_ticks = 0
        self.done = False
        self.succeeded = False
        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(1.0, self.publish_pose)

    def _wait_or_timeout(self, dependency: str) -> None:
        self.attempts += 1
        if self.attempts >= self.max_attempts:
            self.timer.cancel()
            self.done = True
            self.get_logger().error(f"Timed out waiting for {dependency}")

    def publish_pose(self) -> None:
        self.elapsed_ticks += 1
        if self.elapsed_ticks < int(self.get_parameter("delay").value):
            return
        if self.publisher.get_subscription_count() == 0:
            self._wait_or_timeout("an /initialpose subscriber")
            return
        try:
            odom_transform = self.tf_buffer.lookup_transform(
                "odom", "base_footprint", Time()
            )
        except TransformException as error:
            self._wait_or_timeout(f"the odom transform: {error}")
            return
        yaw = float(self.get_parameter("yaw").value)
        message = PoseWithCovarianceStamped()
        message.header.frame_id = "map"
        # AMCL's TF buffer can lag the latest odometry transform slightly.
        message.header.stamp = (
            Time.from_msg(odom_transform.header.stamp) - Duration(seconds=0.5)
        ).to_msg()
        message.pose.pose.position.x = float(self.get_parameter("x").value)
        message.pose.pose.position.y = float(self.get_parameter("y").value)
        message.pose.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(yaw / 2.0)
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = 0.0685
        self.publisher.publish(message)
        self.get_logger().info(
            f"Published initial pose x={message.pose.pose.position.x:.2f} "
            f"y={message.pose.pose.position.y:.2f} yaw={yaw:.2f}"
        )
        self.succeeded = True
        self.done = True
        self.timer.cancel()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = InitialPosePublisher()
    failed = False
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node)
        failed = node.done and not node.succeeded
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        raise RuntimeError("Failed to publish the initial pose")


if __name__ == "__main__":
    main()
