#!/usr/bin/env python3

import os
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


def default_output_topic():
    domain_id = os.getenv("ROS_DOMAIN_ID", "0")

    try:
        uav_id = int(domain_id)
    except ValueError:
        uav_id = 0

    if uav_id < 0:
        uav_id = 0

    return f"/uav{uav_id}/vision_pose/pose"


class ExternalOdomToMavrosBridge(Node):
    """Bridge external localization estimates to MAVROS vision pose input."""

    def __init__(self):
        super().__init__("external_odom_to_mavros_bridge")

        self.declare_parameter("input_type", "odometry")
        self.declare_parameter("input_topic", "/Odometry")
        self.declare_parameter("output_topic", default_output_topic())
        self.declare_parameter("output_frame_id", "map")
        self.declare_parameter("publish_rate", 30.0)
        self.declare_parameter("max_input_age", 0.2)
        self.declare_parameter("use_input_stamp", False)
        self.declare_parameter("use_input_frame_id", False)

        self.input_type = self.get_parameter("input_type").value.lower()
        self.input_topic = self.get_parameter("input_topic").value
        self.output_topic = self.get_parameter("output_topic").value
        self.publish_rate = float(self.get_parameter("publish_rate").value)

        self.latest_pose: Optional[PoseStamped] = None
        self.latest_input_time = None

        self.pose_pub = self.create_publisher(PoseStamped, self.output_topic, 10)
        self._create_input_subscription()
        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)

        self.get_logger().info(f"input_type:  {self.input_type}")
        self.get_logger().info(f"input_topic: {self.input_topic}")
        self.get_logger().info(f"output:      {self.output_topic}")

    def _create_input_subscription(self):
        if self.input_type in ("odometry", "odom", "nav_msgs/Odometry"):
            self.input_type = "odometry"
            self.input_sub = self.create_subscription(
                Odometry,
                self.input_topic,
                self.odom_callback,
                20,
            )
            return

        if self.input_type in ("pose", "pose_stamped", "geometry_msgs/PoseStamped"):
            self.input_type = "pose_stamped"
            self.input_sub = self.create_subscription(
                PoseStamped,
                self.input_topic,
                self.pose_callback,
                20,
            )
            return

        raise ValueError(
            "Unsupported input_type. Use 'odometry' or 'pose_stamped'."
        )

    def odom_callback(self, msg: Odometry):
        pose_msg = PoseStamped()
        pose_msg.header = msg.header
        pose_msg.pose = msg.pose.pose
        self.store_pose(pose_msg)

    def pose_callback(self, msg: PoseStamped):
        self.store_pose(msg)

    def store_pose(self, msg: PoseStamped):
        self.latest_pose = msg
        self.latest_input_time = self.get_clock().now()

    def timer_callback(self):
        if self.latest_pose is None or self.latest_input_time is None:
            return

        now = self.get_clock().now()
        age = (now - self.latest_input_time).nanoseconds * 1e-9
        max_input_age = float(self.get_parameter("max_input_age").value)

        if age > max_input_age:
            self.get_logger().warn(
                f"External localization timeout: {age:.3f}s",
                throttle_duration_sec=1.0,
            )
            return

        out = PoseStamped()
        use_input_stamp = bool(self.get_parameter("use_input_stamp").value)
        use_input_frame_id = bool(self.get_parameter("use_input_frame_id").value)

        out.header.stamp = self.latest_pose.header.stamp if use_input_stamp else now.to_msg()
        out.header.frame_id = (
            self.latest_pose.header.frame_id
            if use_input_frame_id
            else self.get_parameter("output_frame_id").value
        )
        out.pose = self.latest_pose.pose

        self.pose_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ExternalOdomToMavrosBridge()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
