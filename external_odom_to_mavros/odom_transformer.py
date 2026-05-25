#!/usr/bin/env python3
"""Republish odometry from a tilted sensor body into the vehicle's base_link frame.

Subscribes to a `nav_msgs/Odometry` whose pose is `T_world_sensor` (e.g. FAST-LIO
publishing the MID360 IMU pose). Applies a static mounting transform
`T_base_sensor` and republishes pose with twist also expressed in base_link.

Two output modes:
  * gravity_align=False (default): output is `T_world_base`, where `world`
    is FAST-LIO's `camera_init` (the initial IMU body frame, generally NOT
    gravity-aligned). Use this for downstream consumers that share the same
    world frame as `/cloud_registered` (e.g. EGO-Planner's grid_map).
  * gravity_align=True: post-multiply by `T_base_sensor` again on the left
    so the output pose lives in a gravity-aligned world. This relies on the
    drone being level on the ground when FAST-LIO initializes, so that
    `T_world_camera_init == T_base_sensor`. Use this for PX4 vision_pose so
    EKF orientation matches the FCU IMU.
"""

import math
from typing import Tuple

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return np.eye(3)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw),     2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw),     1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw),     2 * (qy * qz + qx * qw),     1 - 2 * (qx * qx + qy * qy)],
    ])


def rot_to_quat(R: np.ndarray) -> Tuple[float, float, float, float]:
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    return qx, qy, qz, qw


def rpy_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


class OdomTransformer(Node):
    def __init__(self):
        super().__init__("odom_transformer")

        self.declare_parameter("input_topic", "/Odometry")
        self.declare_parameter("output_topic", "/Odometry_base")
        self.declare_parameter("output_child_frame_id", "base_link")
        self.declare_parameter("output_frame_id", "")
        # T_base_sensor: pose of the sensor body (IMU) origin expressed in base_link frame.
        # For a MID360 mounted above the FCU and tilted nose-down 30 deg, defaults are
        # a 5 cm vertical offset and a +30 deg pitch (ROS FLU, right-hand about Y).
        self.declare_parameter("mount_x", 0.0)
        self.declare_parameter("mount_y", 0.0)
        self.declare_parameter("mount_z", 0.10)
        self.declare_parameter("mount_roll_deg", 0.0)
        self.declare_parameter("mount_pitch_deg", 30.0)
        self.declare_parameter("mount_yaw_deg", 0.0)
        self.declare_parameter("gravity_align", False)

        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value
        self.output_child_frame_id = self.get_parameter("output_child_frame_id").value
        self.output_frame_id = self.get_parameter("output_frame_id").value
        self.gravity_align = bool(self.get_parameter("gravity_align").value)

        mx = float(self.get_parameter("mount_x").value)
        my = float(self.get_parameter("mount_y").value)
        mz = float(self.get_parameter("mount_z").value)
        roll = math.radians(float(self.get_parameter("mount_roll_deg").value))
        pitch = math.radians(float(self.get_parameter("mount_pitch_deg").value))
        yaw = math.radians(float(self.get_parameter("mount_yaw_deg").value))

        R_base_sensor = rpy_to_rot(roll, pitch, yaw)
        t_base_sensor = np.array([mx, my, mz])

        self.R_base_sensor = R_base_sensor
        self.t_base_sensor = t_base_sensor
        self.R_sensor_base = R_base_sensor.T
        self.t_sensor_base = -self.R_sensor_base @ t_base_sensor

        self.pub = self.create_publisher(Odometry, output_topic, 10)
        self.sub = self.create_subscription(Odometry, input_topic, self.cb, 20)

        self.get_logger().info(f"input_topic:  {input_topic}")
        self.get_logger().info(f"output_topic: {output_topic}")
        self.get_logger().info(
            f"mount T_base_sensor: xyz=[{mx:.4f},{my:.4f},{mz:.4f}] "
            f"rpy_deg=[{math.degrees(roll):.2f},{math.degrees(pitch):.2f},"
            f"{math.degrees(yaw):.2f}]"
        )
        self.get_logger().info(f"gravity_align: {self.gravity_align}")

    def cb(self, msg: Odometry):
        out = Odometry()
        out.header = msg.header
        if self.output_frame_id:
            out.header.frame_id = self.output_frame_id
        out.child_frame_id = self.output_child_frame_id

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        p_ws = np.array([p.x, p.y, p.z])
        R_ws = quat_to_rot(q.x, q.y, q.z, q.w)

        R_wb = R_ws @ self.R_sensor_base
        p_wb = p_ws + R_ws @ self.t_sensor_base

        if self.gravity_align:
            R_wb = self.R_base_sensor @ R_wb
            p_wb = self.R_base_sensor @ p_wb + self.t_base_sensor

        qx, qy, qz, qw = rot_to_quat(R_wb)

        out.pose.pose.position.x = float(p_wb[0])
        out.pose.pose.position.y = float(p_wb[1])
        out.pose.pose.position.z = float(p_wb[2])
        out.pose.pose.orientation.x = qx
        out.pose.pose.orientation.y = qy
        out.pose.pose.orientation.z = qz
        out.pose.pose.orientation.w = qw
        out.pose.covariance = msg.pose.covariance

        v_s = np.array([
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.linear.z,
        ])
        w_s = np.array([
            msg.twist.twist.angular.x,
            msg.twist.twist.angular.y,
            msg.twist.twist.angular.z,
        ])

        v_base_in_sensor = v_s + np.cross(w_s, self.t_sensor_base)
        v_b = self.R_base_sensor @ v_base_in_sensor
        w_b = self.R_base_sensor @ w_s

        out.twist.twist.linear.x = float(v_b[0])
        out.twist.twist.linear.y = float(v_b[1])
        out.twist.twist.linear.z = float(v_b[2])
        out.twist.twist.angular.x = float(w_b[0])
        out.twist.twist.angular.y = float(w_b[1])
        out.twist.twist.angular.z = float(w_b[2])
        out.twist.covariance = msg.twist.covariance

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTransformer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()