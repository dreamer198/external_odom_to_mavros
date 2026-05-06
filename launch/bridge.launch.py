import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def default_output_topic():
    domain_id = os.getenv("ROS_DOMAIN_ID", "0")

    try:
        uav_id = int(domain_id)
    except ValueError:
        uav_id = 0

    if uav_id < 0:
        uav_id = 0

    return f"/uav{uav_id}/vision_pose/pose"


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("input_type", default_value="odometry"),
            DeclareLaunchArgument("input_topic", default_value="/Odometry"),
            DeclareLaunchArgument(
                "output_topic",
                default_value=default_output_topic(),
            ),
            DeclareLaunchArgument("output_frame_id", default_value="map"),
            DeclareLaunchArgument("publish_rate", default_value="30.0"),
            DeclareLaunchArgument("max_input_age", default_value="0.2"),
            DeclareLaunchArgument("use_input_stamp", default_value="false"),
            DeclareLaunchArgument("use_input_frame_id", default_value="false"),
            Node(
                package="external_odom_to_mavros",
                executable="bridge_node",
                name="external_odom_to_mavros_bridge",
                output="screen",
                parameters=[
                    {
                        "input_type": LaunchConfiguration("input_type"),
                        "input_topic": LaunchConfiguration("input_topic"),
                        "output_topic": LaunchConfiguration("output_topic"),
                        "output_frame_id": LaunchConfiguration("output_frame_id"),
                        "publish_rate": LaunchConfiguration("publish_rate"),
                        "max_input_age": LaunchConfiguration("max_input_age"),
                        "use_input_stamp": LaunchConfiguration("use_input_stamp"),
                        "use_input_frame_id": LaunchConfiguration("use_input_frame_id"),
                    }
                ],
            ),
        ]
    )
