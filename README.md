# external_odom_to_mavros

ROS 2 bridge for sending external localization estimates to PX4 through MAVROS.

The package subscribes to either:

- `nav_msgs/msg/Odometry`
- `geometry_msgs/msg/PoseStamped`

and republishes the pose to:

- `/uav<ROS_DOMAIN_ID>/vision_pose/pose`

This is useful when feeding FAST-LIO2, FAST-LIO, LIO-SAM, VINS, OpenVINS, motion capture, UWB, or other external localization results into PX4 EKF2.

## Tested Environment

```text
Ubuntu 22.04
ROS 2 Humble
PX4 + MAVROS
```

## Build

Clone this repository into a ROS 2 workspace:

```bash
mkdir -p ~/px4_lio_ws/src
cd ~/px4_lio_ws/src
git clone https://github.com/<your-name>/external_odom_to_mavros.git
```

Build:

```bash
cd ~/px4_lio_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Usage

### FAST-LIO2 Odometry Input

FAST-LIO2 commonly publishes `nav_msgs/msg/Odometry` on `/Odometry`.

```bash
ros2 launch external_odom_to_mavros bridge.launch.py \
  input_type:=odometry \
  input_topic:=/Odometry \
  output_frame_id:=map \
  publish_rate:=30.0
```

### PoseStamped Input

If your localization node already publishes `geometry_msgs/msg/PoseStamped`:

```bash
ros2 launch external_odom_to_mavros bridge.launch.py \
  input_type:=pose_stamped \
  input_topic:=/external_pose
```

By default, the output topic is selected from `ROS_DOMAIN_ID`:

```text
ROS_DOMAIN_ID=1 -> /uav1/vision_pose/pose
ROS_DOMAIN_ID=2 -> /uav2/vision_pose/pose
ROS_DOMAIN_ID=3 -> /uav3/vision_pose/pose
```

If `ROS_DOMAIN_ID` is unset, invalid, or less than `1`, the bridge uses
`/uav1/vision_pose/pose`.

### Run With YAML

```bash
ros2 run external_odom_to_mavros bridge_node \
  --ros-args --params-file ~/px4_lio_ws/src/external_odom_to_mavros/config/fastlio2.yaml
```

## Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `input_type` | `odometry` | Input message type. Use `odometry` or `pose_stamped`. |
| `input_topic` | `/Odometry` | External localization input topic. |
| `output_topic` | `/uav<ROS_DOMAIN_ID>/vision_pose/pose` | MAVROS vision pose topic. |
| `output_frame_id` | `map` | Frame ID used for the output message. |
| `publish_rate` | `30.0` | Output publish rate in Hz. |
| `max_input_age` | `0.2` | Stop publishing if input data is older than this many seconds. |
| `use_input_stamp` | `false` | Use input message timestamp instead of current ROS time. |
| `use_input_frame_id` | `false` | Use input message frame ID instead of `output_frame_id`. |

## Coordinate Frames

Publish data to MAVROS using normal ROS conventions:

```text
ROS body frame: FLU
X forward
Y left
Z up

ROS world frame: ENU
X east or local forward
Y north or local left
Z up
```

MAVROS handles the ENU/FLU to NED/FRD conversion before sending data to PX4.

Before flying, always verify the direction by moving the vehicle by hand:

| Motion | Expected ROS Output |
|--------|---------------------|
| Move upward | `z` increases |
| Move forward | `x` increases |
| Move left | `y` increases |

If the direction is wrong, fix the upstream localization frame, sensor extrinsics, or add a dedicated frame conversion before this bridge.

## PX4 Notes

PX4 EKF2 must be configured to fuse external vision data.

Common parameters to check:

```text
EKF2_EV_CTRL
EKF2_HGT_REF
EKF2_EV_DELAY
EKF2_EV_POS_X
EKF2_EV_POS_Y
EKF2_EV_POS_Z
```

PX4 documentation recommends external vision estimates at about 30 Hz to 50 Hz.

## License

MIT
