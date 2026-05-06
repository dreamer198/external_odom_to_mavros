# external_odom_to_mavros

这是一个 ROS 2 桥接节点，用于通过 MAVROS 将外部定位估计发送给 PX4。

本包可以订阅以下任意一种输入消息：

- `nav_msgs/msg/Odometry`
- `geometry_msgs/msg/PoseStamped`

并将位姿重新发布到：

- `/uav<ROS_DOMAIN_ID>/vision_pose/pose`

它适用于将 FAST-LIO2、FAST-LIO、LIO-SAM、VINS、OpenVINS、动作捕捉、UWB 或其他外部定位结果送入 PX4 EKF2 进行融合。

## 测试环境

```text
Ubuntu 22.04
ROS 2 Humble
PX4 + MAVROS
```

## 构建

将本仓库克隆到 ROS 2 工作空间中：

```bash
mkdir -p ~/px4_lio_ws/src
cd ~/px4_lio_ws/src
git clone https://github.com/dreamer198/external_odom_to_mavros.git
```

构建：

```bash
cd ~/px4_lio_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 使用方法

### FAST-LIO2 Odometry 输入

FAST-LIO2 通常会在 `/Odometry` 上发布 `nav_msgs/msg/Odometry`。

```bash
ros2 launch external_odom_to_mavros bridge.launch.py \
  input_type:=odometry \
  input_topic:=/Odometry \
  output_frame_id:=map \
  publish_rate:=30.0
```

### PoseStamped 输入

如果你的定位节点已经发布 `geometry_msgs/msg/PoseStamped`：

```bash
ros2 launch external_odom_to_mavros bridge.launch.py \
  input_type:=pose_stamped \
  input_topic:=/external_pose
```

默认情况下，输出话题会根据 `ROS_DOMAIN_ID` 自动选择：

```text
ROS_DOMAIN_ID=1 -> /uav1/vision_pose/pose
ROS_DOMAIN_ID=2 -> /uav2/vision_pose/pose
ROS_DOMAIN_ID=3 -> /uav3/vision_pose/pose
```

如果 `ROS_DOMAIN_ID` 未设置、不是有效数字，或者小于 `0`，桥接节点会使用
`/uav0/vision_pose/pose`。

### 使用 YAML 运行

```bash
ros2 run external_odom_to_mavros bridge_node \
  --ros-args --params-file ~/px4_lio_ws/src/external_odom_to_mavros/config/fastlio2.yaml
```

## 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `input_type` | `odometry` | 输入消息类型，可使用 `odometry` 或 `pose_stamped`。 |
| `input_topic` | `/Odometry` | 外部定位输入话题。 |
| `output_topic` | `/uav<ROS_DOMAIN_ID>/vision_pose/pose` | MAVROS vision pose 输出话题。 |
| `output_frame_id` | `map` | 输出消息使用的 frame ID。 |
| `publish_rate` | `30.0` | 输出发布频率，单位 Hz。 |
| `max_input_age` | `0.2` | 如果输入数据超过该时间未更新，则停止发布，单位秒。 |
| `use_input_stamp` | `false` | 是否使用输入消息的时间戳，而不是当前 ROS 时间。 |
| `use_input_frame_id` | `false` | 是否使用输入消息的 frame ID，而不是 `output_frame_id`。 |

## 坐标系

向 MAVROS 发布数据时，请使用标准 ROS 坐标约定：

```text
ROS 机体系：FLU
X 向前
Y 向左
Z 向上

ROS 世界系：ENU
X 向东，或局部坐标系向前
Y 向北，或局部坐标系向左
Z 向上
```

MAVROS 会在发送给 PX4 之前处理 ENU/FLU 到 NED/FRD 的坐标转换。

飞行前，请务必手动移动飞机，检查方向是否正确：

| 运动 | 期望的 ROS 输出 |
|------|-----------------|
| 向上移动 | `z` 增大 |
| 向前移动 | `x` 增大 |
| 向左移动 | `y` 增大 |

如果方向不正确，请检查上游定位坐标系、传感器外参，或者在本桥接节点之前添加专门的坐标转换节点。

## PX4 注意事项

PX4 EKF2 必须配置为融合外部视觉数据。

常见需要检查的参数：

```text
EKF2_EV_CTRL
EKF2_HGT_REF
EKF2_EV_DELAY
EKF2_EV_POS_X
EKF2_EV_POS_Y
EKF2_EV_POS_Z
```

PX4 文档建议外部视觉估计的发布频率大约为 30 Hz 到 50 Hz。

## 许可证

MIT
