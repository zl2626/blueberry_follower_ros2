# Blueberry Follower

ROS2 Python package for following ripe blueberries with a YOLOv8 detector, a camera, and a front lidar safety check.

## Topics

Defaults:

- Image input: `/camera/image_raw`
- Lidar input: `/scan`
- Velocity output: `/cmd_vel`

All topic names can be changed through launch arguments.

## Install Dependencies

On Ubuntu with ROS2 sourced:

```bash
sudo apt update
sudo apt install -y ros-$ROS_DISTRO-cv-bridge ros-$ROS_DISTRO-sensor-msgs ros-$ROS_DISTRO-geometry-msgs
python3 -m pip install -U ultralytics opencv-python numpy
```

## Add Model

Copy the trained model into:

```text
blueberry_follower/weights/best.pt
```

The model should contain these classes:

```text
0: blueberry_green
1: blueberry_ripe
```

## Build

From the ROS2 workspace root:

```bash
colcon build --packages-select blueberry_follower
source install/setup.bash
```

## Run

```bash
ros2 launch blueberry_follower blueberry_follower.launch.py
```

Override topics:

```bash
ros2 launch blueberry_follower blueberry_follower.launch.py \
  image_topic:=/camera/color/image_raw \
  scan_topic:=/scan \
  cmd_vel_topic:=/cmd_vel
```

Use GPU if the robot has CUDA PyTorch installed:

```bash
ros2 launch blueberry_follower blueberry_follower.launch.py device:=0
```

## Safe First Test

Start with slow motion:

```bash
ros2 launch blueberry_follower blueberry_follower.launch.py max_linear_speed:=0.05 max_angular_speed:=0.25
```

Useful checks:

```bash
ros2 topic list
ros2 topic hz /camera/image_raw
ros2 topic hz /scan
ros2 topic echo /cmd_vel
```

Expected behavior:

- No ripe blueberry visible: `/cmd_vel` stays zero.
- Ripe blueberry left of image center: positive angular velocity.
- Ripe blueberry right of image center: negative angular velocity.
- Obstacle closer than `stop_distance`: `/cmd_vel` returns to zero.
