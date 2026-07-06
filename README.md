# Blueberry Follower ROS2

ROS2 package for ripe blueberry target following with YOLOv8, camera input, lidar safety distance, and `/cmd_vel` output.

The ROS2 package lives in:

```text
blueberry_follower/
```

## Clone In ROS2 Workspace

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/zl2626/blueberry_follower_ros2.git
cd ~/ros2_ws
```

## Install Dependencies

```bash
sudo apt update
sudo apt install -y ros-$ROS_DISTRO-cv-bridge ros-$ROS_DISTRO-sensor-msgs ros-$ROS_DISTRO-geometry-msgs
python3 -m pip install -U ultralytics opencv-python numpy
```

## Build

```bash
colcon build --packages-select blueberry_follower
source install/setup.bash
```

## Run

Default topics:

- Camera: `/camera/image_raw`
- Lidar: `/scan`
- Velocity: `/cmd_vel`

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

Start slowly for the first robot test:

```bash
ros2 launch blueberry_follower blueberry_follower.launch.py max_linear_speed:=0.05 max_angular_speed:=0.25
```

More details are in [blueberry_follower/README.md](blueberry_follower/README.md).
