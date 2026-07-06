# Blueberry ROS2 Follower Design

## Goal

Build a ROS2 Python package that deploys a trained YOLOv8 blueberry detector on a mobile robot and follows ripe blueberries safely. The package should be easy to clone into a VM or robot workspace, build with `colcon`, configure through launch parameters, and run against common camera, lidar, and velocity topics.

## Package Scope

The first version will be a single-node package named `blueberry_follower`. It will:

- Subscribe to a camera image topic, default `/camera/image_raw`.
- Subscribe to a lidar scan topic, default `/scan`.
- Publish velocity commands to `/cmd_vel`.
- Run YOLOv8 inference with a configurable `.pt` model path.
- Track the best `blueberry_ripe` detection and convert it into simple follow commands.
- Stop safely when no target is visible, lidar is too close, or sensor data times out.

This version will not depend on Nav2, mapping, localization, or autonomous path planning. It is focused on direct visual servoing plus front-distance safety.

## Architecture

The package will contain one executable node, `blueberry_follower_node`.

The node has four main responsibilities:

- Image handling: convert `sensor_msgs/Image` into OpenCV images with `cv_bridge`.
- Detection: run Ultralytics YOLOv8, filter by target class and confidence, then select a follow target.
- Safety sensing: keep the latest `sensor_msgs/LaserScan` and compute the front obstacle distance.
- Control: publish `geometry_msgs/Twist` using target horizontal error and lidar distance.

The first build will keep these responsibilities in one node for simple deployment and debugging. Helper methods inside the node will keep detection selection, scan processing, and command generation separate enough to test and tune.

## Data Flow

Camera frames arrive on `image_topic`. Each frame is passed through the YOLO model. The node filters detections by `target_class_name` and `confidence_threshold`. If multiple ripe blueberries are detected, it chooses the target with the largest bounding box area, since the largest target is usually closest and most useful for following.

The chosen bounding box center is compared with the image center. That normalized horizontal error becomes angular velocity: target left means turn left, target right means turn right.

Laser scans arrive on `scan_topic`. The node computes the minimum finite range inside a front angular window. If the front distance is below `stop_distance`, the node publishes zero velocity. If the target is visible and the front distance is greater than `desired_distance`, the node moves forward slowly while steering toward the target.

## Control Behavior

The node publishes zero velocity when:

- No target is detected.
- Target confidence is below threshold.
- The latest camera frame is older than `sensor_timeout`.
- The latest lidar scan is older than `sensor_timeout`.
- Front lidar distance is below `stop_distance`.

When the target is visible:

- Angular speed is proportional to horizontal image error and clamped by `max_angular_speed`.
- Linear speed is enabled only when the target is near the image center enough and lidar distance is above `desired_distance`.
- Linear speed is clamped by `max_linear_speed`.

This keeps the first implementation predictable: find ripe blueberry, center it, approach slowly, stop at a safe distance.

## Configuration

Defaults will be stored in `config/follower.yaml` and exposed in `launch/blueberry_follower.launch.py`.

Initial defaults:

- `image_topic`: `/camera/image_raw`
- `scan_topic`: `/scan`
- `cmd_vel_topic`: `/cmd_vel`
- `model_path`: package `weights/best.pt`
- `target_class_name`: `blueberry_ripe`
- `confidence_threshold`: `0.45`
- `desired_distance`: `0.8`
- `stop_distance`: `0.45`
- `front_angle_deg`: `30.0`
- `sensor_timeout`: `1.0`
- `max_linear_speed`: `0.18`
- `max_angular_speed`: `0.6`
- `angular_gain`: `1.2`
- `center_deadband`: `0.08`

Topic names and tuning values can be changed from the launch file without editing Python code.

## Model Packaging

The package will include a `weights/` directory and expect a deployable YOLOv8 `.pt` file there. The README will explain replacing `weights/best.pt` with the cloud-trained model downloaded from AutoDL.

Because model files can become large, the repo will include `.gitignore` guidance. For the first handoff, the package can include the current best model if it is small enough for normal GitHub use. If GitHub rejects the file size, the README will document placing the file manually after cloning.

## Dependencies

ROS2 runtime dependencies:

- `rclpy`
- `sensor_msgs`
- `geometry_msgs`
- `cv_bridge`

Python dependencies:

- `ultralytics`
- `opencv-python`
- `numpy`

The README will include install commands for Ubuntu/ROS2:

- Install ROS packages through `apt`.
- Install Python packages through `pip`.
- Build with `colcon build`.

## Launch And Use

The package will provide a launch file:

```bash
ros2 launch blueberry_follower blueberry_follower.launch.py
```

The user can override topics:

```bash
ros2 launch blueberry_follower blueberry_follower.launch.py image_topic:=/camera/color/image_raw scan_topic:=/scan cmd_vel_topic:=/cmd_vel
```

The README will also include useful checks:

- `ros2 topic list`
- `ros2 topic echo /cmd_vel`
- `ros2 topic hz /camera/image_raw`
- `ros2 topic hz /scan`

## Testing

Local verification will include:

- Python syntax/import checks.
- Package metadata check.
- Static inspection that launch/config paths match installed package data.

Robot-side verification will include:

- Start the camera and lidar nodes.
- Launch the follower with `max_linear_speed` set low.
- Confirm `/cmd_vel` stays zero when no blueberry is visible.
- Show a ripe blueberry in frame and confirm angular velocity turns toward it.
- Move an obstacle close to the lidar front sector and confirm velocity returns to zero.

## GitHub Handoff

After implementation, the workspace will be made GitHub-ready with:

- A clean package directory.
- README setup and run instructions.
- Launch and config files.
- Dependency notes for ROS2 and Python.

The user can then push to GitHub and clone inside the VM or robot with:

```bash
git clone <repo-url>
colcon build --packages-select blueberry_follower
```
