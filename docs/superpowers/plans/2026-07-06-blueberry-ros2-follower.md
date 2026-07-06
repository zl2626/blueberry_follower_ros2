# Blueberry ROS2 Follower Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a ROS2 Python package that detects ripe blueberries with YOLOv8, reads front lidar distance, and publishes safe target-following `/cmd_vel` commands.

**Architecture:** Keep the deployable ROS2 surface as one node, `blueberry_follower_node`, but put target selection and motion command math in small pure-Python modules. Unit tests cover the pure modules on Windows; ROS2 build and launch verification happens in Ubuntu/ROS2.

**Tech Stack:** ROS2 `rclpy`, `sensor_msgs`, `geometry_msgs`, `cv_bridge`, Ultralytics YOLOv8, OpenCV, Python `pytest`.

---

## File Structure

- Create `blueberry_follower/package.xml`: ROS2 package manifest and runtime dependencies.
- Create `blueberry_follower/setup.py`: Python package installation, console script, launch/config/weights install data.
- Create `blueberry_follower/setup.cfg`: ROS2 console script install paths.
- Create `blueberry_follower/resource/blueberry_follower`: ament resource marker.
- Create `blueberry_follower/blueberry_follower/__init__.py`: Python package marker.
- Create `blueberry_follower/blueberry_follower/control.py`: pure functions for lidar front-distance extraction and follow command generation.
- Create `blueberry_follower/blueberry_follower/detector.py`: pure functions for selecting a YOLO target from detection arrays.
- Create `blueberry_follower/blueberry_follower/follower_node.py`: ROS2 node that connects subscriptions, YOLO inference, safety checks, and `/cmd_vel`.
- Create `blueberry_follower/config/follower.yaml`: default parameters.
- Create `blueberry_follower/launch/blueberry_follower.launch.py`: launch file with overridable topic/model/control parameters.
- Create `blueberry_follower/weights/README.md`: model placement instructions.
- Create `blueberry_follower/README.md`: VM/robot setup, run, tune, and verification instructions.
- Create `tests/test_control.py`: unit tests for `control.py`.
- Create `tests/test_detector.py`: unit tests for `detector.py`.
- Create `.gitignore`: keep training data, virtual environments, caches, and large generated archives out of Git.

## Task 1: Repository Hygiene And Package Scaffold

**Files:**
- Create: `.gitignore`
- Create: `blueberry_follower/package.xml`
- Create: `blueberry_follower/setup.py`
- Create: `blueberry_follower/setup.cfg`
- Create: `blueberry_follower/resource/blueberry_follower`
- Create: `blueberry_follower/blueberry_follower/__init__.py`

- [ ] **Step 1: Write `.gitignore`**

Create `.gitignore` with:

```gitignore
__pycache__/
*.py[cod]
.pytest_cache/
.mypy_cache/
.ruff_cache/

build/
install/
log/

*.zip
*.7z
*.tar
*.tar.gz

blueberry_yolov8_training/
.venv/
venv/

*.onnx
*.engine
*.torchscript
```

Do not ignore `blueberry_follower/weights/*.pt` in this first version, because the user may choose to commit a deployable model under GitHub's 100 MB file limit. If the final cloud model is too large, add the file through GitHub Releases instead of committing it.

- [ ] **Step 2: Create ROS2 package manifest**

Create `blueberry_follower/package.xml` with:

```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>blueberry_follower</name>
  <version>0.1.0</version>
  <description>YOLOv8-based ripe blueberry follower for a ROS2 mobile robot.</description>
  <maintainer email="user@example.com">blueberry_follower maintainer</maintainer>
  <license>MIT</license>

  <buildtool_depend>ament_python</buildtool_depend>

  <depend>rclpy</depend>
  <depend>sensor_msgs</depend>
  <depend>geometry_msgs</depend>
  <depend>cv_bridge</depend>

  <exec_depend>python3-numpy</exec_depend>
  <exec_depend>python3-opencv</exec_depend>

  <test_depend>ament_lint_auto</test_depend>
  <test_depend>ament_lint_common</test_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

- [ ] **Step 3: Create Python setup files**

Create `blueberry_follower/setup.py` with:

```python
from glob import glob
from setuptools import find_packages, setup


package_name = "blueberry_follower"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/weights", glob("weights/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="blueberry_follower maintainer",
    maintainer_email="user@example.com",
    description="YOLOv8-based ripe blueberry follower for a ROS2 mobile robot.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "blueberry_follower_node = blueberry_follower.follower_node:main",
        ],
    },
)
```

Create `blueberry_follower/setup.cfg` with:

```ini
[develop]
script_dir=$base/lib/blueberry_follower
[install]
install_scripts=$base/lib/blueberry_follower
```

- [ ] **Step 4: Create package marker files**

Create an empty file at `blueberry_follower/resource/blueberry_follower`.

Create `blueberry_follower/blueberry_follower/__init__.py` with:

```python
"""ROS2 package for YOLOv8 blueberry target following."""
```

- [ ] **Step 5: Commit scaffold**

Run:

```bash
git add .gitignore blueberry_follower/package.xml blueberry_follower/setup.py blueberry_follower/setup.cfg blueberry_follower/resource/blueberry_follower blueberry_follower/blueberry_follower/__init__.py
git commit -m "feat: scaffold blueberry follower package"
```

Expected: commit succeeds and does not include `blueberry_yolov8_training/` or `blueberry_cloud_train.zip`.

## Task 2: Control Logic With Tests

**Files:**
- Create: `blueberry_follower/blueberry_follower/control.py`
- Create: `tests/test_control.py`

- [ ] **Step 1: Write failing control tests**

Create `tests/test_control.py` with:

```python
from math import inf, radians

from blueberry_follower.control import (
    FollowConfig,
    TargetObservation,
    compute_follow_command,
    front_distance_from_scan,
)


def test_front_distance_uses_center_window_and_ignores_invalid_ranges():
    ranges = [1.8, 0.3, inf, 0.9, 2.0]
    distance = front_distance_from_scan(
        ranges=ranges,
        angle_min=-radians(40.0),
        angle_increment=radians(20.0),
        range_min=0.1,
        range_max=10.0,
        front_angle_rad=radians(20.0),
    )
    assert distance == 0.9


def test_front_distance_returns_none_without_valid_front_ranges():
    distance = front_distance_from_scan(
        ranges=[0.0, inf, 11.0],
        angle_min=-radians(10.0),
        angle_increment=radians(10.0),
        range_min=0.1,
        range_max=10.0,
        front_angle_rad=radians(20.0),
    )
    assert distance is None


def test_no_target_stops_robot():
    command = compute_follow_command(None, 1.2, FollowConfig())
    assert command.linear_x == 0.0
    assert command.angular_z == 0.0
    assert command.reason == "no_target"


def test_close_obstacle_stops_robot():
    command = compute_follow_command(
        TargetObservation(center_error=0.0, confidence=0.9, area=100.0),
        0.3,
        FollowConfig(stop_distance=0.45),
    )
    assert command.linear_x == 0.0
    assert command.angular_z == 0.0
    assert command.reason == "obstacle_too_close"


def test_centered_target_moves_forward():
    command = compute_follow_command(
        TargetObservation(center_error=0.03, confidence=0.9, area=100.0),
        1.3,
        FollowConfig(max_linear_speed=0.2, desired_distance=0.8, center_deadband=0.08),
    )
    assert command.linear_x == 0.2
    assert command.angular_z == 0.0
    assert command.reason == "tracking"


def test_right_side_target_turns_right_without_driving_forward():
    command = compute_follow_command(
        TargetObservation(center_error=0.5, confidence=0.9, area=100.0),
        1.3,
        FollowConfig(max_angular_speed=0.6, angular_gain=1.2, center_deadband=0.08),
    )
    assert command.linear_x == 0.0
    assert command.angular_z == -0.6
    assert command.reason == "tracking"
```

- [ ] **Step 2: Run tests and confirm failure**

Run:

```bash
python -m pytest tests/test_control.py -q
```

Expected: FAIL with `ModuleNotFoundError` or missing names from `blueberry_follower.control`.

- [ ] **Step 3: Implement control logic**

Create `blueberry_follower/blueberry_follower/control.py` with:

```python
from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Sequence


@dataclass(frozen=True)
class FollowConfig:
    max_linear_speed: float = 0.18
    max_angular_speed: float = 0.6
    angular_gain: float = 1.2
    desired_distance: float = 0.8
    stop_distance: float = 0.45
    center_deadband: float = 0.08


@dataclass(frozen=True)
class TargetObservation:
    center_error: float
    confidence: float
    area: float


@dataclass(frozen=True)
class FollowCommand:
    linear_x: float
    angular_z: float
    reason: str


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def front_distance_from_scan(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    front_angle_rad: float,
) -> float | None:
    half_window = front_angle_rad / 2.0
    valid_ranges: list[float] = []

    for index, distance in enumerate(ranges):
        angle = angle_min + index * angle_increment
        if abs(angle) > half_window:
            continue
        if not isfinite(distance):
            continue
        if distance < range_min or distance > range_max:
            continue
        valid_ranges.append(distance)

    if not valid_ranges:
        return None
    return min(valid_ranges)


def compute_follow_command(
    target: TargetObservation | None,
    front_distance: float | None,
    config: FollowConfig,
) -> FollowCommand:
    if target is None:
        return FollowCommand(0.0, 0.0, "no_target")

    if front_distance is None:
        return FollowCommand(0.0, 0.0, "no_scan")

    if front_distance <= config.stop_distance:
        return FollowCommand(0.0, 0.0, "obstacle_too_close")

    if abs(target.center_error) <= config.center_deadband:
        angular_z = 0.0
    else:
        angular_z = clamp(
            -config.angular_gain * target.center_error,
            -config.max_angular_speed,
            config.max_angular_speed,
        )

    linear_x = 0.0
    if abs(target.center_error) <= config.center_deadband and front_distance > config.desired_distance:
        linear_x = config.max_linear_speed

    return FollowCommand(linear_x, angular_z, "tracking")
```

- [ ] **Step 4: Run control tests and commit**

Run:

```bash
python -m pytest tests/test_control.py -q
```

Expected: `6 passed`.

Commit:

```bash
git add blueberry_follower/blueberry_follower/control.py tests/test_control.py
git commit -m "feat: add follower control logic"
```

## Task 3: Detection Target Selection With Tests

**Files:**
- Create: `blueberry_follower/blueberry_follower/detector.py`
- Create: `tests/test_detector.py`

- [ ] **Step 1: Write failing detector tests**

Create `tests/test_detector.py` with:

```python
from blueberry_follower.detector import select_target


def test_select_target_filters_class_and_confidence_then_chooses_largest_area():
    target = select_target(
        boxes_xyxy=[
            [10.0, 10.0, 30.0, 30.0],
            [30.0, 20.0, 90.0, 80.0],
            [0.0, 0.0, 120.0, 120.0],
        ],
        confidences=[0.9, 0.8, 0.99],
        class_ids=[1, 1, 0],
        class_names={0: "blueberry_green", 1: "blueberry_ripe"},
        target_class_name="blueberry_ripe",
        confidence_threshold=0.45,
        image_width=100,
    )

    assert target is not None
    assert target.confidence == 0.8
    assert target.area == 3600.0
    assert target.center_error == 0.2


def test_select_target_returns_none_when_only_low_confidence_target_exists():
    target = select_target(
        boxes_xyxy=[[10.0, 10.0, 30.0, 30.0]],
        confidences=[0.2],
        class_ids=[1],
        class_names={1: "blueberry_ripe"},
        target_class_name="blueberry_ripe",
        confidence_threshold=0.45,
        image_width=100,
    )

    assert target is None


def test_select_target_returns_none_when_target_class_is_absent():
    target = select_target(
        boxes_xyxy=[[10.0, 10.0, 30.0, 30.0]],
        confidences=[0.9],
        class_ids=[0],
        class_names={0: "blueberry_green", 1: "blueberry_ripe"},
        target_class_name="blueberry_ripe",
        confidence_threshold=0.45,
        image_width=100,
    )

    assert target is None
```

- [ ] **Step 2: Run tests and confirm failure**

Run:

```bash
python -m pytest tests/test_detector.py -q
```

Expected: FAIL with `ModuleNotFoundError` or missing `select_target`.

- [ ] **Step 3: Implement detector target selection**

Create `blueberry_follower/blueberry_follower/detector.py` with:

```python
from __future__ import annotations

from collections.abc import Mapping, Sequence

from .control import TargetObservation


def select_target(
    boxes_xyxy: Sequence[Sequence[float]],
    confidences: Sequence[float],
    class_ids: Sequence[int],
    class_names: Mapping[int, str],
    target_class_name: str,
    confidence_threshold: float,
    image_width: int,
) -> TargetObservation | None:
    best_target: TargetObservation | None = None

    if image_width <= 0:
        return None

    half_width = image_width / 2.0

    for box, confidence, class_id in zip(boxes_xyxy, confidences, class_ids):
        if class_names.get(int(class_id)) != target_class_name:
            continue
        if float(confidence) < confidence_threshold:
            continue

        x1, y1, x2, y2 = [float(value) for value in box]
        width = max(0.0, x2 - x1)
        height = max(0.0, y2 - y1)
        area = width * height
        if area <= 0.0:
            continue

        center_x = (x1 + x2) / 2.0
        center_error = (center_x - half_width) / half_width
        target = TargetObservation(center_error=center_error, confidence=float(confidence), area=area)

        if best_target is None or target.area > best_target.area:
            best_target = target

    return best_target
```

- [ ] **Step 4: Run detector and control tests**

Run:

```bash
python -m pytest tests/test_detector.py tests/test_control.py -q
```

Expected: `9 passed`.

- [ ] **Step 5: Commit detector logic**

Run:

```bash
git add blueberry_follower/blueberry_follower/detector.py tests/test_detector.py
git commit -m "feat: select blueberry detection targets"
```

## Task 4: ROS2 Follower Node

**Files:**
- Create: `blueberry_follower/blueberry_follower/follower_node.py`

- [ ] **Step 1: Create the node implementation**

Create `blueberry_follower/blueberry_follower/follower_node.py` with:

```python
from __future__ import annotations

from math import radians
from pathlib import Path

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from ultralytics import YOLO

from .control import FollowConfig, compute_follow_command, front_distance_from_scan
from .detector import select_target


class BlueberryFollowerNode(Node):
    def __init__(self) -> None:
        super().__init__("blueberry_follower_node")

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("model_path", "weights/best.pt")
        self.declare_parameter("target_class_name", "blueberry_ripe")
        self.declare_parameter("confidence_threshold", 0.45)
        self.declare_parameter("desired_distance", 0.8)
        self.declare_parameter("stop_distance", 0.45)
        self.declare_parameter("front_angle_deg", 30.0)
        self.declare_parameter("sensor_timeout", 1.0)
        self.declare_parameter("max_linear_speed", 0.18)
        self.declare_parameter("max_angular_speed", 0.6)
        self.declare_parameter("angular_gain", 1.2)
        self.declare_parameter("center_deadband", 0.08)
        self.declare_parameter("inference_imgsz", 1280)
        self.declare_parameter("device", "cpu")
        self.declare_parameter("control_rate_hz", 10.0)

        image_topic = self.get_parameter("image_topic").value
        scan_topic = self.get_parameter("scan_topic").value
        cmd_vel_topic = self.get_parameter("cmd_vel_topic").value

        self.bridge = CvBridge()
        self.model = YOLO(self._resolve_model_path(str(self.get_parameter("model_path").value)))
        self.latest_scan: LaserScan | None = None
        self.latest_scan_time = None
        self.latest_target = None
        self.latest_image_time = None

        self.cmd_pub = self.create_publisher(Twist, str(cmd_vel_topic), 10)
        self.create_subscription(Image, str(image_topic), self._on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, str(scan_topic), self._on_scan, qos_profile_sensor_data)

        control_period = 1.0 / float(self.get_parameter("control_rate_hz").value)
        self.create_timer(control_period, self._on_control_timer)

        self.get_logger().info(
            f"blueberry follower started: image={image_topic}, scan={scan_topic}, cmd_vel={cmd_vel_topic}"
        )

    def _resolve_model_path(self, model_path: str) -> str:
        path = Path(model_path).expanduser()
        if path.is_absolute():
            return str(path)

        package_share = Path(__file__).resolve().parents[2]
        candidate = package_share / model_path
        if candidate.exists():
            return str(candidate)

        local_candidate = Path.cwd() / model_path
        return str(local_candidate)

    def _on_scan(self, msg: LaserScan) -> None:
        self.latest_scan = msg
        self.latest_scan_time = self.get_clock().now()

    def _on_image(self, msg: Image) -> None:
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warning(f"failed to convert image: {exc}")
            self.latest_target = None
            return

        try:
            results = self.model.predict(
                image,
                imgsz=int(self.get_parameter("inference_imgsz").value),
                device=str(self.get_parameter("device").value),
                verbose=False,
            )
        except Exception as exc:
            self.get_logger().warning(f"YOLO inference failed: {exc}")
            self.latest_target = None
            return

        self.latest_image_time = self.get_clock().now()
        self.latest_target = self._target_from_results(results, image.shape[1])

    def _target_from_results(self, results, image_width: int):
        if not results or results[0].boxes is None:
            return None

        boxes = results[0].boxes
        return select_target(
            boxes_xyxy=boxes.xyxy.detach().cpu().tolist(),
            confidences=boxes.conf.detach().cpu().tolist(),
            class_ids=[int(value) for value in boxes.cls.detach().cpu().tolist()],
            class_names=results[0].names,
            target_class_name=str(self.get_parameter("target_class_name").value),
            confidence_threshold=float(self.get_parameter("confidence_threshold").value),
            image_width=image_width,
        )

    def _on_control_timer(self) -> None:
        now = self.get_clock().now()
        timeout = float(self.get_parameter("sensor_timeout").value)

        if self.latest_image_time is None or (now - self.latest_image_time).nanoseconds / 1e9 > timeout:
            self._publish_stop("image_timeout")
            return

        if self.latest_scan is None or self.latest_scan_time is None:
            self._publish_stop("scan_timeout")
            return

        if (now - self.latest_scan_time).nanoseconds / 1e9 > timeout:
            self._publish_stop("scan_timeout")
            return

        front_distance = front_distance_from_scan(
            ranges=self.latest_scan.ranges,
            angle_min=self.latest_scan.angle_min,
            angle_increment=self.latest_scan.angle_increment,
            range_min=self.latest_scan.range_min,
            range_max=self.latest_scan.range_max,
            front_angle_rad=radians(float(self.get_parameter("front_angle_deg").value)),
        )

        config = FollowConfig(
            max_linear_speed=float(self.get_parameter("max_linear_speed").value),
            max_angular_speed=float(self.get_parameter("max_angular_speed").value),
            angular_gain=float(self.get_parameter("angular_gain").value),
            desired_distance=float(self.get_parameter("desired_distance").value),
            stop_distance=float(self.get_parameter("stop_distance").value),
            center_deadband=float(self.get_parameter("center_deadband").value),
        )
        command = compute_follow_command(self.latest_target, front_distance, config)

        msg = Twist()
        msg.linear.x = command.linear_x
        msg.angular.z = command.angular_z
        self.cmd_pub.publish(msg)

    def _publish_stop(self, reason: str) -> None:
        self.cmd_pub.publish(Twist())
        self.get_logger().debug(f"publishing stop: {reason}")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = BlueberryFollowerNode()
    try:
        rclpy.spin(node)
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()
```

- [ ] **Step 2: Run syntax check**

Run:

```bash
python -m py_compile blueberry_follower/blueberry_follower/follower_node.py
```

Expected on a machine without ROS2: this may fail with `ModuleNotFoundError: No module named 'rclpy'`. If so, run this lighter check instead:

```bash
python -m compileall blueberry_follower/blueberry_follower
```

Expected: `control.py` and `detector.py` compile; `follower_node.py` requires ROS2 runtime imports.

- [ ] **Step 3: Commit node**

Run:

```bash
git add blueberry_follower/blueberry_follower/follower_node.py
git commit -m "feat: add ROS2 blueberry follower node"
```

## Task 5: Launch, Config, Weights Notes, And README

**Files:**
- Create: `blueberry_follower/config/follower.yaml`
- Create: `blueberry_follower/launch/blueberry_follower.launch.py`
- Create: `blueberry_follower/weights/README.md`
- Create: `blueberry_follower/README.md`

- [ ] **Step 1: Create default config**

Create `blueberry_follower/config/follower.yaml` with:

```yaml
blueberry_follower_node:
  ros__parameters:
    image_topic: /camera/image_raw
    scan_topic: /scan
    cmd_vel_topic: /cmd_vel
    model_path: weights/best.pt
    target_class_name: blueberry_ripe
    confidence_threshold: 0.45
    desired_distance: 0.8
    stop_distance: 0.45
    front_angle_deg: 30.0
    sensor_timeout: 1.0
    max_linear_speed: 0.18
    max_angular_speed: 0.6
    angular_gain: 1.2
    center_deadband: 0.08
    inference_imgsz: 1280
    device: cpu
    control_rate_hz: 10.0
```

- [ ] **Step 2: Create launch file**

Create `blueberry_follower/launch/blueberry_follower.launch.py` with:

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("blueberry_follower")
    default_model = PathJoinSubstitution([package_share, "weights", "best.pt"])

    launch_arguments = [
        DeclareLaunchArgument("image_topic", default_value="/camera/image_raw"),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("model_path", default_value=default_model),
        DeclareLaunchArgument("device", default_value="cpu"),
        DeclareLaunchArgument("confidence_threshold", default_value="0.45"),
        DeclareLaunchArgument("desired_distance", default_value="0.8"),
        DeclareLaunchArgument("stop_distance", default_value="0.45"),
        DeclareLaunchArgument("max_linear_speed", default_value="0.18"),
        DeclareLaunchArgument("max_angular_speed", default_value="0.6"),
    ]

    node = Node(
        package="blueberry_follower",
        executable="blueberry_follower_node",
        name="blueberry_follower_node",
        output="screen",
        parameters=[
            {
                "image_topic": LaunchConfiguration("image_topic"),
                "scan_topic": LaunchConfiguration("scan_topic"),
                "cmd_vel_topic": LaunchConfiguration("cmd_vel_topic"),
                "model_path": LaunchConfiguration("model_path"),
                "device": LaunchConfiguration("device"),
                "confidence_threshold": LaunchConfiguration("confidence_threshold"),
                "desired_distance": LaunchConfiguration("desired_distance"),
                "stop_distance": LaunchConfiguration("stop_distance"),
                "max_linear_speed": LaunchConfiguration("max_linear_speed"),
                "max_angular_speed": LaunchConfiguration("max_angular_speed"),
            }
        ],
    )

    return LaunchDescription([*launch_arguments, node])
```

- [ ] **Step 3: Create weights instructions**

Create `blueberry_follower/weights/README.md` with:

```markdown
# Model Weights

Place the trained YOLOv8 model here as:

```text
best.pt
```

Recommended source:

```text
/root/autodl-tmp/blueberry_train/runs/blueberry_yolov8s_1280_cloud_noamp/weights/best.pt
```

If you store the model somewhere else on the robot, pass it at launch:

```bash
ros2 launch blueberry_follower blueberry_follower.launch.py model_path:=/absolute/path/to/best.pt
```
```

- [ ] **Step 4: Create README**

Create `blueberry_follower/README.md` with:

```markdown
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
```

- [ ] **Step 5: Commit docs and launch/config**

Run:

```bash
git add blueberry_follower/config/follower.yaml blueberry_follower/launch/blueberry_follower.launch.py blueberry_follower/weights/README.md blueberry_follower/README.md
git commit -m "docs: add follower launch and usage guide"
```

## Task 6: Verification And Handoff

**Files:**
- Modify only if verification reveals a concrete mismatch: package files from earlier tasks.

- [ ] **Step 1: Run unit tests**

Run:

```bash
python -m pytest tests -q
```

Expected: all pure Python tests pass.

- [ ] **Step 2: Check package files are present**

Run:

```bash
python - <<'PY'
from pathlib import Path

required = [
    "blueberry_follower/package.xml",
    "blueberry_follower/setup.py",
    "blueberry_follower/setup.cfg",
    "blueberry_follower/resource/blueberry_follower",
    "blueberry_follower/blueberry_follower/follower_node.py",
    "blueberry_follower/config/follower.yaml",
    "blueberry_follower/launch/blueberry_follower.launch.py",
    "blueberry_follower/weights/README.md",
]

missing = [path for path in required if not Path(path).exists()]
if missing:
    raise SystemExit(f"missing files: {missing}")
print("all required package files exist")
PY
```

Expected: `all required package files exist`.

- [ ] **Step 3: Verify Git does not stage training artifacts**

Run:

```bash
git status -sb
```

Expected: package files are tracked or committed; `blueberry_yolov8_training/` and `blueberry_cloud_train.zip` are ignored or untracked and not staged.

- [ ] **Step 4: Commit final verification fixes**

If Step 1 or Step 2 required small corrections, run:

```bash
git add blueberry_follower tests .gitignore
git commit -m "chore: verify blueberry follower package"
```

Expected: commit succeeds only when there are actual verification fixes.

- [ ] **Step 5: ROS2 VM verification commands**

In Ubuntu/ROS2 after cloning:

```bash
cd ~/ros2_ws/src
git clone <repo-url>
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select blueberry_follower
source install/setup.bash
ros2 launch blueberry_follower blueberry_follower.launch.py max_linear_speed:=0.05
```

Expected: node starts. If `weights/best.pt` is missing, launch fails with a model path error; copy the trained `best.pt` into `blueberry_follower/weights/best.pt` or pass `model_path:=/absolute/path/to/best.pt`.
