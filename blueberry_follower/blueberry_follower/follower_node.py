from __future__ import annotations

from math import radians
from pathlib import Path
from typing import Any

import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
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

        image_topic = str(self.get_parameter("image_topic").value)
        scan_topic = str(self.get_parameter("scan_topic").value)
        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)

        self.bridge = CvBridge()
        self.model = YOLO(self._resolve_model_path(str(self.get_parameter("model_path").value)))
        self.latest_scan: LaserScan | None = None
        self.latest_scan_time = None
        self.latest_target = None
        self.latest_image_time = None

        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.create_subscription(Image, image_topic, self._on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data)

        control_period = 1.0 / self._float_param("control_rate_hz")
        self.create_timer(control_period, self._on_control_timer)

        self.get_logger().info(
            f"blueberry follower started: image={image_topic}, scan={scan_topic}, cmd_vel={cmd_vel_topic}"
        )

    def _resolve_model_path(self, model_path: str) -> str:
        path = Path(model_path).expanduser()
        if path.is_absolute():
            return str(path)

        try:
            package_share = Path(get_package_share_directory("blueberry_follower"))
            candidate = package_share / model_path
            if candidate.exists():
                return str(candidate)
        except PackageNotFoundError:
            pass

        return str(Path.cwd() / model_path)

    def _float_param(self, name: str) -> float:
        return float(self.get_parameter(name).value)

    def _int_param(self, name: str) -> int:
        return int(self.get_parameter(name).value)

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
                imgsz=self._int_param("inference_imgsz"),
                device=str(self.get_parameter("device").value),
                verbose=False,
            )
        except Exception as exc:
            self.get_logger().warning(f"YOLO inference failed: {exc}")
            self.latest_target = None
            return

        self.latest_image_time = self.get_clock().now()
        self.latest_target = self._target_from_results(results, image.shape[1])

    def _target_from_results(self, results: list[Any], image_width: int):
        if not results or results[0].boxes is None:
            return None

        boxes = results[0].boxes
        return select_target(
            boxes_xyxy=boxes.xyxy.detach().cpu().tolist(),
            confidences=boxes.conf.detach().cpu().tolist(),
            class_ids=[int(value) for value in boxes.cls.detach().cpu().tolist()],
            class_names=results[0].names,
            target_class_name=str(self.get_parameter("target_class_name").value),
            confidence_threshold=self._float_param("confidence_threshold"),
            image_width=image_width,
        )

    def _on_control_timer(self) -> None:
        now = self.get_clock().now()
        timeout = self._float_param("sensor_timeout")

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
            front_angle_rad=radians(self._float_param("front_angle_deg")),
        )

        config = FollowConfig(
            max_linear_speed=self._float_param("max_linear_speed"),
            max_angular_speed=self._float_param("max_angular_speed"),
            angular_gain=self._float_param("angular_gain"),
            desired_distance=self._float_param("desired_distance"),
            stop_distance=self._float_param("stop_distance"),
            center_deadband=self._float_param("center_deadband"),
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
