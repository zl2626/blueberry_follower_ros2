from math import inf, radians

from blueberry_follower.control import (
    FollowConfig,
    TargetObservation,
    compute_follow_command,
    front_distance_from_scan,
)


def test_front_distance_uses_center_window_and_ignores_invalid_ranges():
    ranges = [1.8, 0.05, inf, 0.9, 2.0]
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
