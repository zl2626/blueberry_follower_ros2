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
    valid_ranges: list[float] = []

    for index, distance in enumerate(ranges):
        angle = angle_min + index * angle_increment
        if abs(angle) > front_angle_rad:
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
