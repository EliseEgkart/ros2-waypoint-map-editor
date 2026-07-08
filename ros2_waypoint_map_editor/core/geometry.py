"""Geometry helpers for ROS occupancy-grid waypoint editing."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Tuple


@dataclass(frozen=True)
class Pose2D:
    """A planar ROS pose expressed as x, y, and yaw in radians."""

    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True)
class MapMetadata:
    """Metadata needed to transform between ROS map and image pixels."""

    width: int
    height: int
    resolution: float
    origin: Tuple[float, float, float]


def normalize_degrees(value: float) -> float:
    """Normalize degrees to the (-180, 180] interval."""

    while value > 180.0:
        value -= 360.0
    while value <= -180.0:
        value += 360.0
    return value


def quaternion_to_yaw(orientation: Mapping[str, float]) -> float:
    """Convert a ROS quaternion mapping to planar yaw in radians."""

    x = float(orientation.get("x", 0.0))
    y = float(orientation.get("y", 0.0))
    z = float(orientation.get("z", 0.0))
    w = float(orientation.get("w", 1.0))
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quaternion(yaw: float) -> dict:
    """Convert planar yaw in radians to a ROS quaternion mapping."""

    return {
        "x": 0.0,
        "y": 0.0,
        "z": round(math.sin(yaw / 2.0), 6),
        "w": round(math.cos(yaw / 2.0), 6),
    }


def pose_to_dict(pose: Pose2D) -> dict:
    """Serialize a Pose2D to the waypoint YAML pose shape."""

    return {
        "position": {
            "x": round(pose.x, 6),
            "y": round(pose.y, 6),
            "z": 0.0,
        },
        "orientation": yaw_to_quaternion(pose.yaw),
    }


def pose_from_dict(entry: Mapping[str, object]) -> Pose2D:
    """Read a Pose2D from a waypoint YAML pose mapping."""

    position = entry.get("position", {})
    orientation = entry.get("orientation", {})
    if not isinstance(position, Mapping):
        position = {}
    if not isinstance(orientation, Mapping):
        orientation = {}
    return Pose2D(
        x=float(position.get("x", 0.0)),
        y=float(position.get("y", 0.0)),
        yaw=quaternion_to_yaw(orientation),
    )


class MapTransform:
    """Bidirectional transform between ROS map coordinates and image pixels."""

    def __init__(self, metadata: MapMetadata):
        if metadata.resolution <= 0.0:
            raise ValueError("Map resolution must be positive.")
        if metadata.width <= 0 or metadata.height <= 0:
            raise ValueError("Map image dimensions must be positive.")
        self.metadata = metadata

    def map_to_pixel(self, x: float, y: float) -> Tuple[float, float]:
        """Convert ROS map coordinates to image pixel coordinates."""

        origin_x, origin_y, origin_yaw = self.metadata.origin
        dx = x - origin_x
        dy = y - origin_y
        cos_yaw = math.cos(origin_yaw)
        sin_yaw = math.sin(origin_yaw)
        local_x = cos_yaw * dx + sin_yaw * dy
        local_y = -sin_yaw * dx + cos_yaw * dy
        return (
            local_x / self.metadata.resolution,
            self.metadata.height - local_y / self.metadata.resolution,
        )

    def pixel_to_map(self, pixel_x: float, pixel_y: float) -> Tuple[float, float]:
        """Convert image pixel coordinates to ROS map coordinates."""

        local_x = pixel_x * self.metadata.resolution
        local_y = (self.metadata.height - pixel_y) * self.metadata.resolution
        origin_x, origin_y, origin_yaw = self.metadata.origin
        cos_yaw = math.cos(origin_yaw)
        sin_yaw = math.sin(origin_yaw)
        return (
            origin_x + cos_yaw * local_x - sin_yaw * local_y,
            origin_y + sin_yaw * local_x + cos_yaw * local_y,
        )

