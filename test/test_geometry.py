import math

import pytest

from ros2_waypoint_map_editor.core.geometry import (
    MapMetadata,
    MapTransform,
    Pose2D,
    normalize_degrees,
    pose_from_dict,
    pose_to_dict,
)


def test_map_transform_round_trips_with_origin_yaw():
    transform = MapTransform(
        MapMetadata(
            width=100,
            height=80,
            resolution=0.05,
            origin=(-2.0, 1.5, math.radians(15.0)),
        )
    )

    pixel = transform.map_to_pixel(1.2, 2.4)
    actual = transform.pixel_to_map(*pixel)

    assert actual == pytest.approx((1.2, 2.4))


def test_pose_serialization_preserves_planar_yaw():
    pose = Pose2D(1.23456789, -2.0, math.radians(90.0))

    actual = pose_from_dict(pose_to_dict(pose))

    assert actual.x == pytest.approx(1.234568)
    assert actual.y == pytest.approx(-2.0)
    assert actual.yaw == pytest.approx(math.radians(90.0), abs=1e-6)


def test_normalize_degrees_uses_positive_180_boundary():
    assert normalize_degrees(540.0) == 180.0
    assert normalize_degrees(-180.0) == 180.0

