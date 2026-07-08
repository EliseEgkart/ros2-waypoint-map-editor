import math

import pytest

from ros2_waypoint_map_editor.core.document import WaypointDocument, measure
from ros2_waypoint_map_editor.core.geometry import Pose2D


def test_create_diff_pair_sets_shared_heading_and_station_sequence():
    document = WaypointDocument()

    sub_name, goal_name = document.create_diff_pair(3, (1.0, 2.0), (2.0, 3.0))

    assert (sub_name, goal_name) == ("station_3_sub_goal", "station_3_goal")
    assert document.stations[3]["sequence"] == [sub_name, goal_name]
    assert document.pose(sub_name).yaw == pytest.approx(math.radians(45.0))
    assert document.pose(goal_name).yaw == pytest.approx(math.radians(45.0))


def test_rename_updates_sequence_station_and_rotation_references():
    document = WaypointDocument()
    document.upsert_pose("station_1_goal", Pose2D(1.0, 2.0, 0.0))
    document.set_rotation_profile("station_1_goal", "clockwise", 90.0)

    document.rename("station_1_goal", "station_2_goal")

    assert "station_1_goal" not in document.waypoints
    assert "station_2_goal" in document.waypoints
    assert "station_2_goal" in document.sequence
    assert document.rotation_profiles["station_2_goal"]["angle_deg"] == 90.0


def test_normalized_rotation_profiles_drop_stale_entries():
    document = WaypointDocument()
    document.upsert_pose("station_1_goal", Pose2D(0.0, 0.0, 0.0))
    document.rotation_profiles.update({
        "station_1_goal": {"direction": "counterclockwise", "angle_deg": 150.0},
        "missing_goal": {"direction": "clockwise", "angle_deg": 90.0},
        "station_2_goal": {"direction": "sideways", "angle_deg": 90.0},
    })

    assert document.normalized_rotation_profiles() == {
        "rotation_profiles": {
            "station_1_goal": {
                "direction": "counterclockwise",
                "angle_deg": 150.0,
            }
        }
    }


def test_measure_reports_distance_components_and_heading():
    actual = measure((1.0, 1.0), (4.0, 5.0))

    assert actual.dx == pytest.approx(3.0)
    assert actual.dy == pytest.approx(4.0)
    assert actual.distance == pytest.approx(5.0)
    assert actual.yaw_degrees == pytest.approx(53.1301023542)

