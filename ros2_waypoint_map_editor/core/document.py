"""Editable waypoint and rotation-profile document model."""

from __future__ import annotations

import copy
import math
import re
from dataclasses import dataclass
from typing import Dict, Iterable, List, Mapping, Optional, Tuple

from ros2_waypoint_map_editor.core.geometry import (
    Pose2D,
    normalize_degrees,
    pose_from_dict,
    pose_to_dict,
)


STATION_WAYPOINT_RE = re.compile(r"^station_(\d+)_(sub_)?goal$")
DEFAULT_ROTATION_DATA = {"rotation_profiles": {}}


@dataclass(frozen=True)
class Measurement:
    """Distance and heading between two map points."""

    start: Tuple[float, float]
    end: Tuple[float, float]
    dx: float
    dy: float
    distance: float
    yaw_degrees: float


def station_key_sort(value: object) -> tuple:
    """Sort station keys numerically when possible."""

    try:
        return 0, int(value)
    except (TypeError, ValueError):
        return 1, str(value)


def sanitized_waypoint_name(value: str, fallback: str = "waypoint") -> str:
    """Return a waypoint-safe identifier."""

    name = re.sub(r"[^A-Za-z0-9_]+", "_", value.strip()).strip("_")
    return name or fallback


def measure(start: Tuple[float, float], end: Tuple[float, float]) -> Measurement:
    """Calculate a map-space measurement."""

    dx = end[0] - start[0]
    dy = end[1] - start[1]
    return Measurement(
        start=start,
        end=end,
        dx=dx,
        dy=dy,
        distance=math.hypot(dx, dy),
        yaw_degrees=normalize_degrees(math.degrees(math.atan2(dy, dx))),
    )


class WaypointDocument:
    """In-memory editor model for waypoint YAML and rotation profiles."""

    def __init__(self, data: Optional[dict] = None,
                 rotation_data: Optional[dict] = None):
        self.data = copy.deepcopy(data or {})
        self.rotation_data = copy.deepcopy(rotation_data or DEFAULT_ROTATION_DATA)
        self._ensure_shape()

    @property
    def frame_id(self) -> str:
        return str(self.data.get("frame_id", "map"))

    @frame_id.setter
    def frame_id(self, value: str) -> None:
        self.data["frame_id"] = value.strip() or "map"

    @property
    def waypoints(self) -> Dict[str, dict]:
        return self.data.setdefault("waypoints", {})

    @property
    def sequence(self) -> List[str]:
        return self.data.setdefault("sequence", [])

    @property
    def stations(self) -> Dict[object, dict]:
        return self.data.setdefault("stations", {})

    @property
    def rotation_profiles(self) -> Dict[str, dict]:
        return self.rotation_data.setdefault("rotation_profiles", {})

    def clone(self) -> "WaypointDocument":
        """Return a deep copy for undo/redo snapshots."""

        return WaypointDocument(self.data, self.rotation_data)

    def pose(self, name: str) -> Pose2D:
        """Return a waypoint pose."""

        return pose_from_dict(self.waypoints[name])

    def upsert_pose(self, name: str, pose: Pose2D, add_to_sequence: bool = True) -> None:
        """Create or update a waypoint pose."""

        self.waypoints[name] = pose_to_dict(pose)
        if add_to_sequence and name not in self.sequence:
            self.sequence.append(name)
        self.ensure_station_membership(name)

    def next_custom_name(self, requested: str) -> str:
        """Return a unique custom waypoint name based on requested text."""

        base = sanitized_waypoint_name(requested)
        name = base
        index = 1
        while name in self.waypoints:
            name = f"{base}_{index}"
            index += 1
        return name

    def rename(self, old_name: str, new_name: str) -> None:
        """Rename a waypoint and update every known reference."""

        if old_name not in self.waypoints:
            raise KeyError(old_name)
        if not new_name:
            raise ValueError("Waypoint name is required.")
        if new_name != old_name and new_name in self.waypoints:
            raise ValueError(f"Waypoint already exists: {new_name}")
        if new_name == old_name:
            return

        self.waypoints[new_name] = self.waypoints.pop(old_name)
        if old_name in self.rotation_profiles:
            self.rotation_profiles[new_name] = self.rotation_profiles.pop(old_name)
        self._replace_references(self.sequence, old_name, new_name)
        for station in self.stations.values():
            if isinstance(station, dict):
                self._replace_references(
                    station.setdefault("sequence", []), old_name, new_name
                )
        self.ensure_station_membership(new_name)

    def delete(self, name: str) -> None:
        """Delete a waypoint and all references to it."""

        self.waypoints.pop(name, None)
        self.rotation_profiles.pop(name, None)
        self.data["sequence"] = [item for item in self.sequence if item != name]
        for station in self.stations.values():
            if isinstance(station, dict):
                station["sequence"] = [
                    item for item in station.get("sequence", []) if item != name
                ]

    def ordered_names(self) -> List[str]:
        """Return display order: global sequence, station sequences, extras."""

        names: List[str] = []
        for name in self.sequence:
            if name in self.waypoints and name not in names:
                names.append(name)
        for key in sorted(self.stations.keys(), key=station_key_sort):
            station = self.stations.get(key) or {}
            if not isinstance(station, Mapping):
                continue
            for name in station.get("sequence", []) or []:
                if name in self.waypoints and name not in names:
                    names.append(name)
        for name in self.waypoints:
            if name not in names:
                names.append(name)
        return names

    def ensure_station_membership(
            self, waypoint_name: str, post_process: Optional[bool] = None) -> None:
        """Ensure station_N_goal/sub_goal waypoints are linked to stations."""

        match = STATION_WAYPOINT_RE.match(waypoint_name)
        if not match:
            return

        station_id = int(match.group(1))
        station = self._station(station_id)
        if station is None:
            station = {
                "name": f"station_{station_id}",
                "sequence": [],
                "post_process": True if post_process is None else bool(post_process),
            }
            self.stations[station_id] = station

        station["name"] = station.get("name") or f"station_{station_id}"
        if post_process is not None:
            station["post_process"] = bool(post_process)
        else:
            station["post_process"] = bool(station.get("post_process", True))

        sequence = station.setdefault("sequence", [])
        if waypoint_name not in sequence:
            if match.group(2):
                goal_name = f"station_{station_id}_goal"
                if goal_name in sequence:
                    sequence.insert(sequence.index(goal_name), waypoint_name)
                else:
                    sequence.append(waypoint_name)
            else:
                sequence.append(waypoint_name)

        sub_name = f"station_{station_id}_sub_goal"
        goal_name = f"station_{station_id}_goal"
        ordered = [name for name in (sub_name, goal_name) if name in sequence]
        ordered.extend(name for name in sequence if name not in ordered)
        station["sequence"] = ordered

        for name in ordered:
            if name in self.waypoints and name not in self.sequence:
                self.sequence.append(name)

    def create_station_pair(
            self, station_id: int, sub_pose: Pose2D, goal_pose: Pose2D,
            post_process: bool = True) -> Tuple[str, str]:
        """Create or update a station sub-goal and goal pair."""

        sub_name = f"station_{station_id}_sub_goal"
        goal_name = f"station_{station_id}_goal"
        self.upsert_pose(sub_name, sub_pose)
        self.upsert_pose(goal_name, goal_pose)
        self.ensure_station_membership(sub_name, post_process=post_process)
        self.ensure_station_membership(goal_name, post_process=post_process)
        return sub_name, goal_name

    def create_diff_pair(
            self, station_id: int, start: Tuple[float, float],
            end: Tuple[float, float], post_process: bool = True) -> Tuple[str, str]:
        """Create a station pair from a dragged start/end segment."""

        diff = measure(start, end)
        if diff.distance < 0.03:
            raise ValueError("Diff pair distance is too short.")
        yaw = math.atan2(diff.dy, diff.dx)
        return self.create_station_pair(
            station_id,
            Pose2D(start[0], start[1], yaw),
            Pose2D(end[0], end[1], yaw),
            post_process=post_process,
        )

    def create_competition_set(
            self, center_pose: Pose2D, count: int = 20,
            post_process: bool = True) -> int:
        """Ensure station_1..N sub-goal/goal pairs exist."""

        created = 0
        ordered_names: List[str] = []
        for station_id in range(1, count + 1):
            for suffix in ("sub_goal", "goal"):
                name = f"station_{station_id}_{suffix}"
                ordered_names.append(name)
                if name not in self.waypoints:
                    self.waypoints[name] = pose_to_dict(center_pose)
                    created += 1
                self.ensure_station_membership(name, post_process=post_process)
        extras = [
            name for name in self.sequence
            if name in self.waypoints and name not in ordered_names
        ]
        self.data["sequence"] = ordered_names + extras
        return created

    def set_rotation_profile(self, name: str, direction: str,
                             angle_degrees: float) -> None:
        """Set a validated rotation profile for a station goal."""

        if not is_rotation_goal(name):
            raise ValueError("Rotation profiles apply to station_N_goal only.")
        direction = direction.lower()
        if direction not in ("clockwise", "counterclockwise"):
            raise ValueError("Direction must be clockwise or counterclockwise.")
        if angle_degrees <= 0.0:
            raise ValueError("Rotation angle must be greater than zero.")
        self.rotation_profiles[name] = {
            "direction": direction,
            "angle_deg": round(angle_degrees, 3),
        }

    def clear_rotation_profile(self, name: str) -> None:
        """Remove a rotation profile."""

        self.rotation_profiles.pop(name, None)

    def normalized_waypoints(self) -> dict:
        """Return normalized waypoint YAML output."""

        for name in list(self.waypoints.keys()):
            self.ensure_station_membership(name)

        ordered_waypoints = {
            name: self.waypoints[name]
            for name in self.ordered_names()
            if name in self.waypoints
        }
        stations = {}
        for key in sorted(self.stations.keys(), key=station_key_sort):
            station = self.stations[key]
            if not isinstance(station, dict):
                continue
            station_copy = dict(station)
            station_copy["sequence"] = self._unique_existing(
                station.get("sequence", [])
            )
            stations[key] = station_copy

        return {
            "waypoints": ordered_waypoints,
            "sequence": self._unique_existing(self.sequence),
            "frame_id": self.frame_id,
            "stations": stations,
        }

    def normalized_rotation_profiles(self) -> dict:
        """Return rotation profile YAML with invalid/stale entries removed."""

        profiles = {}
        for name, profile in self.rotation_profiles.items():
            if not is_rotation_goal(name) or name not in self.waypoints:
                continue
            direction = str(profile.get("direction", "")).lower()
            if direction not in ("clockwise", "counterclockwise"):
                continue
            try:
                angle_degrees = float(profile.get("angle_deg", 0.0))
            except (TypeError, ValueError):
                continue
            if angle_degrees <= 0.0:
                continue
            profiles[name] = {
                "direction": direction,
                "angle_deg": round(angle_degrees, 3),
            }
        return {"rotation_profiles": profiles}

    def _ensure_shape(self) -> None:
        self.data.setdefault("waypoints", {})
        self.data.setdefault("sequence", [])
        self.data.setdefault("stations", {})
        self.data.setdefault("frame_id", "map")
        self.rotation_data.setdefault("rotation_profiles", {})

    def _station(self, station_id: int) -> Optional[dict]:
        station = self.stations.get(station_id)
        if station is None:
            station = self.stations.get(str(station_id))
        return station if isinstance(station, dict) else None

    def _unique_existing(self, names: Iterable[str]) -> List[str]:
        result: List[str] = []
        for name in names:
            if name in self.waypoints and name not in result:
                result.append(name)
        return result

    @staticmethod
    def _replace_references(items: List[str], old_name: str, new_name: str) -> None:
        for index, item in enumerate(list(items)):
            if item == old_name:
                items[index] = new_name


def is_rotation_goal(name: Optional[str]) -> bool:
    """Return true when a waypoint name is station_N_goal."""

    if not name:
        return False
    match = STATION_WAYPOINT_RE.match(name)
    return bool(match and not match.group(2))

