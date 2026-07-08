"""Command line entry point for ros2_waypoint_map_editor."""

from __future__ import annotations

import argparse
import sys
import tkinter as tk
from pathlib import Path
from typing import Optional, Sequence

from ros2_waypoint_map_editor.ui.tk_app import WaypointMapEditorApp


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    """Parse command line arguments."""

    parser = argparse.ArgumentParser(
        description="GUI editor for ROS2 occupancy-map waypoints.",
    )
    parser.add_argument("--map", help="Path to a ROS map YAML file.")
    parser.add_argument("--waypoints", help="Path to a waypoint YAML file.")
    parser.add_argument(
        "--rotation-profiles",
        help="Optional path to a rotation-profile YAML file.",
    )
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Run the waypoint map editor."""

    args = parse_args(argv)
    try:
        root = tk.Tk()
        WaypointMapEditorApp(
            root=root,
            map_path=_optional_path(args.map),
            waypoints_path=_optional_path(args.waypoints),
            rotation_profiles_path=_optional_path(args.rotation_profiles),
        )
        root.mainloop()
    except Exception as exc:
        print(f"ros2_waypoint_map_editor: {exc}", file=sys.stderr)
        return 1
    return 0


def _optional_path(value: Optional[str]) -> Optional[Path]:
    if not value:
        return None
    return Path(value).expanduser().resolve()


if __name__ == "__main__":
    raise SystemExit(main())

