"""YAML and occupancy-map loading utilities."""

from __future__ import annotations

import copy
import shutil
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Optional, Tuple

import yaml
from PIL import Image, ImageOps

from ros2_waypoint_map_editor.core.geometry import MapMetadata


@dataclass
class OccupancyMap:
    """Loaded ROS map YAML metadata and image data."""

    yaml_path: Path
    image_path: Path
    metadata: MapMetadata
    image: Image.Image
    negate: bool = False


def load_yaml(path: Path) -> dict:
    """Load a YAML mapping from disk."""

    with path.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path} must contain a YAML mapping.")
    return data


def load_optional_yaml(path: Optional[Path], default: dict) -> dict:
    """Load YAML if it exists, otherwise return a deep copy of default."""

    if path is None or not path.exists():
        return copy.deepcopy(default)
    return load_yaml(path)


def load_occupancy_map(map_yaml_path: Path) -> OccupancyMap:
    """Load a ROS map YAML and its referenced occupancy image."""

    data = load_yaml(map_yaml_path)
    image_name = data.get("image")
    if not image_name:
        raise ValueError(f"{map_yaml_path} does not define an image field.")

    image_path = Path(str(image_name))
    if not image_path.is_absolute():
        image_path = map_yaml_path.parent / image_path
    if not image_path.exists():
        raise FileNotFoundError(f"Map image not found: {image_path}")

    origin = _origin_tuple(data.get("origin", [0.0, 0.0, 0.0]))
    negate = bool(int(data.get("negate", 0)))
    image = Image.open(image_path).convert("L")
    if negate:
        image = ImageOps.invert(image)

    return OccupancyMap(
        yaml_path=map_yaml_path,
        image_path=image_path,
        metadata=MapMetadata(
            width=image.width,
            height=image.height,
            resolution=float(data["resolution"]),
            origin=origin,
        ),
        image=image,
        negate=negate,
    )


def save_occupancy_image(map_info: OccupancyMap,
                         backup: bool = True) -> Optional[Path]:
    """Save an edited occupancy image back to its referenced image path."""

    backup_path = _save_occupancy_image_to_path(
        map_info.image,
        map_info.image_path,
        negate=map_info.negate,
        backup=backup,
    )
    return backup_path


def save_occupancy_map_as(
        map_info: OccupancyMap, target_dir: Path,
        backup: bool = True) -> Tuple[Path, Path]:
    """Save the current map YAML and edited image into a writable directory."""

    target_dir.mkdir(parents=True, exist_ok=True)
    target_yaml_path = target_dir / map_info.yaml_path.name
    target_image_path = target_dir / map_info.image_path.name
    yaml_data = load_yaml(map_info.yaml_path)
    yaml_data["image"] = target_image_path.name

    _save_occupancy_image_to_path(
        map_info.image,
        target_image_path,
        negate=map_info.negate,
        backup=backup,
    )
    write_yaml(target_yaml_path, yaml_data, backup=backup)
    return target_yaml_path, target_image_path


def is_installed_package_resource(
        path: Path, package_name: str = "ros2_waypoint_map_editor") -> bool:
    """Return true when a path points inside an installed package share tree."""

    normalized = Path(path).expanduser().resolve().as_posix()
    install_fragment = f"/install/{package_name}/share/{package_name}/"
    share_fragment = f"/share/{package_name}/"
    return install_fragment in normalized or (
        share_fragment in normalized and "/src/" not in normalized
    )


def write_yaml(path: Path, data: dict, backup: bool = True) -> Optional[Path]:
    """Write YAML to disk, optionally creating a timestamped backup first."""

    path.parent.mkdir(parents=True, exist_ok=True)
    backup_path = None
    if backup and path.exists():
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        backup_path = path.with_suffix(path.suffix + f".bak-{stamp}")
        shutil.copy2(path, backup_path)

    with path.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(
            data,
            stream,
            allow_unicode=True,
            default_flow_style=False,
            sort_keys=False,
        )
    return backup_path


def _save_occupancy_image_to_path(
        image: Image.Image, image_path: Path, negate: bool,
        backup: bool) -> Optional[Path]:
    image_path.parent.mkdir(parents=True, exist_ok=True)
    backup_path = None
    if backup and image_path.exists():
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        backup_path = image_path.with_suffix(image_path.suffix + f".bak-{stamp}")
        shutil.copy2(image_path, backup_path)

    output = ImageOps.invert(image) if negate else image
    output.save(image_path)
    return backup_path


def _origin_tuple(raw_origin: object) -> Tuple[float, float, float]:
    if not isinstance(raw_origin, (list, tuple)):
        raise ValueError("Map origin must be a list of [x, y, yaw].")
    values = list(raw_origin[:3])
    values.extend([0.0] * (3 - len(values)))
    return float(values[0]), float(values[1]), float(values[2])
