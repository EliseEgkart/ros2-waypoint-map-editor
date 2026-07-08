from PIL import Image

from ros2_waypoint_map_editor.core.geometry import MapMetadata
from ros2_waypoint_map_editor.core.map_edit import (
    FREE_PIXEL,
    OCCUPIED_PIXEL,
    UNKNOWN_PIXEL,
    paint_disc,
)
from ros2_waypoint_map_editor.core.map_io import (
    OccupancyMap,
    is_installed_package_resource,
    save_occupancy_image,
    save_occupancy_map_as,
)


def test_paint_disc_changes_only_pixels_inside_radius():
    image = Image.new("L", (5, 5), FREE_PIXEL)

    changed = paint_disc(image, (2.0, 2.0), 1, OCCUPIED_PIXEL)

    assert changed == 5
    assert image.getpixel((2, 2)) == OCCUPIED_PIXEL
    assert image.getpixel((2, 1)) == OCCUPIED_PIXEL
    assert image.getpixel((1, 2)) == OCCUPIED_PIXEL
    assert image.getpixel((0, 0)) == FREE_PIXEL


def test_save_occupancy_image_writes_backup(tmp_path):
    image_path = tmp_path / "map.pgm"
    Image.new("L", (2, 2), FREE_PIXEL).save(image_path)
    edited = Image.new("L", (2, 2), UNKNOWN_PIXEL)
    map_info = OccupancyMap(
        yaml_path=tmp_path / "map.yaml",
        image_path=image_path,
        metadata=MapMetadata(2, 2, 0.05, (0.0, 0.0, 0.0)),
        image=edited,
    )

    backup_path = save_occupancy_image(map_info)

    assert backup_path is not None
    assert backup_path.exists()
    assert Image.open(image_path).convert("L").getpixel((0, 0)) == UNKNOWN_PIXEL


def test_save_occupancy_image_inverts_negated_display_image(tmp_path):
    image_path = tmp_path / "map.pgm"
    Image.new("L", (1, 1), FREE_PIXEL).save(image_path)
    map_info = OccupancyMap(
        yaml_path=tmp_path / "map.yaml",
        image_path=image_path,
        metadata=MapMetadata(1, 1, 0.05, (0.0, 0.0, 0.0)),
        image=Image.new("L", (1, 1), OCCUPIED_PIXEL),
        negate=True,
    )

    save_occupancy_image(map_info, backup=False)

    assert Image.open(image_path).convert("L").getpixel((0, 0)) == 255


def test_save_occupancy_map_as_writes_yaml_and_image_copy(tmp_path):
    source_dir = tmp_path / "source"
    target_dir = tmp_path / "editable"
    source_dir.mkdir()
    yaml_path = source_dir / "map.yaml"
    image_path = source_dir / "map.pgm"
    yaml_path.write_text(
        "image: map.pgm\n"
        "resolution: 0.05\n"
        "origin: [0.0, 0.0, 0.0]\n"
        "negate: 0\n",
        encoding="utf-8",
    )
    Image.new("L", (2, 2), FREE_PIXEL).save(image_path)
    map_info = OccupancyMap(
        yaml_path=yaml_path,
        image_path=image_path,
        metadata=MapMetadata(2, 2, 0.05, (0.0, 0.0, 0.0)),
        image=Image.new("L", (2, 2), OCCUPIED_PIXEL),
    )

    copied_yaml, copied_image = save_occupancy_map_as(map_info, target_dir)

    assert copied_yaml == target_dir / "map.yaml"
    assert copied_image == target_dir / "map.pgm"
    assert "image: map.pgm" in copied_yaml.read_text(encoding="utf-8")
    assert Image.open(copied_image).convert("L").getpixel((0, 0)) == OCCUPIED_PIXEL
    assert Image.open(image_path).convert("L").getpixel((0, 0)) == FREE_PIXEL


def test_is_installed_package_resource_detects_package_share_paths():
    assert is_installed_package_resource(
        "/tmp/ws/install/ros2_waypoint_map_editor/share/"
        "ros2_waypoint_map_editor/maps/example_map.pgm"
    )
    assert not is_installed_package_resource(
        "/tmp/ws/src/ros2-waypoint-map-editor/"
        "ros2_waypoint_map_editor/maps/example_map.pgm"
    )
