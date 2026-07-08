# ROS2 Waypoint Map Editor

![alt text](<GUI.png>)

[한국어 문서](README.ko.md)

## Features

- Load ROS map YAML files and referenced occupancy images.
- Edit waypoint position and heading with canvas clicks and drags.
- Save normalized waypoint YAML with timestamped backups.
- Maintain `sequence`, `stations`, and `frame_id` fields consistently.
- Create `station_N_sub_goal` / `station_N_goal` pairs from a diff drag.
- Generate station 1-20 competition waypoint sets.
- Preview grid, measurement segments, route sequence, rotation profiles, and
  a robot footprint.
- Paint occupancy-map pixels directly as free, occupied, or unknown space, then
  save the referenced PGM with a timestamped backup.
- Filter waypoint names while keeping selection and map overlays available.
- Run field checks for missing waypoint references, incomplete station pairs,
  stale rotation profiles, map-bound violations, installed map assets, and
  unsaved edits.
- Copy the selected waypoint pose as text for field notes and logs.
- Run as a ROS2 console script:

```bash
ros2 run ros2_waypoint_map_editor waypoint_editor \
  --map /path/to/map.yaml \
  --waypoints /path/to/waypoints.yaml
```

## Included Map Assets

The package includes an occupancy-grid map example under `maps/`:

```text
maps/
  example_map.yaml
  example_map.pgm
```

The map YAML uses `image: example_map.pgm`, so the YAML and PGM should stay in
the same directory. Installed package assets are examples and should be treated
as read-only. Copy them to a writable project directory before editing:

```bash
MAP_DIR="$(ros2 pkg prefix ros2_waypoint_map_editor)/share/ros2_waypoint_map_editor/maps"
WORK_MAP_DIR="$HOME/waypoint_maps/example"
mkdir -p "$WORK_MAP_DIR"
cp "$MAP_DIR"/example_map.* "$WORK_MAP_DIR"/

ros2 run ros2_waypoint_map_editor waypoint_editor \
  --map "$WORK_MAP_DIR/example_map.yaml" \
  --waypoints "$WORK_MAP_DIR/waypoints.yaml"
```

For your own maps, keep the map YAML and image file together in a project
directory such as `maps/`, then pass the YAML path with `--map`.

## Editing PGM Maps

Map-image editing is available from the `Mode` dropdown:

- `paint free`: writes free-space pixels.
- `paint occupied`: writes occupied-space pixels.
- `paint unknown`: writes unknown-space pixels.

Set `Brush r m` to control the brush radius in meters. Use `Save Map` to write
the edited PGM referenced by the current map YAML. Use `Save Map As` when the
current map comes from an installed package share directory or when you want a
new editable copy. The editor creates a timestamped backup of the previous image
before overwriting it. `Reload Map` discards unsaved map-image edits and reloads
the map YAML and image from disk.

## Mouse Rotation Profiles

Select a `station_N_goal` waypoint, choose `set rotation` from the `Mode`
dropdown, then drag from the selected goal toward the desired final heading.
The editor records the rotation direction and angle in the rotation profile.
Manual angle/direction entry is still available in the `Rotation Profile`
panel.

## Field Checks

Use the `Validate` button in the right panel before saving or handing off a map.
It reports common deployment issues such as waypoints outside the map, missing
sequence references, incomplete `station_N_sub_goal` / `station_N_goal` pairs,
invalid rotation profiles, editing installed example maps, and unsaved changes.

## Development

From a ROS2 workspace:

```bash
colcon build --packages-select ros2_waypoint_map_editor
colcon test --packages-select ros2_waypoint_map_editor
```

The non-GUI document and geometry logic is covered by unit tests so file-format
changes can be reviewed independently from the Tkinter interface.
