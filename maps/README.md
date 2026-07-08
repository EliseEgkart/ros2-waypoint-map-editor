# Map Assets

This directory contains ROS occupancy-grid map assets.

- `example_map.yaml`: ROS map metadata.
- `example_map.pgm`: Occupancy image referenced by the YAML.

Keep each map YAML next to its referenced image file so relative `image:` paths
work both from source and after package installation.
