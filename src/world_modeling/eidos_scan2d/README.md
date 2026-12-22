# eidos_scan2d

`eidos::Scan2DFactor`, a factor plugin for [Eidos](../eidos/README.md) that runs SLAM directly on `sensor_msgs/LaserScan`. Use it for robots whose only range sensor is a flat 2D lidar, such as the F1TENTH car.

How it works, its limits and all parameters: [docs/scan2d_factor.md](docs/scan2d_factor.md). A complete config is `world_modeling_bringup/config/eidos_slam_f1tenth_scan2d.yaml`.

Eidos finds the plugin by its name, `eidos::Scan2DFactor`, as soon as this package is built. Eidos does not need this package.

## Licence

Apache License 2.0, like the rest of Eidos.

The scan matcher and the scan graph (`scan_matcher_2d.cpp`, `scan_graph_2d.cpp`) are a clean-room implementation. One group wrote a behaviour spec of slam_toolbox's mapping front end; a second group, which never saw slam_toolbox, Karto or an earlier version of this package, wrote the code from that spec. The spec's odd behaviours and what the code does with each are in [docs/cleanroom_quirks.md](docs/cleanroom_quirks.md). The parameters keep slam_toolbox's names and defaults.
