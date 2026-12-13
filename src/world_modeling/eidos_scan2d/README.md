# eidos_scan2d

`eidos::Scan2DFactor`, a factor plugin for [Eidos](../eidos/README.md) that runs SLAM directly on `sensor_msgs/LaserScan`. Use it for robots whose only range sensor is a flat 2D lidar, such as the F1TENTH car.

How it works, its limits and all parameters: [docs/scan2d_factor.md](docs/scan2d_factor.md). A complete config is `world_modeling_bringup/config/eidos_slam_f1tenth_scan2d.yaml`.

Eidos finds the plugin by its name, `eidos::Scan2DFactor`, as soon as this package is built. Eidos does not need this package.

## Licence

**This package is under the GNU Lesser General Public License, version 3 or later** ([COPYING.LESSER](COPYING.LESSER), [COPYING](COPYING)). The rest of Eidos, and this repository where nothing else is stated, is under the Apache License 2.0.

The reason is its origin. The scan matcher and the scan graph follow Karto's `Mapper.cpp` (Copyright 2010 SRI International, LGPL version 3 or later), as shipped in [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox). `findValidPoints()` is a port of Karto's function.

- Eidos loads the plugin at run time as a separate shared library and contains none of this code.
- Keep code that comes from Karto or slam_toolbox in this package. Do not copy it into `eidos`.
