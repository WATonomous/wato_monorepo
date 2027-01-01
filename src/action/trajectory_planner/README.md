# WATO Trajectory Planner

The `trajectory_planner` package refines a geometric path into a velocity-profiled trajectory. It checks for obstacles along the path using a vehicle footprint and smoothly decelerates when a collision is imminent.

## Overview

The node subscribes to a path (from `local_planning`) and a costmap (from `world_modeling`). It interpolates the path at a fixed resolution, sweeps the vehicle footprint at each point, and finds the distance to the first lethal obstacle. Velocity at each point is then limited by kinematics-based braking: `v = sqrt(2 * max_tangential_accel * braking_distance)`, ensuring the vehicle can always stop in time given its current speed and max deceleration.

The lane speed limit from `/world_modeling/lanelet/lane_context` further caps velocity when available.

## Elastic band (`eb_enabled`)

With `eb_enabled: true` the planner bends the lattice path around obstacles before profiling speed, following Quinlan & Khatib (1993), *Elastic Bands: Connecting Path Planning and Control*:

- The band is a point every `eb_spacing` m along the lattice path. Points only move sideways, along the path normal.
- Each costmap, `eb_iterations` steps apply three forces: repulsion from lethal cells once the footprint's clearance (three circles covering it) drops below `eb_influence_distance`; contraction, which smooths the swerve; and an anchor back to the lattice path.
- The car's own point is pinned to the car, points behind it keep where the car drove, and the band is kept between costmaps in the map frame, so a swerve carries on as the car approaches an obstacle.
- The sideways offset is capped at `eb_max_lateral_offset` (tapering down from the car's own offset if the car is beyond it). If the swerving part of the band still overlaps an obstacle while the car is near the lattice path, that cycle plans on the plain lattice path and brakes in its lane, and the band must then stay clear for `eb_reentry_updates` costmaps before it is used again; once the car is already swerved, it brakes along the band instead. Obstacles the band does not swerve around (a queue across the lane) are handled by the normal stop logic along the band.
- With the band on, non-lethal cost caps speed at `limit × (1 − cost/100)` instead of multiplying it point after point. With the band off, behaviour is unchanged.

Off by default; enabled in `action_sim.yaml` only. The trajectory markers draw the band's points.

## Usage

```bash
ros2 launch trajectory_planner trajectory_planner.launch.yaml
```

Topic remappings:
- `input_path` → `/action/local_planning/path`
- `costmap` → `/world_modeling/costmap`
- `trajectory` → `/action/trajectory_planning/trajectory`
- `lane_context` → `/world_modeling/lanelet/lane_context`

## Visualization

Publishes `visualization_msgs/MarkerArray` on `~trajectory_markers`. Each point is rendered as a purple sphere whose diameter scales with target speed (larger = faster).

## Configuration

Parameters are defined in `config/trajectory_planner_params.yaml`.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `stop_distance` | 2.0 m | Distance to obstacle where vehicle must be fully stopped. |
| `max_speed` | 20.0 m/s | Maximum speed when no lanelet limit is available. |
| `max_tangential_accel` | 1.0 m/s^2 | Comfort braking deceleration for normal obstacle avoidance. |
| `max_emergency_accel` | 5.0 m/s^2 | Emergency braking deceleration when comfort braking is insufficient. |
| `max_lateral_accel` | 0.5 m/s^2 | Maximum lateral acceleration to slow down in curves. |
| `interpolation_resolution` | 0.1 m | Point spacing along path for collision checking. |
| `footprint_frame` | `base_link` | Frame in which the footprint is defined. |
| `footprint_x_min` | -0.5 m | Rear extent of vehicle. |
| `footprint_x_max` | 3.5 m | Front extent of vehicle (front bumper). |
| `footprint_y_min` | -1.2 m | Right extent of vehicle. |
| `footprint_y_max` | 1.2 m | Left extent of vehicle. |
| `eb_enabled` | false | Bend the lattice path around obstacles with the elastic band. |
| `eb_spacing` | 0.5 m | Distance between band points. |
| `eb_iterations` | 15 | Force iterations per costmap. |
| `eb_influence_distance` | 0.5 m | Footprint clearance below which obstacles push the band. |
| `eb_k_contraction` | 4.0 | Smooths the swerve; higher gives rounder corners and faster passing. |
| `eb_k_repulsion` | 2.0 | Push away from obstacles. |
| `eb_k_anchor` | 0.1 | Pull back onto the lattice path once past an obstacle. |
| `eb_step_gain` | 0.05 | Metres moved per unit force; keep `eb_step_gain * (eb_k_repulsion + eb_k_anchor + 4 * eb_k_contraction / eb_spacing) < 2`. |
| `eb_max_step` | 0.1 m | Cap on the sideways move per iteration. |
| `eb_max_lateral_offset` | 1.0 m | Cap on the distance from the lattice path. |
| `eb_cap_taper` | 0.2 m/m | How fast that cap shrinks ahead of a car that is already beyond it. |
| `eb_warm_start_reach` | 0.5 m | How far past the cap the previous band is still reused; anything farther belongs to another lane. |
| `eb_swerve_threshold` | 0.5 m | Only points farther than this from the lattice path can block the band, and a blocked car within it brakes in its lane. Too low drops the band at a car stopped across the lane. Below the car's tracking error, or not below `eb_max_lateral_offset`, a blocked car brakes along the band instead, out of its lane. |
| `eb_usable_hysteresis` | 0.15 m | How far the footprint circles may overlap an obstacle while the band is in use, so marginal passes don't flicker. The exact footprint check still stops the car. |
| `eb_reentry_updates` | 10 | Clear costmaps in a row before a blocked band is used again (10 is 1/3 s at 30 Hz). |

### Tuning Guide

1. **Car stops too early/late**: Adjust `stop_distance` or the `footprint_x_max` to match actual front bumper position.
2. **Car is too jerky**: Decrease `max_tangential_accel` for gentler braking.
3. **Car clips obstacles on the sides**: Increase `footprint_y_min`/`footprint_y_max` to widen the safety corridor.
4. **High CPU usage**: Increase `interpolation_resolution` (e.g. 0.2 m), but avoid missing narrow obstacles.
5. **Band swerves too sharply or passes slowly**: Increase `eb_k_contraction`, keeping the `eb_step_gain` bound above.
6. **Band passes obstacles too closely**: Increase `eb_influence_distance`.

## Troubleshooting

- **No trajectory output**: Verify `input_path` and `costmap` topics are publishing and remapped correctly.
- **"TrajectoryCore: Empty path"**: The upstream local planner is not producing a path.
- **Collisions not detected**: Confirm the costmap contains lethal cells (cost > 100) and that TF transforms between the path frame and costmap frame are available.
