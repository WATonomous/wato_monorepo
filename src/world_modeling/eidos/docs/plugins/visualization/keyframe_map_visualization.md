# KeyframeMapVisualization

**Class:** `eidos::KeyframeMapVisualization`
**XML:** `visualization_plugins.xml`

Publishes a point cloud map: each stored keyframe cloud, transformed from the body frame to the map frame with the keyframe's optimized pose. `"accumulate"` mode draws the whole map, with every Nth keyframe (`accumulate.skip_factor`). `"windowed"` mode draws only the keyframes within `windowed.radius` of the latest keyframe.

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `topic` | string | `"slam/visualization/map"` | Published PointCloud2 topic. |
| `pointcloud_from` | string | `"liso_factor/cloud"` | MapManager data key of the clouds to render (`pcl::PointCloud<PointType>::Ptr`), e.g. `scan2d_factor/cloud`. |
| `voxel_leaf_size` | double | `0.4` | Voxel size (m) for downsampling each keyframe cloud; `0` disables it. |
| `publish_rate` | double | `1.0` | Maximum publish rate (Hz); `0` publishes on every render. Renders run at 1 Hz, so higher values have no effect. |
| `mode` | string | `"accumulate"` | Visualization mode: `"accumulate"` or `"windowed"`. |
| `accumulate.skip_factor` | int | `5` | In accumulate mode, include every Nth keyframe to reduce density. |
| `windowed.radius` | double | `50.0` | In windowed mode, spatial radius (meters) around the latest keyframe. |

## Notes

- Nothing is published while nobody subscribes. The map is published again only when it changed or a subscriber joined.
- Each keyframe's downsampled cloud is cached and transformed again only when its pose moves by more than 1 mm or 0.1 mrad, so corrections by GPS and loop closures show up.
- Downsampling is per keyframe: points of overlapping keyframes are not merged.
- Windowed mode needs the newest keyframe in the optimized graph, so it shows nothing in localization.
- When the store is cleared or replaced (map load, new session), the cache is dropped and, if nothing is left to show, an empty cloud is published.

## Mapping vs localization

Loaded in both modes. In **mapping** it draws the growing map with the optimized keyframe poses from ISAM2. In **localization** the factor plugins have `add_factors: false`, so the graph gets no new keyframes and ISAM2 does not run. The plugin then draws the prior map with its stored keyframe poses, from activation on.
