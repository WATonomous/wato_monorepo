# FactorGraphVisualization

**Class:** `eidos::FactorGraphVisualization`
**XML:** `visualization_plugins.xml`

Publishes the factor graph as a `MarkerArray` for RViz or Foxglove:

- states (`x` keys) as spheres, colored by the plugin that created them,
- states with a GPS factor as larger magenta spheres,
- one line per connected pair of states, colored by the plugin that connected them,
- optional text labels (owner initial + state index).

Nothing is published while nobody subscribes.

## Only changes are sent

States and edges are list markers, one per range of 64 state indices; an edge belongs to the range of its newer state. Each publish carries only the markers that changed since the last one, so a growing graph mostly re-sends the newest range. Moves of at most a tenth of `state_scale` per axis do not count as a change.

The whole graph is sent on the first publish after activation, when a subscriber joins, and every `full_refresh_period` seconds (for viewers that joined behind an existing subscription, such as a Foxglove bridge, or missed a message). A full message takes about 0.13 kB per state without labels.

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `topic` | string | `"slam/visualization/factor_graph"` | Published MarkerArray topic. |
| `state_scale` | double | `1.0` | Sphere diameter (m) of the states. |
| `line_width` | double | `0.5` | Line width for edge markers. |
| `publish_rate` | double | `1.0` | Maximum publish rate (Hz); `0` publishes on every render. Renders run at 1 Hz, so higher values have no effect. |
| `full_refresh_period` | double | `10.0` | Seconds between publishes of the whole graph. `0` sends the whole graph every time. |
| `mode` | string | `"full"` | `"full"` draws every state. `"windowed"` draws states within `window_radius` of the newest one, and edges with at least one end in that window. |
| `window_radius` | double | `50.0` | Radius (m) of the window. Must be > 0, otherwise `"full"` is used. |
| `show_labels` | bool | `false` | Draw a text label per state and per GPS state. Each label is a marker of its own, which slows RViz down on long runs: use it with `"windowed"`. |

## Mapping vs Localization

Only loaded in mapping mode. In localization mode, no new factors are added to the graph, so factor graph visualization is not useful and is omitted from the plugin list.
