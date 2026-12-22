# Visualization plugins

**Base class:** `eidos::VisualizationPlugin` (`include/eidos/plugins/base_visualization_plugin.hpp`)

Visualization plugins read the optimized state and never change it. Each plugin runs on its own 1 Hz wall timer and callback group, independent of the SLAM loop. It reads the optimized values from an `AtomicSlot` and publishes messages for RViz.

## Pure virtual methods

```cpp
virtual void onInitialize() = 0;
virtual void render(const gtsam::Values& optimized_values) = 0;
```

## Virtual methods

```cpp
virtual void onActivate();    // default: no-op
virtual void onDeactivate();  // default: no-op
virtual void onCleanup();     // default: no-op (all three hooks are protected)
```

## Lifecycle

1. `initialize()` sets up the plugin and calls `onInitialize()`. Plugins are created anew by every configure, so declare parameters with `eidos::declareParameterOnce()`.
2. Activation starts the 1 Hz timer, then calls `onActivate()`. A plugin's `publish_rate` can only lower its publish rate.
3. Each timer tick reads the latest optimized values from the `AtomicSlot` and calls `render()`.
4. Deactivation cancels the timer, then calls `onDeactivate()`.
5. Cleanup releases the timer, then calls `onCleanup()`. Override it only to release extra subscriptions, timers or threads.

## Registration

1. Add the class to `visualization_plugins.xml`.
2. Add `PLUGINLIB_EXPORT_CLASS(your_ns::YourPlugin, eidos::VisualizationPlugin)` at the bottom of the `.cpp`.
3. List the plugin name in your config YAML under `visualization_plugins`.

## Built-in visualization plugins

The plugin table is in [PLUGINS.md](../../../PLUGINS.md#plugin-documentation).
