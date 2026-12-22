# Relocalization plugins

**Base class:** `eidos::RelocalizationPlugin` (`include/eidos/plugins/base_relocalization_plugin.hpp`)

Relocalization plugins find the initial pose in a prior map while the node is RELOCALIZING. Several can be loaded. The node polls them in the listed order, and the first result wins.

## Pure virtual methods

```cpp
virtual void onInitialize() = 0;
virtual void activate() = 0;
virtual void deactivate() = 0;
virtual std::optional<RelocalizationResult> tryRelocalize(double timestamp) = 0;
```

## Virtual methods (override as needed)

```cpp
virtual std::vector<std::string> checkConfiguration(bool prior_map_loaded) const;  // default: none
virtual void onRelocalizationBegin(const std::optional<gtsam::Pose3>& last_pose);  // default: no-op
virtual void onRelocalizationEnd();                                                 // default: no-op
virtual void onCleanup();                                                           // default: no-op
virtual bool canRelocalize() const;                                                 // default: true
```

## RelocalizationResult

```cpp
struct RelocalizationResult {
  gtsam::Pose3 pose;
  double fitness_score;
  int matched_keyframe_index;
  std::optional<double> stamp;  // sensor time of the scan `pose` refers to; set it
};
```

`stamp` reaches the factor plugins as `TrackingStart::pose_stamp`, so a front end can account for the motion between that scan and the first scan it tracks. Return a result only if it is fresh or the vehicle has not moved since that scan (GPS-ICP: `handoff.max_age` 0.5 s, `handoff.max_shift` 0.5 m). Otherwise repeat on a newer scan.

`canRelocalize()` tells the node whether an attempt could run now (GPS-ICP: a usable recent fix). While tracking is lost and no plugin can relocalize, the node stays in TRACKING and the front end keeps trying to match.

## Lifecycle

1. `onInitialize()` runs in every `on_configure`, because `on_cleanup` destroys the plugins and the next configure creates them again. Declare parameters with `eidos::declareParameterOnce()`. `checkConfiguration()` runs in `on_activate`, and any problem it returns fails the activation. A prior map with no relocalization plugin fails activation under `relocalization_timeout_action: wait`.
2. `onRelocalizationBegin(last_pose)` is called each time the node enters RELOCALIZING: once per activation with a prior map (`last_pose` empty), and again when tracking stayed lost for `tracking_lost_relocalize_after` seconds (`last_pose` = the last pose the node published). Re-arm here whatever `onRelocalizationEnd()` released. Calling it right after `activate()` must do no harm.
3. `tryRelocalize()` is called at `slam_rate` while the node is RELOCALIZING, on the SLAM thread, so it must not block. An attempt that has to run long anyway, such as GICP from several seeds, polls `cancelRequested()` between stages and returns `std::nullopt` once it is true. The node sets that flag when it deactivates or shuts down, before it waits for the running tick, and clears it before the next activation.
4. The first plugin to return a non-empty result provides the initial pose.
5. If all plugins return `std::nullopt` for `relocalization_timeout` seconds, `relocalization_timeout_action` decides: `wait` (default) keeps polling and sets `relocalization_timed_out` in `slam/status` (cleared by a late lock); `identity` starts tracking at the prior map's origin, which is almost never where the vehicle is (`slam/status` `init_source = INIT_TIMEOUT_IDENTITY`). The timeout is not counted while ROS time is 0.
6. `onRelocalizationEnd()` is called on every relocalization plugin when tracking begins, however it begins: this plugin's lock, another plugin's, the timeout fallback, or no prior map at all. Stop background searches and per-scan work and free relocalization-only memory, without blocking on a worker.
7. `onCleanup()` is called once before the plugin is destroyed. Reset subscriptions and timers and join threads. The callback rules of [PLUGINS.md](../../../PLUGINS.md#factorplugin-api) apply here too.

## Registration

1. Add the class to `relocalization_plugins.xml`.
2. Add `PLUGINLIB_EXPORT_CLASS(your_ns::YourPlugin, eidos::RelocalizationPlugin)` at the bottom of the `.cpp`.
3. List the plugin name in your config YAML under `relocalization_plugins`.

## Built-in relocalization plugins

The plugin table is in [PLUGINS.md](../../../PLUGINS.md#plugin-documentation).
