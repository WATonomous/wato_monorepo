# Factor plugins

**Base class:** `eidos::FactorPlugin` (`include/eidos/plugins/base_factor_plugin.hpp`)

Factor plugins turn sensor data into GTSAM factors for the SLAM graph. Each plugin owns its subscriptions, publishers and internal state. EidosNode does not pass raw data between plugins.

## Pure virtual methods

```cpp
virtual void onInitialize() = 0;
virtual void activate() = 0;
virtual void deactivate() = 0;
```

## Virtual methods (override as needed)

```cpp
virtual StampedFactorResult produceFactor(gtsam::Key key, double timestamp);
virtual StampedFactorResult latchFactor(const LatchContext& ctx);  // default: latchFactor(ctx.key, ctx.timestamp)
virtual StampedFactorResult latchFactor(gtsam::Key key, double timestamp);
virtual bool isReady() const;  // default: true
virtual void onTrackingBegin(const TrackingStart& start);  // default: onTrackingBegin(start.pose)
virtual void onTrackingBegin(const gtsam::Pose3& pose);
virtual void onOptimizationComplete(const gtsam::Values& values, bool graph_corrected);
```

[PLUGINS.md](../../../PLUGINS.md#factorplugin-api) says when each hook is called, lists the further optional hooks (`checkConfiguration`, `createsStates`, `trackingLost`, `flush`, `readyForLatch`, `notReadyReason`, `onCleanup`), and gives the rules for parameters, callbacks and callback groups.

## Lifecycle

1. **`initialize()`**. The framework calls it on every configure, because each configure creates the plugins again. It sets `node_`, `tf_`, `callback_group_`, `map_manager_`, `estimator_pose_` and `state_`, then calls `onInitialize()`.
2. **`onInitialize()`**. Declare parameters with `eidos::declareParameterOnce()`, create subscriptions and publishers, and register data formats with MapManager.
3. **`produceFactor(key, timestamp)`**, every SLAM tick. Set `result.timestamp` to create a new state. Only one plugin, such as LISO, may do so, and its `createsStates()` must return true. Factors without a timestamp go between existing states, such as a loop closure. Return an empty result when there is no data.
4. **`latchFactor(ctx)`**, after a new state is created. Latching plugins, such as GPS and odometry, attach factors to states that other plugins created.

## StampedFactorResult

The return type for both `produceFactor()` and `latchFactor()`:

| Field | Type | Description |
|---|---|---|
| `timestamp` | `std::optional<double>` | If set, EidosNode creates a new ISAM2 state at this timestamp. If nullopt, factors are latched onto an existing state. |
| `factors` | `vector<NonlinearFactor::shared_ptr>` | GTSAM factors to add to the graph. |
| `values` | `gtsam::Values` | Initial values for any new variables introduced. |
| `loop_closure` | `bool` | When `true`, the optimizer runs extra iterations for loop closure convergence. |
| `correction` | `bool` | When `true` (and `loop_closure` is `false`), extra correction iterations run (e.g. GPS). |
| `loose_link_variance` | `double` | Set when the new state was placed at a guess: translation variance (m^2) of its link to the state before. Latching plugins get it in `LatchContext`. Default 0. |

## Pose outputs

Only plugins that estimate a pose, such as LISO, set these. The rules for writing them are in [PLUGINS.md](../../../PLUGINS.md#pose-outputs).

```cpp
// Protected (called by plugin from sensor callbacks):
void setMapPose(const gtsam::Pose3& pose, double stamp);  // a measurement and its sensor time
void clearMapPose();                                      // at a session start
void setOdomPose(const gtsam::Pose3& pose);

// Public (read from any thread):
std::optional<gtsam::Pose3> getMapPose() const;
std::optional<gtsam::Pose3> getOdomPose() const;
```

## Registering a new factor plugin

1. Create a class that inherits `eidos::FactorPlugin`.
2. Add the class to `factor_plugins.xml`:

   ```xml
   <library path="eidos_plugins">
     <class type="your_ns::YourPlugin" base_class_type="eidos::FactorPlugin">
       <description>Your plugin description</description>
     </class>
   </library>
   ```

3. Add `PLUGINLIB_EXPORT_CLASS(your_ns::YourPlugin, eidos::FactorPlugin)` at the bottom of the `.cpp`.
4. List the plugin name in your config YAML under `factor_plugins`.

## Registering data formats for persistence

To save plugin data in `.map` files, register its formats in `onInitialize()`:

```cpp
map_manager_->registerKeyframeFormat("my_plugin/cloud", "pcl_pcd_binary");
map_manager_->registerGlobalFormat("my_plugin/calibration", "raw_double5");
```

Then store data per keyframe with `map_manager_->store(key, "my_plugin/cloud", cloud_ptr)`. The format list is in [DEVELOPING.md](../../../DEVELOPING.md#adding-a-new-format).

## Built-in factor plugins

The plugin table is in [PLUGINS.md](../../../PLUGINS.md#plugin-documentation).
