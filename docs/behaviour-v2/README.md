# EVE behaviour v2 implementation record

The full objective is in [goal-objective.md](goal-objective.md). The branch
`stephen/behaviour-tree-v2` contains the mission core, optional operator client,
route transactions, movement-specific intersection rules and enforced motion constraints.
Reproduction commands, acceptance evidence and deployment limits are recorded below.

## Baseline and diagnosis

The branch `stephen/behaviour-tree-v2` starts at upstream main
`dde956ef72df09edb20e5476af9ad3f3f58fd158`. See [baseline.md](evidence/baseline.md).

[baseline-replay.log](evidence/baseline-replay.log) records a C++ fixture compiled against
production headers extracted from that exact commit. It reproduces:

- A stop on approach 102 with line 602 cannot be resolved using upstream ego lanelet 101.
- Assigning both ref lines of a shared relation to approach 102 selects unrelated line 601 at x=-30.
- Conflicting observations in group 214 return the first green observation despite the ego signal being red.
- An old green source observation is returned without any age check.
- An adjacent-lane association jump reports an active control passed with no geometric progress.

These reproduce code defects in small fixtures. They do not establish the cause of the specific
field failures. No field bag has been available. A CARLA 0.10.0 CPU headless server now runs locally;
the source-boundary replay and a full signal-driving run through the same operator UI pass.
The mapped-stop/priority-actor run also passes.

[Issue 588](https://github.com/WATonomous/wato_monorepo/issues/588) reports odometry spikes
resetting stop dwell. The new standstill helper uses advancing source timestamps and rejects
invalid measurements, stale samples, gaps and actual motion excursions. It now supplies mapped-stop dwell in the synchronous intersection core.
The remaining overtake dwell leaf also uses advancing source measurements. Signal handling follows the route/stop-line ownership
described in the [Autoware traffic light module reference](https://autowarefoundation.github.io/autoware_universe/latest/planning/behavior_velocity_planner/autoware_behavior_velocity_traffic_light_module/).

## Mission and operator implementation

`BehaviourCore` is plain C++ and owns its phase. Typed events produce effects for an adapter
to execute. It starts in reconciliation hold, requires fresh standstill and hold feedback,
and waits for cleanup before exposing Standby. It includes exact-candidate confirmation,
work invalidation, controlled Stop, terminal Reset, route loss, reroute handoff and commit uncertainty.

The new world model route transaction methods and ROS services compute an immutable candidate
without activating it, then commit the exact cached lanelet path after validating the candidate,
current approach, map revision and active route revision. Session, epoch and request fences reject
obsolete work. Commit retries are idempotent. Restart retires a known prior session while preserving
its active route until cleanup. The ROS cleanup service additionally requires fresh execution hold feedback.

The existing `BehaviourNode` owns the core and ROS clients. A BT work leaf coordinates effects,
and the root reads the core phase and hold state. Route writes and arrival resets have been removed
from XML. The node installs committed route context only after an exact-candidate acknowledgment.
The legacy `SetRoute` service reports `use_behaviour_mission_command` instead of mutating the route.
The existing `/goal_point` input now prepares a preview, which requires confirmation before navigation.

`/behaviour/state` is a typed, transient-local authoritative snapshot. `/behaviour/events` records
material changes and command rejections. `/behaviour/command` validates session, epoch, displayed
candidate and snapshot age. Stop remains available with stale UI state. Command acceptance and
completion are separate fields.

The separate Python Qt client displays the mission, preview/committed paths, ego and goal markers,
commands, decision evidence and event history. Both world modeling launch files expose
`operator_ui:=false` by default. See the [operator client instructions](../../src/world_modeling/behaviour_ui/README.md)
for local commands and the laptop/Zenoh connection procedure. Closing or restarting the client
does not publish a stop or alter mission authority.

Execution identity travels through `ExecuteBehaviour`, the existing lattice planner's tagged
`AuthorizedPath`, the trajectory planner, and both pure pursuit and MPC consumers. Old session,
epoch and route revision data cannot restore motion after Stop. A fresh path is required after a
hold release. Consumers enforce both source age and a steady-clock watchdog; a repeated source
stamp cannot stay fresh through receipt or sequence changes. Actuator hold feedback is paired
with fresh odometry before the core accepts standstill. The MPC vendor environment hook now
exports its library path as well as its CMake path, including when an installed vendor is reused,
so its normal executable can load the solver. [The reuse check](evidence/mpc-vendor-reuse.log) verifies this path.

The signal evidence boundary now validates 3D distance to the complete mapped head primitive,
rejects ambiguous matches and resolves TF at each detection's source timestamp and frame.
`signal_match_max_distance_m` defaults to 3 m and `signal_match_ambiguity_margin_m` to 0.75 m;
these tolerances matched the live CARLA-derived head geometry in the driving run. An accepted new detection with a failed association
clears the previous matched way and group. `SignalAssociation` preserves the source header,
TF, mapped position, nearest distance and competing way for replay.

The world-object publisher and snapshot service share conversion code. They preserve detection
source timestamps and map poses, and the array header preserves the inbound observation-feed
time even for an empty scene. No input feed has stamp zero; timer republishing cannot freshen it.
Vehicle context queries use the transformed map pose. Pedestrians now receive local map lanelet
association, which the previous enricher skipped. Late/duplicate detections cannot replace a newer
colour, and malformed/future source times cannot persist as fresh evidence.

The existing traffic-light BT gate uses a typed reducer instead of its first-object lookup.
It distinguishes missing observations, missing/unreliable colour, stale source time, invalid
association, contradictory colours, red, yellow and permissive green. It examines all applicable
observations and ignores a fresh outer header on an old detection. The unchecked right turn
release branch has been removed. The reducer accepts an explicit governing-way set for the
movement resolver; the synchronous core passes the selected governing relation's refers set.

Stop-line geometry now resolves against the selected approach, including a future lanelet.
A shared relation's serialized ref lines receive lanelet IDs only when they geometrically
cross that approach. The BT passes the latched approach ID to the resolver, which rejects
missing, ambiguous, degenerate, longitudinal, nonfinite and vertically unrelated geometry.
It uses the path/line crossing as the target, clears an obsolete pose on failure, and no
longer substitutes the end of the current lanelet. Eight geometry/BT-leaf cases and a loaded
shared-stop OSM fixture cover these paths.

`IntersectionCore` is now the synchronous owner of the approach context, rule state and
motion target. The active root no longer ticks the legacy intersection/wall XML. It resolves
ordered route connectivity and the front position against the intended approach, validates a
unique line, and preserves that physical context across association jitter and compatible route
handoffs. A source-time pose jump, disconnected route, missing geometry or ambiguous primary
control holds with its own reason. It clears a context only after a permitted physical crossing
of the finite stop line and positive rear-clearance progress beyond the mapped exit. A loop can
arm a later occurrence of the same control. An unverified handoff during crossing requires Stop
and Reset; it cannot silently substitute another movement.

Signals require fresh, validated governing-head evidence and fresh occupancy. Stops require a
fresh applied hold near the mapped line, advancing standstill samples and right of way checks.
The dwell anchor tolerates small pose jitter while resetting on actual movement or invalid data.
Priority vehicles are recorded, and pedestrians and crossing occupants remain explicit blockers.
Yield requires mapped priority lanes and a fresh clear crossing. Missing occupancy is distinct
from a fresh empty scene. A signal becoming nonpermissive after verified entry leaves forward
obstacle checks active and does not install the old line behind EVE.

A value-type `MotionConstraint` travels with execution authority. Changing its active state or
physical target increments `constraint_generation`; planners and both consumers require the
same generation as the current authority. The existing trajectory planner caps the path before
the mapped line using the same front extent, then propagates braking limits backward. If the
line lies beyond the current local horizon, the local path remains bounded to stop at its end.
An expected crossing missing from the path, stale pose anchor, failed TF, missing costmap or
missing authorized path publishes an invalid zero-speed trajectory and a typed planning reason.
Consumer failures produce zero speed and explicit feedback. Mission Stop overrides every
intersection intent. No asynchronous wall create/clear reply owns this constraint.

The lattice planner uses fresh route geometry for its local seed and restricts ordinary paths
to the ordered committed continuation. It retains route portions still underneath the vehicle;
front progress across a lanelet boundary cannot remove the base's path seed. Explicit lane
changes and verified overtake detours remain eligible. Other traffic participants no longer
inherit the ego route preference during association or serialization. A loaded-map regression
reproduced the wrong assignment before this change.

The operator snapshot now contains the actual decision, dwell, blockers, constraint generation,
planner/consumer reasons and application feedback. Per-head evidence records detection ID,
source stamp/frame, full source-to-map TF, mapped position, accepted way/group, competing
candidates, association status and colour. An ambiguous governing candidate cannot be hidden
by a second green head. Material evidence changes enter the event stream; timestamps alone do
not generate events.

Repeated MPC solves exposed a borrowed-vector lifetime bug when a stop profile changed matrix
sparsity. Bounds and gradients now outlive the solver, update failures invalidate its workspace,
and failed solutions have initialized zero outputs. The stop-profile iteration budget and a
small constrained-stop deadband allow stable applied hold. Tests reuse one solver across
changing speed profiles and horizon structure; standalone solves did not expose this defect.

## Moving and CARLA verification

The moving injected-observation fixture uses the real world model, behaviour node, lattice and
trajectory planners, each controller, and the same Qt client with a small bicycle vehicle model.
It passes for both controllers with signal and stop-sign maps. It checks the upstream selected
line, physical stop, freshly stamped old-generation replays, unknown/conflicting/missing/stale
signals, failed/wrong TF, stop dwell, priority traffic, pedestrians, safe release, entry/exit and
operator Stop. It is separate from CARLA and is labelled as injected evidence.

The CARLA driving fixture derives a controlled Lanelet2 ROI from actual Town10HD_Opt waypoints,
widths, stop waypoints and light boxes. It uses the existing bbox, localization and Ackermann
bridges, one synchronous tick owner and shared simulation clock. The successful signal run
stopped the physical front before line 602 at route distance 38 m, displayed governing
red group 214 with cross traffic green, released on fresh green, and cleared after verified exit.
Changing the signal back to red after entry did not relatch it. Operator Stop reached actual
standstill. The fixture uses an empty costmap and no traffic manager; this does not validate
field perception, the unavailable field map, or general map conversion.

That run also located and fixed three existing bridge faults: steering used the wrong lateral
axis, odometry published world velocity instead of child-frame velocity, and repeated direct
brakes could be skipped by CARLA's sticky client cache after Ackermann driving. Holds now use
the existing brake path through an unconditional batch command. The source behavior is visible
in CARLA 0.10.0's [vehicle client](https://github.com/carla-simulator/carla/blob/0.10.0/LibCarla/source/carla/client/Vehicle.cpp)
and [Ackermann controller](https://github.com/carla-simulator/carla/blob/0.10.0/Unreal/CarlaUnreal/Plugins/Carla/Source/Carla/Vehicle/AckermannController.cpp).
The before trace recorded throttle and forward motion despite a zero-speed hold; replay now
verifies the physical stop as well as the upstream command.

## Current checkpoint verification

[The integrated check](evidence/intersection/runtime-check.log) builds the existing stack and
reports `867 tests, 0 errors, 0 failures, 0 skipped` plus `62 passed` Python tests.
The supplemental [bridge run](evidence/intersection/bridge-pytest.log) reports `63 passed`
after adding an explicit reverse-command compatibility check. Catch2 JUnit
counts include assertions. It runs both stationary operator scenarios and all four moving
signal/stop controller combinations. The separate [yield replay](evidence/intersection/yield-replays.log)
passes with both controllers. The default runner now includes those yield cases too.
Per-run results and operator images are in [intersection evidence](evidence/intersection).

The mapped-stop and signal CARLA driving runs pass with actual vehicle motion and the same Qt
client. [Signal](evidence/intersection/carla-signal) and [mapped stop](evidence/intersection/carla-stop)
artifacts include results, continuous command/vehicle traces, complete typed decisions, the
converted ROI and screenshots. The priority screenshot shows 1.0 s completed stop dwell, the
physical priority actor's tracking ID, and the consumer's applied constraint. Verbose per-head TF
details are available in a separate collapsible panel.

## Earlier checkpoint verification

The Jazzy container compiled the mission, operator UI, world model, lattice and trajectory planners,
pure pursuit, MPC, their message packages and existing vendor packages. The targeted colcon run
passed with `406 tests, 0 errors, 0 failures, 0 skipped` (Catch2 JUnit counts include assertions).
It includes 28 mission/standstill cases, seven execution-gate cases, six route transaction cases,
and existing world model, map projector, trajectory and controller checks.

The subsequent [signal-evidence-check.log](evidence/signal-evidence-check.log) records
`518 tests, 0 errors, 0 failures, 0 skipped`, including ten new world-model evidence cases
and six signal-reducer cases. These cover adjacent/ambiguous heads, full 3D geometry,
source-time versus latest TF, a wrong/out-of-range TF, failed TF clearing an old match,
missing/malformed/future source times, colour conflicts in either order, replublished old
green, missing colour, transformed vehicle/pedestrian context, and actual publisher/service
source-stamp preservation. The same check reruns both controller/UI fixtures and the archived
baseline diagnosis. The additional source hooks are recorded in
[signal-evidence-pre-commit.log](evidence/signal-evidence-pre-commit.log).

The stationary ROS/Qt fixture runs the real world model, behaviour node/BT, lattice planner,
trajectory planner and each existing controller. It drives the UI buttons and verifies:

- A replaced by B, old A confirmation rejected, and correct preview cancellation.
- Exact-candidate commit and tagged motion output through the existing stack.
- A reported route loss starts rerouting and a replacement commits at a safe handoff.
- UI closure and reconnection preserve the authoritative mission and route revision.
- Stale UI state disables ordinary controls; the backend independently rejects a stale request.
- Stop and explicit Reset complete with fresh synthetic odometry and controller hold feedback.
- Old commands and trajectories remain rejected after Stop even when their stamps are refreshed.
- Stop racing Confirm remains terminal and held.
- Cleanup waiting on an unavailable service expires held; service recovery cannot run that old
  request, and only an explicit Reset permits a fresh cleanup. The
  [before-fix replay](evidence/cleanup-before.log) reproduced the stale side effect.
- The BT arrival branch requests hold and waits for fresh standstill before GoalReached; route state
  remains available until explicit terminal Reset.

The ego is stationary in this fixture; no actuator or CARLA bridge is attached. The empty costmap
and virtual wall service stubs do not exercise intersections. The fixture uses a start pose at
x=3 m because this sparse test map's first zero-speed trajectory sample can otherwise remain
ahead of the ego; that existing sparse-path behavior is separate from mission authority.
Late-reply and acknowledgment-loss races have core/transaction unit coverage and now also run
through a real ROS service proxy; see the final verification below.

The next [stop-line-and-source-check.log](evidence/stop-line-and-source-check.log) records
`544 tests, 0 errors, 0 failures, 0 skipped` plus `31 passed` perception tests. It adds the
selected-approach geometry/BT checks, loaded shared-stop relation and CARLA bbox source tests.
Both existing controller/operator replays pass with these changes. See
[stop-line-and-source-pre-commit.log](evidence/stop-line-and-source-pre-commit.log) for its hooks.

The repository pre-commit hooks also pass for all changed source and documentation files;
see [runtime-pre-commit.log](evidence/runtime-pre-commit.log). The host needed an `xmllint` binary and an XML
catalog pointing the existing schema URL to the [upstream ROS schemas](https://github.com/ros-infrastructure/rep/tree/master/xsd)
because the download.ros.org endpoint failed validation/download in this environment.
No package manifest schema declarations were changed to bypass validation.

[runtime-check.log](evidence/runtime-check.log) records the integrated build, tests and baseline replay.
[operator-replays.log](evidence/operator-replays.log) records the final stationary runs with a source-stamp-preserving
route feed relay for repeatable fault injection. Preview and reconnected UI screenshots are in
[evidence/operator](evidence/operator). The earlier [check.log](evidence/check.log) records the foundation checkpoint.
Build and repeat these checks from the repository root:

```sh
docker build -t eve-behaviour-v2-check docs/behaviour-v2/reproduction
docker run --rm -v "$PWD:/repo:ro" eve-behaviour-v2-check
```

The container needs network access for ROS dependencies and the repository's pinned BT vendor
checkout. Build/test output stays inside the container. The script also reruns the baseline
fixture against archived headers from the recorded commit.

## Live CARLA source replay

The repository's `carla-0.10.0-cp312-cp312-linux_x86_64.whl` connects to the pinned
`carlasim/carla:0.10.0` server running `-nullrhi`. Town10HD_Opt reports 15 traffic-light
actors. The [probe](reproduction/carla_probe.py) owns a temporary stationary vehicle,
sets one governing actor red and the other actors green, then runs the existing
`BBoxPublisherNode`. It records actor IDs, road/lane/stop geometry, all light boxes,
tracking-ID correspondence, per-detection source header and colour hypotheses. It destroys
only its own vehicle and restores signal states on exit.

The live replay exposed a source defect: the original publisher stamps its array but leaves
individual detection headers at zero/empty. [bbox-before.json](evidence/carla/bbox-before.json)
records 43 such signal detections, and [bbox-before.log](evidence/carla/bbox-before.log)
records the expected assertion failure using the archived production module. The corrected
publisher stamps each detection, looks up TF at that source time and does not publish a
new observation for a repeated simulator frame. [bbox-after.json](evidence/carla/bbox-after.json)
and [bbox-after.log](evidence/carla/bbox-after.log) record 43 red/green detections with
source times and `map` frames. Three new perception cases verify those source contracts,
including a paused CARLA frame while ROS time advances.

This is a source-boundary diagnosis with wall-clock observations from an asynchronously
running simulator. It does not claim that the autonomy stack selected the right actor,
applied a stop constraint or displayed the live intersection decision in the operator UI.
The full driving fixture described above now exercises that unified context/constraint path.

After building the check image above, keep its workspace and CARLA alive for this probe:

```sh
docker run -d --name eve-v2-check -v "$PWD:/repo:ro" --entrypoint sleep eve-behaviour-v2-check infinity
docker exec eve-v2-check bash /repo/docs/behaviour-v2/reproduction/check.sh
docker run -d --name eve-v2-carla --network container:eve-v2-check --shm-size=2g \
  carlasim/carla:0.10.0 bash CarlaUnreal.sh -nullrhi -nosound -unattended -stdout
docker exec eve-v2-check bash /repo/docs/behaviour-v2/reproduction/carla-probe.sh
```

The probe waits up to 240 seconds for the CARLA RPC server. Inspect its record with
`docker exec eve-v2-check cat /tmp/eve-carla-probe.json`.
For the before-fix replay, extract the original module and pass its path (the probe is
expected to exit with a missing-header assertion after writing its record):

```sh
docker exec eve-v2-check bash -c 'git -c safe.directory=/repo -C /repo show dde956ef72df09edb20e5476af9ad3f3f58fd158:src/simulation/carla_ros_bridge/carla_perception/carla_perception/bbox_publisher_node.py > /tmp/eve-bbox-baseline.py'
docker exec eve-v2-check bash /repo/docs/behaviour-v2/reproduction/carla-probe.sh \
  --bbox-module /tmp/eve-bbox-baseline.py --output /tmp/eve-carla-bbox-before.json
```

When finished, `docker rm -f eve-v2-carla eve-v2-check` removes only these named containers.

## Reproduce the moving and CARLA cases

The default check script now includes all six moving controller/rule combinations after the
unit suite and stationary UI scenarios. Use the container commands above. Build parallelism is
bounded to two workers/compilers so it can coexist with the CPU CARLA server.

For the live driving fixture, after the workspace check has completed:

```sh
docker run -d --name eve-v2-carla --network container:eve-v2-check --shm-size=2g \
  --memory=6g --memory-swap=7g carlasim/carla:0.10.0 \
  bash CarlaUnreal.sh -nullrhi -nosound -unattended -stdout
docker exec eve-v2-check bash /repo/docs/behaviour-v2/reproduction/carla-probe.sh
docker exec eve-v2-check bash /repo/docs/behaviour-v2/reproduction/carla-demo.sh \
  --output /tmp/eve-carla-signal
docker exec eve-v2-check bash /repo/docs/behaviour-v2/reproduction/carla-demo.sh \
  --stop-sign --output /tmp/eve-carla-stop
```

If the named server already exists, inspect it and reuse it. A readiness timeout alone is not
proof it stopped. The probe waits for the server; the driving fixture expects it to be ready
and asserts client/server 0.10.0 and Town10HD_Opt. It owns its actors, signal changes and tick
settings and restores them on exit. No other synchronous tick owner should run simultaneously.
The run writes `results.json`, `motion.jsonl`, the generated map, process logs and Qt screenshots
under its output directory. `held-decision.json` preserves the complete association/TF chain.
`--controller mpc` selects the existing MPC consumer for an additional CARLA run.

## Final verification and handoff

The final runner includes both existing controllers, source-frame transforms, the controller-only
rig, lane changes and overtakes, in addition to the mission and intersection checks above.
[The acceptance audit](acceptance.md) maps the requested cases to their executable checks and artifacts.
Final build/test and source-hook logs are in [final evidence](evidence/final).
The final compiled run reports `4149 tests, 0 errors, 0 failures, 0 skipped` (including
Catch2 assertions), and the separate Python suite reports `63 passed`. The final CARLA
signal front stops at 37.615 m before the 38 m line; the mapped-stop run completes fresh
dwell and remains held for the physical priority actor at front distance 37.566 m.

The stationary operator replay now withholds actual `PrepareRoute` replies: A is computed,
B becomes visible, and releasing A cannot replace B. It also applies a real commit while withholding
its acknowledgment. The backend reaches `COMMIT_UNCERTAIN` and verified held Stop; releasing that
old acknowledgment cannot resume navigation. Backend restart reconciles a new session and hold
before Standby. World-model restart holds motion, and Stop followed by explicit Reset restores
operation. The runner also retains the prior UI reconnect, stale UI, reroute, arrival and Stop-race cases.

The controller-only rig uses private authority and matching consumer feedback. It starts held,
rejects old identities after Stop/Reset, re-arms after odometry loss, and requires another explicit
Start after recovery. Its replay uses a translated and rotated `odom` frame and the actual shared
launch/lifecycle manager. The production authority topic remains owned by the mission backend. Because authority and trajectory
have separate DDS writers, the rig tags work with the previous published heartbeat: a trajectory
arriving ahead of its authority cannot continually starve the consumer after Reset. The final
rig rebuild/unit log and both controller replays cover that correction.

The overtake regression found that the intent guard omitted the existing pull-out and merge-back
names. It also found that nominal-route proximity and route-biased lane association could erase a
legal detour. Fresh, explicit BT intent now preserves only the authorized mapped detour corridor;
ordinary off-route poses still trigger route loss. The existing lattice planner reuses the trajectory
core's footprint collision check when ranking its existing alternatives. A clear shorter pull-out
can therefore beat a smooth path through the obstacle. No new planner or process was introduced.
The overtake fixture uses a 5 m following gap so its existing pull-out horizons have room to clear
the parked car. If every generated path is blocked, the downstream trajectory stop remains enforced;
this change does not promise a manoeuvre in an arbitrarily tight gap.

Source-frame trajectories are normalized through map at their source time in both consumers.
The trajectory planner evaluates paths against the costmap's own time/frame and retains the original
path geometry in its output. The MPC replay also covers solver recovery after an infeasible workspace.

The remote Zenoh laptop procedure is documented but has not been exercised against an actual
operator laptop here. No field bag was available, so the code/fixture diagnoses remain explicitly
separate from the reported field failures. CARLA uses the documented controlled ROI map, an empty
costmap and no traffic manager; it is not a field validation or a general map converter.
