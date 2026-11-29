# EVE behaviour v2 implementation record

The full objective is in [goal-objective.md](goal-objective.md). This branch is in progress;
the mission flow, operator client and execution fences are integrated. Intersection fixes and
CARLA acceptance remain; the full handoff is not complete.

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
the source-boundary replay below is complete, while autonomy/UI intersection acceptance remains.

[Issue 588](https://github.com/WATonomous/wato_monorepo/issues/588) reports odometry spikes
resetting stop dwell. The new standstill helper uses advancing source timestamps and rejects
invalid measurements, stale samples, gaps and actual motion excursions. It has not yet replaced
the existing intersection dwell leaf. Signal handling will follow the route/stop-line ownership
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
these tolerances still require validation against the CARLA/map assets. An accepted new detection with a failed association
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
replacement movement resolver; the current legacy gate conservatively passes the selected
relation's refers set.

Stop-line geometry now resolves against the selected approach, including a future lanelet.
A shared relation's serialized ref lines receive lanelet IDs only when they geometrically
cross that approach. The BT passes the latched approach ID to the resolver, which rejects
missing, ambiguous, degenerate, longitudinal, nonfinite and vertically unrelated geometry.
It uses the path/line crossing as the target, clears an obsolete pose on failure, and no
longer substitutes the end of the current lanelet. Eight geometry/BT-leaf cases and a loaded
shared-stop OSM fixture cover these paths.

The old intersection selection and wall ownership tree is still active. Its governing approach
selection, latching, entry/exit, constraint-failure and cleanup paths remain to be replaced; the typed intersection decision
has not yet been connected to the operator snapshot. These signal fixes alone do not establish
that a stop constraint was built or applied.

## Verification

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
Late-reply and acknowledgment-loss races also have core/transaction unit coverage; a delayed ROS
service proxy/replay has not yet been added for those cases.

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
Those acceptance runs still require the unified context/constraint implementation.

After building the check image above, keep its workspace and CARLA alive for this probe:

```sh
docker run -d --name eve-v2-check -v "$PWD:/repo:ro" --entrypoint sleep eve-behaviour-v2-check infinity
docker exec eve-v2-check bash /repo/docs/behaviour-v2/reproduction/check.sh
docker run -d --name eve-v2-carla --network container:eve-v2-check --shm-size=2g \
  carlasim/carla:0.10.0 bash CarlaUnreal.sh -nullrhi -nosound -unattended -stdout
docker exec eve-v2-check bash /repo/docs/behaviour-v2/reproduction/carla-probe.sh
```

The probe waits up to 60 seconds for the CARLA RPC server. Inspect its record with
`docker exec eve-v2-check cat /tmp/eve-carla-probe.json`.
For the before-fix replay, extract the original module and pass its path (the probe is
expected to exit with a missing-header assertion after writing its record):

```sh
docker exec eve-v2-check bash -c 'git -c safe.directory=/repo -C /repo show dde956ef72df09edb20e5476af9ad3f3f58fd158:src/simulation/carla_ros_bridge/carla_perception/carla_perception/bbox_publisher_node.py > /tmp/eve-bbox-baseline.py'
docker exec eve-v2-check bash /repo/docs/behaviour-v2/reproduction/carla-probe.sh \
  --bbox-module /tmp/eve-bbox-baseline.py --output /tmp/eve-carla-bbox-before.json
```

When finished, `docker rm -f eve-v2-carla eve-v2-check` removes only these named containers.

## Remaining acceptance work

| Requirement | Current evidence / remaining work |
| --- | --- |
| Record baseline and reproduce signal/stop defects | Fixture evidence captured; field cause unverified |
| Integrate core into BehaviourNode and root BT | Integrated; exact candidate, cancellation, Stop/Reset and rerouting exercised through ROS |
| Reject stale commands and trajectories at execution | Pure pursuit and MPC fixture runs reject freshly stamped old identities; watchdog and source-clock units pass |
| Optional operator process and both launch files | Qt client and headless defaults implemented; stationary UI and both launch argument sets checked |
| Correct governing movement and stop line | Future/shared stop-line lookup and geometry validation fixed/tested; governing approach selection and enforced failure hold pending |
| Fresh, unambiguous mapped signal association | Validated source-time TF/matching and reducer implemented/tested; governing movement selection and live CARLA evidence pending |
| Fresh stop dwell and right of way | Standstill helper tested; intersection integration and occupancy freshness pending |
| Jitter, verified passage and constraint cleanup | Baseline jitter failure reproduced; replacement context and constraint ownership pending |
| Stationary Submit/preview/Confirm/replace/cancel demonstration | UI screenshots and real-process fixture results captured for both controllers |
| Live CARLA evidence in the same UI | Runtime and actual bbox red/green source replay available; unified intersection decision, motion and UI run pending |
| Lane following, yield, pedestrians, lane change and reroute regression | Lane pipeline and reroute/hold exercised; yield, pedestrian and lane-change scenarios pending |
| Controller-only fake_planner launch compatibility | Its untagged outputs are now rejected; update the diagnostic launch contract before final delivery |
| Final handoff and tested diff | This is an intermediate record; final requirement-by-requirement audit remains |

The remaining intersection work must also resolve ownership across mission changes: the legacy
XML still ticks intersection logic while held, keeps separate wall IDs and latches, and uses an
unfenced `clear_walls` Trigger. Add regressions for late wall creation/clear replies across Stop,
Reset and restart. Audit `Fallback Follow Lane` and overtake preferences against the intended
movement when lane association jitters. Execution feedback currently reports identity, readiness
and commanded hold; expose missing-trajectory/TF causes when connecting the unified decision view.
