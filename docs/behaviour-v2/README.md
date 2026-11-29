# EVE behaviour v2 implementation record

The full objective is in [goal-objective.md](goal-objective.md). This branch is in progress;
the mission core and transaction foundation are implemented, but the full handoff is not complete.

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
field failures. No field bag or running CARLA server has been available in this environment.

[Issue 588](https://github.com/WATonomous/wato_monorepo/issues/588) reports odometry spikes
resetting stop dwell. The new standstill helper uses advancing source timestamps and rejects
invalid measurements, stale samples, gaps and actual motion excursions. It has not yet replaced
the existing intersection dwell leaf. Signal handling will follow the route/stop-line ownership
described in the [Autoware traffic light module reference](https://autowarefoundation.github.io/autoware_universe/latest/planning/behavior_velocity_planner/autoware_behavior_velocity_traffic_light_module/).

## Implemented foundation

`BehaviourCore` is plain C++ and owns its phase. Typed events produce effects for an adapter
to execute. It starts in reconciliation hold, requires fresh standstill and hold feedback,
and waits for cleanup before exposing Standby. It includes exact-candidate confirmation,
work invalidation, controlled Stop, terminal Reset, route loss, reroute handoff and commit uncertainty.

The new world model route transaction methods and ROS services compute an immutable candidate
without activating it, then commit the exact cached lanelet path after validating the candidate,
current approach, map revision and active route revision. Session, epoch and request fences reject
obsolete work. Commit retries are idempotent. Restart retires a known prior session while preserving
its active route until cleanup. The ROS cleanup service additionally requires fresh execution hold feedback.

Typed messages describe mission snapshots, material events, intersection evidence, execution
authority and feedback. These contracts are not yet connected to the existing behaviour node,
BT, planner or trajectory consumer. The existing SetRoute path remains active until that integration
replaces it; therefore the new transaction service alone does not enforce sole route ownership.

## Verification

The Jazzy container compiled `behaviour`, `world_model`, their message packages and the existing
BT vendor package. The targeted colcon run passed with `262 tests, 0 errors, 0 failures, 0 skipped`
(the Catch2 JUnit counts include assertions). It includes 27 mission/standstill test cases,
six route transaction cases and the existing world model and map projector checks.

Tests cover late A after goal B, preview cancellation, stale Confirm, Stop before/after Confirm,
lost commit acknowledgment, replacement requiring fresh approval, route handoff, stale guidance,
failed reroute, active route cancellation, arrival hold, explicit Reset, cleanup failure,
restart ownership, old-epoch feedback, repeated samples and clock rewind.

The repository pre-commit hooks also pass for all changed source and documentation files;
see [pre-commit.log](evidence/pre-commit.log). The host needed an `xmllint` binary and an XML
catalog pointing the existing schema URL to the [upstream ROS schemas](https://github.com/ros-infrastructure/rep/tree/master/xsd)
because the download.ros.org endpoint failed validation/download in this environment.
No package manifest schema declarations were changed to bypass validation.

[check.log](evidence/check.log) records the complete successful build, test and baseline replay.
Build and repeat these checks from the repository root:

```sh
docker build -t eve-behaviour-v2-check docs/behaviour-v2/reproduction
docker run --rm -v "$PWD:/repo:ro" eve-behaviour-v2-check
```

The container needs network access for ROS dependencies and the repository's pinned BT vendor
checkout. Build/test output stays inside the container. The script also reruns the baseline
fixture against archived headers from the recorded commit.

## Remaining acceptance work

| Requirement | Current evidence / remaining work |
| --- | --- |
| Record baseline and reproduce signal/stop defects | Fixture evidence captured; field cause unverified |
| Integrate core into BehaviourNode and root BT | Core tests pass; ROS adapter and sole route owner pending |
| Reject stale commands and trajectories at execution | Contracts defined; planner/controller propagation and enforcement pending |
| Optional operator process and both launch files | Not implemented; local and laptop commands and UI demonstration pending |
| Correct governing movement and stop line | Baseline fixture proves defects; production fixes and regression coverage pending |
| Fresh, unambiguous mapped signal association | Baseline reducer defects reproduced; world model/TF/BT fixes pending |
| Fresh stop dwell and right of way | Standstill helper tested; intersection integration and occupancy freshness pending |
| Jitter, verified passage and constraint cleanup | Baseline jitter failure reproduced; replacement context pending |
| Stationary Submit/preview/Confirm/replace/cancel demonstration | Pending ROS adapter and UI |
| Live CARLA evidence in the same UI | Pending implementation and an available CARLA runtime |
| Lane following, yield, pedestrians, lane change and reroute regression | Existing world model tests pass; motion-stack regression pending |
| Final handoff and tested diff | This is an intermediate record; final audit and full acceptance evidence pending |
