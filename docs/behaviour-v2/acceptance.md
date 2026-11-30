# Acceptance audit

The original scope is preserved in [goal-objective.md](goal-objective.md). Run the
[handoff commands](README.md) from `stephen/behaviour-tree-v2`. The final check log,
per-scenario results and CARLA artifacts are in [evidence/final](evidence/final).
Catch2's colcon summary counts assertions as tests; the Python counts are separate.

| Requirement | Implementation and authoritative check |
| --- | --- |
| Baseline from latest main at task start; signal and stop defects reproduced | [Baseline](evidence/baseline.md), archived-header `baseline_replay`, CARLA bbox before/after artifacts in [CARLA evidence](evidence/carla). These establish fixture defects, not the unavailable field failure's cause. |
| Plain C++ sole phase owner, typed events/effects, BT phase dispatch | `BehaviourCore`, `MissionWork`, root XML; `test_behaviour_core` covers preparation, exact approval, reroute, Stop precedence, reconciliation, standstill, cleanup and arrival. |
| Preview cannot activate; exact displayed candidate commits | `LaneletHandler` route transactions and `test_route_transaction`; stationary ROS/Qt Submit/Confirm/cancel/replacement with recorded candidate IDs. |
| Late A cannot replace B; lost commit acknowledgment remains held | `operator_demo.py --check-route-delays` uses a reentrant proxy against the real world-model services, withholding real successful replies. |
| Stop racing Confirm; Stop/Reset invalidate prior outputs | Operator replay plus execution-gate units and moving intersection replay inject freshly stamped old commands/trajectories. Both consumers remain held. |
| Backend and world-model restart reconciliation | `operator_demo.py --check-restarts` restarts only owned processes, checks new backend session and held Standby, and checks held output and explicit recovery after world-model restart. |
| Optional separate UI, authoritative reconnect, stale client rejected | Both world-model launch files default `operator_ui:=false`; Qt replay closes/reopens clients, checks retained mission/history and stale snapshot rejection. [Local/laptop commands](../../src/world_modeling/behaviour_ui/README.md). |
| Typed snapshot/event history, route geometry, reason/evidence/blockers | `/behaviour/state`, `/behaviour/events`, Qt screenshots and full typed decision JSON in CARLA evidence. Both mission and intersection decisions originate in the backend. |
| Intended approach and future/shared stop line; jitter, route handoff and loops | `test_stop_line_geometry`, `test_intersection_core`, loaded world-model shared-stop fixture. Ordered front projection, finite line crossing, rear-clear exit and later-occurrence rearm. |
| Ego red/cross green, fresh intended green release | Actual CARLA signal run through the existing bbox/localization/control bridges and the same UI; continuous command/physical-motion trace and selected group/line/TF JSON. |
| Missing, unknown, stale, contradictory signal and wrong/missing TF | Signal evidence units and moving injected-observation replay for each controller; old green cannot be freshened by republishing. |
| Mapped stop without camera classification; fresh dwell and right of way | Actual CARLA mapped-stop run with physical priority vehicle, applied hold, advancing standstill dwell and priority blocker screenshot; separate yield and pedestrian replays with both controllers. |
| Actual motion constraint enforced; failures hold | Tagged command/path/trajectory chain, constraint generation and source/steady watchdogs; planner/controller/core units, moving replays and CARLA physical stops before the selected line. |
| Preserve ordinary following, lane changes and overtakes | Real ROS planner/controller bicycle replays for both consumers; legal mapped lane change and parked-car overtake with return to committed route. Overtake uses the documented 5 m following gap. |
| Preserve yield, pedestrians, reroute/hold, Stop and explicit Reset | Yield/signal/stop moving replays, stationary reroute replay, and Stop/Reset in both controller rig runs. |
| Existing architecture and diagnostic launch compatibility | Same behaviour node, BT, lattice/trajectory/controller processes and launch files; rig replay launches the existing shared YAML with private authority for both consumers. No BT fork, lifecycle conversion, parking or new planner. |
| Reproducible build, checks and handoff | Dockerfile and `check.sh`; source hooks and final integrated log. Separate CARLA commands pin 0.10.0 and record the controlled map and simulator evidence. |

The unavailable field bag and unexercised remote operator laptop remain documented limits.
CARLA and the bicycle model are labeled separately throughout the handoff.
