# EVE mission state, operator UI, and intersection navigation

## Goal

Implement and verify three changes in [WATonomous/wato_monorepo](https://github.com/WATonomous/wato_monorepo). Give EVE an explicit mission state machine, launch an optional operator window alongside world modeling, and fix how navigation identifies and handles traffic controls. Deliver working repository changes and test evidence. Start by recording the current commit and reproducing the intersection problems. Use the observations below as leads.

Keep the current behaviour ROS node, planner, controller, and launch architecture. The asset and code changes can include the navigation subtree, world model, and map fixtures when they are needed to fix intersection handling. A full navigation subtree rewrite is acceptable if the evidence shows it simplifies ownership or fixes failure paths. Preserve normal lane following, existing route handling and supported manoeuvres through the change. Lifecycle conversion, a BT dependency fork, parking, and new planners are outside this Goal.

## 1. Mission state machine

Add a plain C++ `BehaviourCore` to the existing `BehaviourNode`. It is the sole writer of mission phase. Operator commands, world model responses, planner feedback, and tree results become typed events. The root tree reads the phase and ticks the appropriate branch. Keep ROS clients in the node initially. Use BT leaves to coordinate work, with one owner for route requests and commits. Move duplicate route writes and arrival resets out of the old XML as the new path replaces them.

| Phase | Behaviour |
| --- | --- |
| `Standby` | EVE is held with a fresh mission context. Submit Goal starts route preparation. |
| `PreparingRoute` | Compute a preview while held. A newer goal replaces the pending request. Cancel or a failed solve clears it and reports why. |
| `RouteReady` | Display the candidate. Confirm authorizes the exact candidate shown. Commit acknowledgment for the current candidate allows the transition to navigation. A stale candidate requires fresh approval. |
| `Navigating` | Follow the committed route. A new goal or verified route loss starts rerouting. Arrival with verified standstill and hold enters `GoalReached`. A red light or stop sign wait stays in this phase. |
| `Rerouting` | Compute a replacement while maintaining a valid existing local intent or holding. Commit a valid replacement at a safe handoff. If it fails, keep the old route only while it remains usable. |
| `Stopping` | Stop takes precedence over pending route operations. Request one controlled stop through the existing execution path and wait for fresh standstill and hold evidence. |
| `Stopped` or `GoalReached` | Hold and show the terminal reason. Explicit Reset after verified hold and cleanup returns to `Standby`. |

Submitting a new goal during navigation authorizes the reroute to that destination. Cancel Preview can discard an uncommitted request. If the UI offers Cancel Active Route, it enters the controlled stop flow and records `ROUTE_CANCELLED`. A live route must never be cleared as a substitute for stopping. Keep Stop available in every nonterminal phase. Stop, Reset and restart invalidate prior work. On restart, reconcile motion and confirm hold before exposing fresh Standby. The execution path must reject stale commands or trajectories regardless of a late service reply.

`SetRoute` currently mutates the world model's active route. Separate computing a candidate from committing it. Carry request identity and active route revision through the relevant boundaries. Confirm must commit the candidate displayed. If the ego or map context invalidates it, show the replacement and require fresh approval. Cancel or goal replacement must remove obsolete preview geometry. Test Stop racing Confirm, late route replies, and acknowledgment loss. Use verified existing guidance during rerouting and hold when the existing interfaces cannot establish a valid continuation. The backend owns execution authority and continues running if the window closes.

## 2. Operator window

Use a separate ROS client process, launched from world modeling bringup with an option such as `operator_ui:=true`. Start with a small Python Qt window if the project's deployment and dependencies support it. It can run on the desktop host while the backend runs in Docker or on a remote machine. Document one local command that opens it and one way to connect from an operator laptop. Headless bringup and CI should continue to launch normally. A Foxglove layout with route markers and ROS service calls is a useful alternative for remote operation and testing.

### First screen

| Area | What the operator can see or do |
| --- | --- |
| Mission | Phase, active destination, pending candidate, and current action. Show whether a command was accepted and whether its effect has completed. |
| Route | Lightweight map view of the candidate and committed route with distinct styling, ego and goal markers, and a selected stop line where available. Accept a goal from the map or a simple pose input, or reuse the existing goal input while displaying its feedback. |
| Actions | Confirm the displayed ready candidate, cancel a pending request, request Stop, and Reset a terminal mission. The backend validates every command against current state. |
| Current decision | Show what EVE is doing, why, the governing rule or object, the evidence used, and what it is waiting for. Clearly identify stale or missing data. |
| Event history | Show changes in mission, selected control, decision, and rejection reason. Keep stable reasons visible across ticks and record transitions for replay. |

Example active state

```text
Mission       Navigating
Action        Hold before stop line
Why           Governing signal state is stale
Evidence      Signal group 214 · stop line 602 · 14.2 m ahead
Waiting for   A fresh permissive observation for this movement
```

Publish one compact typed state snapshot such as `/behaviour/state`, with phase, intent, state or reason code, route and candidate IDs, last update and relevant evidence. Publish material changes to an event stream. Define reason codes and data at the point decisions are made. A known signal with missing colour, a failed stop line lookup, and a stale observation should have distinguishable reasons. The UI consumes those outputs and sends typed ROS commands. Closing, restarting or disconnecting the client must leave the BT and mission operating independently. Stale UI state cannot authorize a route. Avoid a tree editor or raw tick log as the primary operator view.

## 3. Intersection diagnosis and implementation

Separate two questions. **Which mapped control governs our intended movement?** Then, **what evidence allows us to proceed?** A stop sign comes from the map and approach, so a camera classification is unnecessary for a correctly mapped sign. A signal additionally needs a fresh and unambiguous observation of the signal governing that movement. Do not treat a missing signal observation as an uncontrolled intersection.

These findings are from commit `dde956ef72df09edb20e5476af9ad3f3f58fd158`. They are code observations. The actual causes of missed stops and signals need replay or simulation evidence.

| Finding in the current code | Reproduce and address |
| --- | --- |
| `utils/intersection.hpp` takes the first matching lanelet and picks by control type within that lanelet. Passing is inferred from current and upcoming lanelet IDs and the current `is_intersection` flag. | Try adjacent approaches, a route change, a lane association jump and a loop. Select the control governing the intended movement and latch it with the stop line. Require positive progress or exit evidence before clearing it. |
| `get_stop_line_pose_action.hpp` matches a reference line against the **current** lanelet even for a control latched on a **future** approach. `LaneletHandler::populateLaneletRegulatoryElements` associates every serialized `ref_line` from a regulatory element with the lanelet being serialized. Stop sign XML can fall back to the end of the current lanelet. | Reproduce with an upcoming stop with several approaches or shared regulatory element. Verify which line actually belongs to the selected approach. Use the selected approach for the stop line, and validate ambiguous geometry. Report missing geometry explicitly rather than quietly using an unrelated lanelet end. |
| `LaneletHandler::findNearestTrafficLightMatch` picks the closest mapped `refers` line vertex in XY without a maximum match distance or ambiguity check in that function. `utils/world_objects.hpp` takes the first enriched object with the regulatory ID and reads a configured hypothesis index. `GetWorldObjectsSub` latches the last array. | Record the detection ID, source timestamp, TF, matched way, group and state for both ego and cross traffic signals. Test two close heads, contradictory colours, dropped observations and a wrong TF. Use a validated association and fresh per movement state, with explicit unknown or conflict status. World model republish time alone does not make an observation fresh. |
| `traffic_light.xml` tries a right turn release after its green branch fails. This path and its latch need review against unknown, stale and conflicting signal states. `stop_sign.xml` uses `EgoStopped` plus a timer; the existing `EgoStoppedForDuration` helper uses steady time without checking whether odometry is new. | Validate the release conditions and preserve one stop constraint until the relevant evidence is established. A missing classification cannot by itself permit release. Require fresh sample timestamps and reset stop dwell on invalid data or a real motion excursion. Review [issue 588](https://github.com/WATonomous/wato_monorepo/issues/588). |

### Target behaviour

1. **Resolve the approach.** Use fresh ego pose, active route or a verified local continuation, and mapped lanelet connectivity. Find the relevant control at positive route distance to its reference line. Keep the stop target tied to the intended movement. Test the map conversion, marker positions, actual stamps and TF, and distinguish missing map data from a present mapped control with missing observations.
2. **Carry one typed intersection context.** Include control kind, regulatory ID, governing movement and lanelet IDs, line geometry or ID, signed distance and validity. Project to the intended path using EVE's front position and a consistent frame. If the control is on a future lanelet, use that lanelet's intended approach to select the line. Retain the control across reasonable association jitter. Clear it after verified passage or a validated route handoff.
3. **Make each rule's reason explicit.** For signals, separate unknown, stale, red, green for the requested movement, and contradictory observations. Preserve stop constraints for nonpermissive or unverified evidence before entry. Keep complex right turn release disabled where required map and conflict evidence are unavailable. For stop signs, enforce a mapped stop followed by fresh standstill evidence and the required right of way checks. Track fresh occupancy separately from a missing feed. Avoid reopening a completed stop just because lane association flickers. Preserve yield and pedestrian behaviour, and show the blockers.
4. **Connect the decision to the existing motion output.** Reuse virtual walls or the existing speed and stop interfaces where they can enforce the decision. Trace the path to the trajectory consumer and actual hold. Define what happens if building or clearing one of those outputs fails. Prioritize operator Stop and intersection constraints over ordinary forward intent. Confirm that a signal lost after verified entry does not suddenly create a stop target behind the vehicle. Inspect the existing safety logic before changing crossing behaviour.

Start with a controlled intersection replay using the existing CARLA bounding box publisher that can emit signal colour. Compare the mapped regulatory relation, selected approach, stop line and observed signal ID at each decision. Use an independent test with injected bad or missing observations to isolate association and freshness. Fix mapping, world model and BT logic wherever evidence locates the fault. Use a small map fixture to reproduce edge cases even if the exact field bag is unavailable. Send accurate reasons from the same decision path that produces the motion constraint. [Autoware's traffic light module](https://autowarefoundation.github.io/autoware_universe/latest/planning/behavior_velocity_planner/autoware_behavior_velocity_traffic_light_module/) is a reference for tying a route signal to a map stop line. [Foxglove Service Call](https://docs.foxglove.dev/docs/visualization/panels/service-call) documents the alternative operator transport.

## Proposed layout

```text
src/world_modeling/
  behaviour/
    behaviour/
      src/
        behaviour_node.cpp
        mission/
          behaviour_core.hpp
          behaviour_core.cpp
      trees/
        main_tree.xml
        subtrees/
          lane_navigation/
          intersection/
    behaviour_msgs/
      msg/
      srv/
  behaviour_ui/
  world_model/
  world_modeling_bringup/
    launch/
```

Use existing package and folder conventions where they fit. Check both `world_modeling.launch.yaml` and `world_modeling_sim.launch.yaml`. Trace `trees/main_tree.xml`, `trees/subtrees/lane_navigation/root.xml`, `trees/subtrees/intersection/`, `world_model/src/lanelet_handler.cpp`, and `world_model/include/world_model/pipeline/lanelet_enricher.hpp`. The current root stages and activates routes in one flow and ticks intersection logic in parallel. Choose a clear owner for publishing or releasing intersection constraints when the mission changes.

## Delivery and acceptance

1. Record the baseline. Reproduce at least one signal association or selection failure and one stop sign approach or stop line failure using the real scenario if accessible or a minimal fixture. Capture the evidence chain. If the specific field failure cannot be reproduced, label it accordingly.
2. Implement the mission core and ROS contract. Demonstrate the optional UI in stationary simulation with Submit Goal, a visible preview, Confirm, replacement and cancellation. Show the exact candidate and command result.
3. Fix intersection approach and observation handling. Demonstrate the selected control, stop line, signal evidence and reason live in the same UI during CARLA runs. Replace parts of the navigation subtree if that makes the result simpler and verifiable.
4. Run the existing checks and targeted regressions. Return the tested commit, branch or diff, launch and reproduction commands, before and after evidence, and known gaps.

| Acceptance case | Evidence |
| --- | --- |
| Goal A replaced by B and late A reply arrives | Only B can be displayed and confirmed. Cancel clears the correct preview. A commit racing Stop cannot restart motion. |
| UI closes, reconnects or starts after bringup | Mission keeps operating. Reconnected UI displays the authoritative current state and marks stale data. Headless bringup still works. |
| Ego red and cross traffic green | EVE selects the governing red signal, holds before the correct line and shows why. A fresh permissive signal for the intended movement permits release when other applicable checks pass. |
| Missing, conflicting or stale signal | EVE reports the cause and preserves the required constraint before entry. A replublished old green cannot release it. |
| Stop sign on a future lanelet or multiple approaches | EVE selects the correct line while still upstream, confirms standstill using fresh measurements, and releases when the appropriate right of way conditions are established. |
| Lane association jitters or the car leaves the intersection | Jitter neither clears an active stop nor relatches a completed one. Verified exit cleans up the old constraint. |
| Regression run | Ordinary lane following, yield, current lane change behaviour, reroute or hold, operator Stop and explicit Reset work through the existing stack. |

Complete when the working mission flow and interface are demonstrated, the diagnosed intersection defects are fixed and covered by tests, and another team member can reproduce the result from the handoff commands.
