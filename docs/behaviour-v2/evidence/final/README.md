# Final verification evidence

All source/build checks and replays completed successfully before the final branch push.
The compiled check summary includes Catch2 assertions; it is not a count of independent scenarios.

| Artifact | What it proves |
| --- | --- |
| [build-and-tests.log](build-and-tests.log) | Full bounded-parallel stack build, compiled tests and 63 Python tests. |
| [rig-fix-and-tests.log](rig-fix-and-tests.log) | Final private-rig delivery-order correction rebuilt and its node/core tests passed. |
| [production-replays.log](production-replays.log) | Both stationary operator/controller flows and ten moving production-stack cases: signal, mapped stop, yield, lane change and overtake for each controller. |
| [controller-rigs-and-baseline.log](controller-rigs-and-baseline.log) | Both existing diagnostic launches pass initial hold, offset-frame slalom, Stop/Reset, stale work rejection, odometry loss and explicit rearm. Original signal/stop defects are still reproducible against archived baseline headers. |
| [source-hooks.log](source-hooks.log) | Repository hooks on the final changed source, docs and evidence. |
| [carla-signal](carla-signal) | Actual CARLA red stop before line, fresh green release, verified entry/exit and physical operator Stop. |
| [carla-stop](carla-stop) | Actual CARLA mapped stop, fresh standstill dwell, physical priority actor hold, release/exit and operator Stop. |

Each scenario directory contains `results.json`. The CARLA directories also contain the generated
controlled ROI map, full held decision, a live Qt screenshot and the complete continuous vehicle
trace compressed as `motion.jsonl.gz`. Use `gzip -dc` to inspect those traces. Lane-change/overtake
directories include the live manoeuvre screenshot. Operator directories include candidate IDs;
the pure-pursuit run also records actual delayed replies and both process restarts.

The `*-before.log` artifacts retain failed pre-fix checks for diagnosis. The operator readiness
failure was a test click before the client received the terminal snapshot. The restart acknowledgment
failure completed the real lifecycle transition but lost its response; the fixture now queries the
actual lifecycle state. The rig failure exposed trajectory-first delivery across separate DDS writers;
work now refers to the preceding authority heartbeat. Successful final logs are listed above.

See [the handoff](../../README.md) and [acceptance audit](../../acceptance.md) for commands and limits.
