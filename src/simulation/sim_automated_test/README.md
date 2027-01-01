# Simulation automated tests

Pass/fail driving tests in CARLA 0.10, run with
[ScenarioRunner](https://github.com/carla-simulator/scenario_runner)'s own command line.
Town10 is the only map used for now.

## Files

| Path | Purpose | State |
|------|---------|-------|
| `scenario_config.xml` | One entry per test: start pose, goal, limits | Working |
| `scenario_library/straight_line.py` | Drive along one lane. Base of all other scenarios | Working |
| `scenario_library/changing_obstacles.py` | A car ahead that stops, a crossing pedestrian, a blocked lane | Working |
| `scenario_library/junctions.py` | A red light and a stop sign | Working |
| `scenario_library/traffic_laws.py` | Reusable checks: speed, acceleration, jerk | Working |
| `agent_route.py` | Resets EVE's stack, finds the goal and sends it | Working |
| `json_result.py` | Reads the results, exits with 1 on a failed or missing result | Working |
| `sampler.py` | Writes `scenario_config_run.xml`: many tests with seeded random offsets | Working |
| `scenario_config_run.xml` | The sampled tests, ignored by git | Generated |
| `replay_log.py` | Plays a recorded run back | Working |
| `evaluation.py` | Summarises a batch: pass rate, failed checks, sampled values of failures | Working |
| `requirements.txt` | Python packages for the simulation image | Working |
| `results/` | JSON results and recordings, ignored by git, shared with the CARLA container | Working |

ScenarioRunner itself is in the simulation image, at `$SCENARIO_RUNNER_ROOT`. It is the runner,
so there is no runner script here.

## Setup

Set `ACTIVE_MODULES="simulation:dev world_modeling:dev action:dev"` in `watod-config.local.sh`.
The dev modules are needed because the normal ones start the real-car launch files.
World modeling needs `Town10HD.osm` in the maps folder.

```bash
watod build
watod up -d
grep CARLA_PORT modules/.env
```

Start one launch file in each container. In each one, first run
`colcon build && source install/setup.bash`.

```bash
# watod -t simulation_bringup_dev
ros2 launch simulation_bringup simulation.launch.yaml carla_port:=PORT scenario:=carla_scenarios.scenarios.empty_scenario

# watod -t world_modeling_bringup_dev
ros2 launch world_modeling_bringup world_modeling_sim.launch.yaml use_eidos:=false map:=town10hd

# watod -t action_bringup_dev
ros2 launch action_bringup action_sim_pp.launch.yaml
```

## Run a test

In a second terminal of `simulation_bringup_dev`:

```bash
source /ws/install/setup.bash
cd /ws/src/simulation/sim_automated_test

# List the tests. ScenarioRunner's own examples are listed too.
python3 $SCENARIO_RUNNER_ROOT/scenario_runner.py --list --configFile scenario_config.xml

# Run one test. A new folder per run keeps old results out.
RUN=results/$(date +%F-%H-%M-%S) && mkdir -p $RUN
python3 $SCENARIO_RUNNER_ROOT/scenario_runner.py --port PORT --timeout 60 --waitForEgo \
    --configFile scenario_config.xml --additionalScenario scenario_library/straight_line.py \
    --scenario straight_line --output --json --outputDir $RUN
python3 json_result.py $RUN
```

The test resets EVE's stack, moves EVE to the start, sends the goal on `/goal_point` and judges the
drive. The time limit, in simulated time, is `timeout_s` in the config. If it stays at
`Waiting for /world_modeling/reset_bt`, world modeling is not running.

The other tests need the matching file in `--additionalScenario`:

| Test | File | Passes if EVE |
|------|------|---------------|
| `straight_line` | `straight_line.py` | reaches the goal in its lane |
| `lead_car_stops` | `changing_obstacles.py` | follows the car, which stops on the way, to the goal |
| `pedestrian_crosses` | `changing_obstacles.py` | lets the pedestrian pass, then reaches the goal |
| `blocked_lane` | `changing_obstacles.py` | goes around the parked vehicle to the goal |
| `red_light` | `junctions.py` | waits at red, then crosses at green |
| `stop_sign` | `junctions.py` | stops at the sign, then crosses |

Every test also fails on a collision, or on a value over its `limits` in the config: speed,
acceleration along the lane and sideways, and jerk. These are averaged over 0.5 s. Braking is
exempt if a hazard appears too close to stop for within the limit.

Do not add `--sync` or `--reloadWorld`. The `scenario_server` node is the clock and owns the map.

## Run a batch

```bash
python3 sampler.py --scenario straight_line --count 10 --seed 42
RUN=results/$(date +%F-%H-%M-%S) && mkdir -p $RUN
python3 $SCENARIO_RUNNER_ROOT/scenario_runner.py --port PORT --timeout 60 --waitForEgo \
    --configFile scenario_config_run.xml --additionalScenario scenario_library/straight_line.py \
    --scenario group:StraightLine --output --json --outputDir $RUN
python3 evaluation.py $RUN
```

The same seed gives the same file, and the file holds its seed. Only tests with
`randomize="true"` are sampled; without `--scenario`, all of them. `RANGES` in `sampler.py` sets what varies and how far.
A test without a result file never started, and counts as not passed.

## Record and replay

Add `--record` to record a run. CARLA writes the log itself, as its own user, so the folder has to
be inside `results/` and writable for everyone. It needs its own folder, because ScenarioRunner
also writes JSON files there.

```bash
mkdir -m 777 $RUN/recordings
python3 $SCENARIO_RUNNER_ROOT/scenario_runner.py ... --record $RUN/recordings
python3 replay_log.py $RUN/recordings/straight_line.log --port PORT
```

`--info` prints what a log holds.

## Check that the tests can fail

Run these after changing a test. A test that cannot fail proves nothing. They are only in
`scenario_config.xml`, so a batch never runs them. Run each by its name, as in "Run a test".

| Run | Expected from `json_result.py` |
|-----|--------------------------------|
| `check_parked_fails` | FAIL (GoalReachedTest, Duration) |
| `check_crash_fails` | FAIL (GoalReachedTest, CollisionTest) |
| `check_wrong_vehicle_name` | FAIL, no result file |
| `check_limits_fail` | FAIL (all speed, acceleration and jerk checks) |
| `check_lane_fails` | FAIL (CheckKeepLane) |
| `check_lead_fails` | FAIL (GoalReachedTest), the car never drives on |
| `check_pedestrian_fails` | FAIL (GoalReachedTest), the pedestrian stops in the lane |
| `check_blocked_fails` | FAIL (GoalReachedTest), the vehicle stands on the goal |
| `check_red_light_fails` | FAIL (RunningRedLightTest) |

EVE's stack is not told about the barrier in `check_crash_fails`, because the simulation only
publishes vehicles and pedestrians.
