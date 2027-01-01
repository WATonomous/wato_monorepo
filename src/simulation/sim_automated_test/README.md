# Simulation automated tests

Pass/fail driving tests in CARLA 0.10, run with
[ScenarioRunner](https://github.com/carla-simulator/scenario_runner)'s own command line.
Town10 is the only map used for now.

## Files

| Path | Purpose | State |
|------|---------|-------|
| `scenario_config.xml` | One entry per test: start pose, goal, limits | Working |
| `scenario_library/` | One Python file per scenario type | `straight_line.py` works |
| `agent_route.py` | Finds the goal along the lane and sends it to EVE's stack | Working |
| `json_result.py` | Reads the results, exits with 1 on a failed or missing result | Working |
| `sampler.py` | Writes `scenario_config_run.xml`: many tests with seeded random offsets | Working |
| `scenario_config_run.xml` | The sampled tests, ignored by git | Generated |
| `replay_log.py` | Records a run for replay | Placeholder |
| `evaluation.py` | Summarises a batch: pass rate, failed checks, sampled values of failures | Working |
| `requirements.txt` | Python packages for the simulation image | Working |
| `results/` | JSON results, ignored by git | Working |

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
ros2 launch action_bringup action_sim.launch.yaml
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

The test moves EVE to the start, sends the goal on `/goal_point` and judges the drive. The time
limit is 60 s of simulated time. If it stays at `Waiting for a subscriber on /goal_point`, world
modeling is not running.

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

## Check that the tests can fail

Run these after changing a test. A test that cannot fail proves nothing. They are only in
`scenario_config.xml`, so a batch never runs them. Run each by its name, as in "Run a test".

| Run | Expected from `json_result.py` |
|-----|--------------------------------|
| `check_parked_fails` | FAIL (GoalReachedTest, Duration) |
| `check_crash_fails` | FAIL (GoalReachedTest, CollisionTest) |
| `check_wrong_vehicle_name` | FAIL, no result file |

EVE's stack is not told about the barrier in `check_crash_fails`, because the simulation only
publishes vehicles and pedestrians.
