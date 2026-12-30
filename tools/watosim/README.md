# WATOSim

Run a 60 Hz driving experiment with a generated road tile. The headless simulator needs no team recording or ROS installation.

```bash
cd tools/watosim
uv run --locked --python 3.11 --extra drive python -m watosim.demo runs/test-tile
uv run --locked --python 3.11 --extra drive watosim drive runs/test-tile --traffic junction --seconds 12 --out runs/junction
uv run --locked --python 3.11 --extra drive python -m watosim.replay_drive runs/test-tile runs/junction
```

Use a fresh output directory for each run. Add `--mcap` to the drive command to record sensor topics.

For the isolated ROS bridge, see [integrations](docs/integrations.md) and the [EVE closed loop](docs/eve.md).
