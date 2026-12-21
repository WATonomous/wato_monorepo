#!/usr/bin/env python3
# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""The eidos factor regression suite on the July 7 2026 drive (bags/jul7_2026_07_07).

The rule it checks (tools/eidos_regression/check.py): adding a factor plugin to a graph must not make
the graph worse by more than the run-to-run noise. Every configuration is a set of factor plugins
on one keyframe source; for every two configurations that differ by exactly one plugin (same keyframe
source, plugin options and sensor outage), the error with the plugin must be at most the error without
it plus the tolerance.

    suite.py write [--out DIR]   # DIR/params/<config>.yaml, DIR/runs.tsv, DIR/suite.json
    suite.py list                # the configurations and the edges the rule checks

Keyframe sources:
  camera  MultiViewOdometryFactor in create mode (MapAnything, 8 cameras) makes the keyframes; "cam"
          means its factors are added (without it the keyframes are made in shadow mode).
  liso    LisoFactor makes the keyframes; "cam" is MultiViewOdometryFactor in latch mode (camera
          factors between LISO's states, own keyframes while LISO makes none).

GPS fixes are thinned to one per 20 m in every configuration that has them. Outages are simulated
with tools/outage_relay.py: "gps" drops /novatel/oem7/fix for gps_factor, "lidar" drops the lidar
for LISO and the camera plugin's depth.
"""

import argparse
import copy
import json
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
OUTAGE = "130:200"  # s after the bag start: 700 m, an 80 deg turn, slowing to a crawl
CAMERAS = [
    "camera_pano_nn",
    "camera_pano_ne",
    "camera_pano_ee",
    "camera_pano_se",
    "camera_pano_ss",
    "camera_pano_sw",
    "camera_pano_ww",
    "camera_pano_nw",
]

MULTIVIEW = {
    "plugin": "eidos::MultiViewOdometryFactor",
    "cameras": CAMERAS,
    "buffer_duration": 4.0,
    "service_timeout": 20.0,
    "gps_topic": "/novatel/oem7/fix",  # keyframe timing only, never the outage relay
    "keyframe_distance": 5.0,
    "keyframe_max_interval": 1.0,
    "add_factors": True,
    "create_without_measurement": True,
    "time_offset": 0.018,
    "bias": {
        "enabled": True,
        "prior_sigma": [0.1, 0.002, 0.1],
        "random_walk": [0.002, 2.0e-5, 0.002],
    },
    "depth": {
        "enabled": True,
        "lidar_topic": "/lidar_cc/velodyne_points",
        "odometry_topic": "imu_factor/odometry",
        "sweep_period": 0.05,
        "window": 0.03,
        "min_range": 1.0,
        "max_range": 60.0,
        "buffer_duration": 4.0,
    },
    "cloud": {"enabled": False},  # the map is not scored; points cost 3x the pose
    "min_cameras": 4,
    "max_trans_spread": 1.0,
    "max_rot_spread": 0.05,
    "rot_sigma": 0.008,
    "trans_sigma": 0.05,
    "trans_sigma_per_m": 0.07,
    "robust_kernel": "huber",
    "robust_k": 1.345,
}

IMU = {
    "plugin": "eidos::ImuFactor",
    "imu_topic": "/novatel/oem7/imu/data_raw",
    "imu_frame": "imu_link",
    "axes_rotation_rpy": [0.0, 0.0, -90.0],
    "add_factors": True,
    "odom_topic": "imu_factor/odometry",
    "acc_cov": [9.0e-4, 9.0e-4, 9.0e-4],
    "gyr_cov": [4.0e-8, 4.0e-8, 4.0e-8],
    "integration_cov": [1.0e-8, 1.0e-8, 1.0e-8],
    "acc_bias_cov": [1.0e-6, 1.0e-6, 1.0e-6],
    "gyr_bias_cov": [4.0e-10, 4.0e-10, 4.0e-10],
    "gravity": 9.80511,
    "initialization": {"warmup_samples": 200, "stationary_gyr_threshold": 0.005},
    "prior": {
        "velocity_sigma_stationary": 0.05,
        "velocity_sigma_moving": 10.0,
        "acc_bias_sigma": 0.1,
        "gyr_bias_sigma": 0.002,
    },
}

LISO = {"reacquire": {"gap": 1.0}}  # merged into eidos_slam.yaml's liso_factor
GPS = {"min_radius": 20.0}

PLUGIN_ORDER = ("liso", "cam", "imu", "gps")


@dataclass
class Config:
    name: str
    keyframes: str  # camera | liso
    plugins: list  # of cam, imu, gps (liso is implied by keyframes == "liso")
    rate: float  # playback rate: a pose request takes ~1.05 s with lidar depth, ~0.75 s without
    variant: str = ""  # plugin options that do not change the plugin set: nobias, nodepth, plain, noreacquire
    outage: str = ""  # "", "gps" or "lidar" (window OUTAGE)
    params: dict = field(default_factory=dict, repr=False)

    def key(self):
        """What must match for two configurations to be compared by the rule."""
        return (self.keyframes, self.variant, self.outage)


def camera_params(cam, imu, gps, variant, outage):
    mv = copy.deepcopy(MULTIVIEW)
    if not cam:
        # keyframes only: the measurements are not used, so skip the slower depth requests
        mv["add_factors"] = False
        mv["depth"]["enabled"] = False
        mv["bias"]["enabled"] = False
    if variant in ("nobias", "plain") or (cam and not imu):
        mv["bias"]["enabled"] = False  # without the IMU nothing observes the bias
    if variant in ("nodepth", "plain"):
        mv["depth"]["enabled"] = False
    if not imu:
        # nothing else constrains a keyframe whose measurement failed; deskew lidar with the INS twist
        mv["create_without_measurement"] = False
        mv["depth"]["odometry_topic"] = "/novatel/oem7/odom"
    if outage == "lidar":
        mv["depth"]["lidar_topic"] = "/eval/lidar_points"
    params = {
        "factor_plugins": ["multiview_odometry_factor"]
        + (["imu_factor"] if imu else [])
        + (["gps_factor"] if gps else []),
        "visualization_plugins": ["factor_graph_visualization"],
        "multiview_odometry_factor": mv,
    }
    return params


def liso_params(cam, imu, gps, variant, outage):
    liso = copy.deepcopy(LISO)
    if variant == "noreacquire":
        liso["reacquire"]["gap"] = 0.0
    if outage == "lidar":
        liso["lidar_topic"] = "/eval/lidar_points"
    params = {
        "factor_plugins": ["liso_factor"]
        + (["imu_factor"] if imu else [])
        + (["gps_factor"] if gps else [])
        + (["multiview_odometry_factor"] if cam else []),
        "liso_factor": liso,
    }
    if cam:
        mv = copy.deepcopy(MULTIVIEW)
        mv["mode"] = "latch"
        mv["fallback_distance"] = (
            10.0  # LISO makes a state every 5 m: two missing ones mean it is out
        )
        mv["create_without_measurement"] = (
            imu  # the IMU constrains an own keyframe that was not measured
        )
        if not imu:
            mv["bias"]["enabled"] = False
            mv["depth"]["odometry_topic"] = "liso/odometry"
        if variant in ("nobias", "plain"):
            mv["bias"]["enabled"] = False
        if variant in ("nodepth", "plain"):
            mv["depth"]["enabled"] = False
        if outage == "lidar":
            mv["depth"]["lidar_topic"] = "/eval/lidar_points"
        params["multiview_odometry_factor"] = mv
    return params


def config(keyframes, plugins, rate, variant="", outage=""):
    plugins = sorted(set(plugins), key=PLUGIN_ORDER.index)
    prefix = {"": "", "gps": "out_", "lidar": "lout_"}[outage]
    base = "_".join((["liso"] if keyframes == "liso" else []) + plugins)
    name = prefix + base + (f"_{variant}" if variant else "")
    build = liso_params if keyframes == "liso" else camera_params
    params = build(
        "cam" in plugins, "imu" in plugins, "gps" in plugins, variant, outage
    )
    if "gps" in plugins:
        params["gps_factor"] = copy.deepcopy(GPS)
        if outage == "gps":
            params["gps_factor"]["gps_topic"] = "/eval/gps_fix"
    if "imu" in plugins:
        params["imu_factor"] = copy.deepcopy(IMU)
    return Config(name, keyframes, plugins, rate, variant, outage, params)


def camera_rate(plugins, variant):
    cam = "cam" in plugins
    return 0.2 if cam and variant not in ("nodepth", "plain") else 0.3


# The configurations, most informative first. Names match the Nov 2026 ablation's (abl_<name>), whose
# runs check.py can use as stand-ins. A camera-only camera-keyframed graph is not run: with nothing but
# between factors its optimum is MapAnything's chained measurements.
CONFIGS = [
    # camera keyframes
    config("camera", ["cam", "imu", "gps"], 0.2),
    config("camera", ["imu", "gps"], 0.3),
    config("camera", ["cam", "imu"], 0.2),
    config("camera", ["imu"], 0.3),
    config("camera", ["cam", "gps"], 0.2),
    config("camera", ["cam", "imu", "gps"], 0.2, outage="gps"),
    config("camera", ["imu", "gps"], 0.3, outage="gps"),
    config("camera", ["cam", "imu", "gps"], 0.2, variant="nobias"),
    config("camera", ["cam", "imu", "gps"], 0.3, variant="nodepth"),
    config("camera", ["cam", "imu", "gps"], 0.3, variant="plain"),
    # LISO keyframes
    config("liso", [], 0.5),
    config("liso", ["gps"], 0.5),
    config("liso", ["imu"], 0.5),
    config("liso", ["imu", "gps"], 0.5),
    config("liso", ["cam", "imu", "gps"], 0.2),
    config("liso", ["cam", "gps"], 0.2),
    config("liso", ["cam", "imu"], 0.2),
    config("liso", ["cam"], 0.2),
    config("liso", ["gps"], 0.5, outage="gps"),
    config("liso", ["imu", "gps"], 0.5, outage="gps"),
    config("liso", ["cam", "imu", "gps"], 0.2, outage="gps"),
    config("liso", ["imu", "gps"], 0.5, outage="lidar"),
    config("liso", ["cam", "imu", "gps"], 0.2, outage="lidar"),
    config("liso", ["gps"], 0.5, outage="lidar"),
    config("liso", ["imu", "gps"], 0.5, variant="noreacquire", outage="lidar"),
]


def edges(configs):
    """(without, with, plugin) for every two configurations that differ by exactly one plugin."""
    out = []
    for a in configs:
        for b in configs:
            if a.key() != b.key():
                continue
            added = set(b.plugins) - set(a.plugins)
            if set(a.plugins) < set(b.plugins) and len(added) == 1:
                out.append((a.name, b.name, added.pop()))
    return out


def variant_pairs(configs):
    """(default, variant) of the same plugin set: reported, not checked (a variant is not a plugin)."""
    out = []
    for b in configs:
        if not b.variant:
            continue
        for a in configs:
            if (a.keyframes, a.outage, a.plugins) == (
                b.keyframes,
                b.outage,
                b.plugins,
            ) and not a.variant:
                out.append((a.name, b.name, b.variant))
    return out


def write(out: Path):
    (out / "params").mkdir(parents=True, exist_ok=True)
    for c in CONFIGS:
        doc = {"/**/eidos_node": {"ros__parameters": c.params}}
        with open(out / "params" / f"{c.name}.yaml", "w") as f:
            f.write(
                f"# {c.name}: eidos regression suite, July 7 2026 drive (tools/eidos_regression/suite.py)\n"
            )
            yaml.safe_dump(doc, f, sort_keys=False, default_flow_style=None, width=120)
    with open(out / "runs.tsv", "w") as tsv:
        for c in CONFIGS:
            cams = "all" if "cam" in c.plugins or c.keyframes == "camera" else "nn"
            # "-" = no outage: bash `read` with a tab IFS merges empty fields.
            gps = OUTAGE if c.outage == "gps" else "-"
            lidar = OUTAGE if c.outage == "lidar" else "-"
            tsv.write(f"{c.name}\t{cams}\t{c.rate}\t{gps}\t{lidar}\n")
    suite = {
        "bag": "bags/jul7_2026_07_07/sensors_2026_07_07-23_01_24_2_with_eidos.mcap",
        "outage_window": OUTAGE,
        "configs": [
            {k: v for k, v in asdict(c).items() if k != "params"} for c in CONFIGS
        ],
        "edges": edges(CONFIGS),
        "variants": variant_pairs(CONFIGS),
    }
    with open(out / "suite.json", "w") as f:
        json.dump(suite, f, indent=1)
    print(f"wrote {len(CONFIGS)} configurations, {len(suite['edges'])} edges to {out}")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    sub = parser.add_subparsers(dest="command", required=True)
    w = sub.add_parser("write")
    w.add_argument(
        "--out", type=Path, default=HERE.parents[1] / "bags" / "eidos_regression"
    )
    sub.add_parser("list")
    args = parser.parse_args(argv)
    if args.command == "write":
        write(args.out)
        return 0
    for c in CONFIGS:
        print(
            f"{c.name:34s} {c.keyframes:7s} {'+'.join(c.plugins) or '-':14s} rate {c.rate}"
        )
    print()
    for a, b, p in edges(CONFIGS):
        print(f"  {a:30s} + {p:4s} -> {b}")
    for a, b, v in variant_pairs(CONFIGS):
        print(f"  {a:30s} ({v}) -> {b}   [reported only]")
    return 0


if __name__ == "__main__":
    sys.exit(main())
