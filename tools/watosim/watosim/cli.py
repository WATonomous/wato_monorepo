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
"""Headless simulation, recorded-control replay and deterministic regression checks."""

from __future__ import annotations

import argparse
import json
import sys
import time
from contextlib import ExitStack, closing
from dataclasses import replace
from pathlib import Path

import numpy as np

from . import __version__
from .evaluation import Score
from .record import load_replay, manifest, sha, trace_row, write_json
from .render import VIEWS, CameraRig
from .runtime import Options, Simulator
from .scenario import SCENARIOS, Scenario
from .types import Command


def options(args):
    views = tuple(args.views.split(",")) if args.views else ()
    if "all" in views:
        views = VIEWS + tuple(x for x in views if x != "all")
    size = tuple(int(n) for n in args.size.lower().split("x"))
    if len(size) != 2 or any(n < 16 or n > 4096 for n in size):
        raise ValueError("Expected camera size WIDTHxHEIGHT, 16–4096 pixels per axis")
    if args.dropout and not 0 <= args.dropout[0] < args.dropout[1]:
        raise ValueError("Expected --dropout START END in seconds")
    return Options(
        native=args.native,
        cameras=tuple(dict.fromkeys(views)),
        fps=args.fps,
        size=size,
        splats=args.splats,
        splat_anchor=args.splat_anchor,
        dropout=args.dropout,
        physics=args.physics or "bicycle",
        renderer=args.renderer,
        lidar=args.lidar or "analytic",
    )


def newdir(path):
    path.mkdir(parents=True, exist_ok=True)
    if any(path.iterdir()):
        raise ValueError(f"Choose a fresh output directory. {path} contains data")
    return path


def run(
    s,
    opts,
    out,
    *,
    policy="auto",
    external=None,
    bag=False,
    grids=False,
    weights=None,
    fusion=None,
    device="cpu",
    own_tf=True,
):
    if policy == "ros":
        from .wato_bridge import _require_isolation

        _require_isolation()
    if policy == "cautious":
        opts = replace(opts, cautious=True)
    sim = Simulator(s, opts)
    score = Score(s)
    observer = None
    n_fusion = 0
    if fusion:
        if "front" not in opts.cameras or opts.fps % 5:
            raise ValueError("Fusion needs --views front and a multiple of 5 fps")
        from .fusion import FusionObserver

        observer = FusionObserver(fusion, sim.rig, s.seed, device)
    predictor = None
    if weights:
        from .forecast import ShadowForecast

        predictor = ShadowForecast(weights, device=device)
    if out:
        newdir(out)
        descriptor = manifest(s, opts, policy, weights)
        if fusion:
            descriptor["fusion_sha256"] = sha(fusion)
            descriptor["rates_hz"]["radar"] = 5
        write_json(out / "manifest.json", descriptor)
        if sim.rig:
            write_json(
                out / "rig.json",
                {view: sim.rig.calibration(view) for view in opts.cameras if view != "chase"},
            )
    n_predictions = 0
    with ExitStack() as stack:
        trace = stack.enter_context((out / "trace.jsonl").open("w")) if out else None
        recorder = live = None
        if bag:
            from .ros import RosBag

            recorder = stack.enter_context(
                closing(RosBag(str(out / "sensors.mcap"), publish_estimate=own_tf))
            )
        if policy == "ros":
            from .ros import LiveRos

            live = stack.enter_context(closing(LiveRos(publish_estimate=own_tf, timeout_sec=0.001)))

            def external(tick):
                return live.command()

        if policy == "constant":

            def external(tick):
                return Command(s.cruise, 0.0)

        started = time.monotonic()
        stream = stack.enter_context(closing(sim.frames(external)))
        for frame in stream:
            if live:
                wait = started + frame.time_ns * 1e-9 - time.monotonic()
                if wait > 0:
                    time.sleep(wait)
                live.write(frame)
            if recorder:
                recorder.write(frame)
            score.add(frame)
            if trace:
                trace.write(
                    json.dumps(trace_row(frame, sim), allow_nan=False, separators=(",", ":")) + "\n"
                )
            if out and frame.images:
                CameraRig.save_png(frame.images, out / "images" / f"{frame.tick:06}")
            fused = observer.update(frame, sim.capture_pose) if observer else {}
            if frame.scan is not None and (grids or predictor or fused):
                arrays = {"capture_ns": frame.scan.time_ns, "delivery_ns": frame.time_ns}
                if fused:
                    arrays.update(fused)
                    n_fusion += int("occupancy_4d" in fused)
                if grids:
                    arrays["observed"] = sim.world.occupancy(frame.estimate, frame.time_ns * 1e-9)
                    arrays["projected"] = sim.world.occupancy(
                        frame.estimate, frame.time_ns * 1e-9, future=0.4
                    )
                if predictor:
                    prob = predictor.update(frame.scan, sim.capture_pose)
                    if prob is not None:
                        arrays["forecast"] = prob
                        n_predictions += 1
                if out and len(arrays) > 2:
                    (out / "grids").mkdir(exist_ok=True)
                    np.savez_compressed(out / "grids" / f"{frame.tick:06}.npz", **arrays)
    result = score.result()
    result.update(policy=policy, forecast_frames=n_predictions)
    if observer:
        result["fusion_frames"] = n_fusion
    if opts.physics != "bicycle" or opts.renderer != "cpu" or opts.lidar != "analytic":
        result.update(physics=opts.physics, renderer=opts.renderer, lidar=opts.lidar)
    if opts.cautious:
        result["cautious"] = True
    if out:
        write_json(out / "metrics.json", result)
    return result


def verify(native=None):
    opts = Options(native=native)
    scenario = Scenario.load("crossing")
    a = run(scenario, opts, None)
    repeat = run(scenario, opts, None)
    coast = run(scenario, opts, None, policy="constant")
    ring = run(Scenario.load("ringroad-crossing"), opts, None)
    checks = {
        "repeatable": a == repeat,
        "avoids_contact": not a["contacts_ns"] and a["first_yield_ns"] is not None,
        "crossing_completed": a["progress_m"] > 37,
        "constant_speed_contact": "bike" in coast["contacts_ns"],
        "observations_change": a["lidar_sha256"] != coast["lidar_sha256"],
        "map_crossing": not ring["contacts_ns"]
        and ring["progress_m"] > 37
        and ring["cross_track_max_m"] < 0.6,
    }
    return {
        "passed": all(checks.values()),
        "checks": checks,
        "baseline": a,
        "constant": coast,
        "ringroad": ring,
    }


def parser():
    from .conditions import WEATHER_PRESETS
    from .tile_traffic import MODES

    root = argparse.ArgumentParser(prog="watosim", description=__doc__)
    root.add_argument("--version", action="version", version=__version__)
    subs = root.add_subparsers(dest="action", required=True)
    subs.add_parser("list", help="list bundled scenarios")
    for name, help_text in (
        ("drive", "run a 60 Hz driving experiment"),
        ("play", "drive a scene in a local browser"),
    ):
        cmd = subs.add_parser(name, help=help_text)
        cmd.add_argument("tile", type=Path)
        cmd.add_argument("--physics", choices=("bicycle", "chrono"), default="bicycle")
        cmd.add_argument("--speed", type=float, default=8.0, help="cruise speed in m/s")
        cmd.add_argument("--initial-speed", type=float, default=0.0)
        cmd.add_argument("--start", type=float, default=27.0, help="spawn X in local metres")
        cmd.add_argument("--offset", type=float, default=0.0, help="spawn lateral offset in metres")
        cmd.add_argument("--barrier", type=float, help="insert an obstacle at local X in metres")
        group = cmd.add_mutually_exclusive_group()
        group.add_argument("--traffic", choices=MODES, default="off")
        group.add_argument(
            "--scene", type=Path, help="Load traffic and optional weather from scene JSON"
        )
        cmd.add_argument("--seed", type=int, default=0)
        environment = cmd.add_mutually_exclusive_group()
        environment.add_argument(
            "--weather",
            choices=tuple(WEATHER_PRESETS),
            help="Weather preset on the simulation clock",
        )
        environment.add_argument(
            "--weather-file", type=Path, help="Environment JSON with optional transition"
        )
        cmd.add_argument("--rain", type=float, help="Fixed rain intensity (0 to 1)")
        cmd.add_argument("--visibility", type=float, help="Fixed visibility in metres (20 to 2000)")
        cmd.add_argument("--exposure", type=float, help="Fixed exposure in EV (-2 to 2)")
        cmd.add_argument(
            "--twilight", type=float, help="Fixed lighting from day (0) to twilight (1)"
        )
        cmd.add_argument("--lidar-hz", type=int, choices=(5, 10, 15, 20), default=10)
        cmd.add_argument("--camera-hz", type=int, choices=(5, 10, 15, 20), default=10)
        cmd.add_argument("--range-m", type=float, default=65.0)
        cmd.add_argument("--dropout", type=float, default=0.0)
        cmd.add_argument(
            "--mesh-lidar", action="store_true", help="Ray trace moving vehicle and person meshes"
        )
        cmd.add_argument(
            "--forecast",
            action="store_true",
            help="Evaluate learned 400 ms occupancy in shadow mode",
        )
        if name == "play":
            cmd.add_argument("--port", type=int, default=8765)
            cmd.add_argument("--no-open", action="store_true")
            cmd.add_argument("--foxglove-port", type=int, help="Loopback-only live Foxglove socket")
            cmd.add_argument(
                "--live-camera",
                nargs="?",
                const="preview",
                choices=("preview", "synthesis"),
                help="CPU Gaussian roof camera. Synthesis adds per-ray traffic occlusion.",
            )
        else:
            cmd.add_argument("--out", type=Path, required=True)
            cmd.add_argument("--seconds", type=float, default=12.0)
            cmd.add_argument(
                "--scenario", choices=("auto", "intervene", "turn", "brake"), default="auto"
            )
            cmd.add_argument("--mcap", action="store_true")
            cmd.add_argument(
                "--imagine",
                action="store_true",
                help="Log four 5 Hz action branches using --camera or --socket",
            )
            cmd.add_argument("--controller", choices=("pure-pursuit", "mpc"))
            cmd.add_argument("--patchwork", action="store_true")
            cmd.add_argument(
                "--eve",
                action="store_true",
                help="Isolated EVE graph with WATO tracking, main behaviour tree and measurement-based signals",
            )
            cmd.add_argument(
                "--stack",
                action="store_true",
                help="Use isolated WATO Patchwork, Eidos, TrajectoryCore and MPC",
            )
            camera = cmd.add_mutually_exclusive_group()
            camera.add_argument("--camera", action="store_true", help="render a CUDA roof camera")
            camera.add_argument(
                "--cpu-camera",
                action="store_true",
                help="CPU Gaussian camera with per-ray traffic occlusion",
            )
            camera.add_argument("--socket", type=Path, help="use a local CUDA camera service")
    clip = subs.add_parser("drive-video", help="render a physical state trace on CUDA")
    clip.add_argument("tile", type=Path)
    clip.add_argument("drive", type=Path)
    clip.add_argument("output", type=Path)
    clip.add_argument("--view", choices=("chase", "lower", "front"), default="chase")
    clip.add_argument("--fps", type=int, default=30)
    clip.add_argument("--scale", type=float, default=1.0)
    clip.add_argument("--no-hud", action="store_true")
    chase = subs.add_parser("reality-view", help="render a learned Ring Road tile on CUDA")
    chase.add_argument("tile", type=Path, help="unpacked scene with scene.ply and path.npz")
    chase.add_argument("output", type=Path, help="MP4 movie or PNG/JPEG still")
    chase.add_argument("--start", type=float, default=2.85)
    chase.add_argument("--end", type=float, default=12.85)
    chase.add_argument("--fps", type=int, default=30)
    chase.add_argument("--scale", type=float, default=1.0)
    chase.add_argument("--lower", action="store_true", help="use the 3.4 m observer")
    chase.add_argument(
        "--raw", action="store_true", help="Gaussians alone, no car, path or terrain texture"
    )
    chase.add_argument(
        "--no-surface", action="store_true", help="disable the measured ground texture"
    )
    for name, help_text in [
        ("run", "simulate one episode"),
        ("replay", "apply recorded commands to a fresh simulation"),
        ("verify", "check paired runs"),
        ("sweep", "vary cyclist entry time"),
    ]:
        p = subs.add_parser(name, help=help_text)
        p.add_argument("--native", metavar="LIBRARY", help="compiled C++ raycast library")
        if name == "verify":
            p.add_argument("--report", type=Path)
            continue
        p.add_argument("--physics", choices=("bicycle", "chrono"), help="vehicle backend")
        if name == "replay":
            p.add_argument("recording", type=Path)
        else:
            p.add_argument(
                "scenario", nargs="?", default="crossing", help="bundled name or JSON path"
            )
            p.add_argument("--duration", type=float)
            p.add_argument("--seed", type=int)
            p.add_argument(
                "--map", dest="map_path", type=Path, help="alternate projected WATO Ring Road OSM"
            )
            p.add_argument("--delay-ticks", type=int, help="LiDAR delivery delay in 60 Hz ticks")
        p.add_argument("--out", type=Path, required=True, help="new or empty result folder")
        if name == "sweep":
            p.add_argument("--policy", choices=("auto", "cautious", "constant"), default="auto")
            p.add_argument("--shifts", type=float, nargs="+", default=[-0.5, 0.0, 0.5])
            continue
        if name == "run":
            p.add_argument(
                "--policy", choices=("auto", "cautious", "constant", "ros"), default="auto"
            )
            p.add_argument(
                "--external-localization",
                action="store_true",
                help="let ROS publish estimated odometry/TF",
            )
            p.add_argument("--actor-shift", type=float, default=0.0)
        p.add_argument("--dropout", nargs=2, type=float, metavar=("FROM", "UNTIL"))
        p.add_argument(
            "--views", help="front,front_left,front_right,rear,rear_left,rear_right,chase or all"
        )
        p.add_argument("--renderer", choices=("cpu", "isaac"), default="cpu")
        p.add_argument("--lidar", choices=("analytic", "isaac-depth"))
        p.add_argument("--fps", type=int, default=5)
        p.add_argument("--size", default="320x180")
        p.add_argument("--splat-anchor", help="log_scene manifest to align first pose to spawn")
        p.add_argument("--splats", help="static Gaussian PLY in local map coordinates")
        p.add_argument("--mcap", action="store_true", help="record CDR/ROS 2 messages")
        p.add_argument(
            "--grids", action="store_true", help="write observed and projected occupancy"
        )
        p.add_argument("--fusion", help="tri-modal occupancy and flow checkpoint")
        p.add_argument("--forecast", help="evaluate shadow model checkpoint on fresh scans")
        p.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    return root


def execute(a):
    if a.action == "drive-video":
        from .drive_render import movie

        return movie(a.tile, a.drive, a.output, a.view, a.fps, a.scale, not a.no_hud)
    if a.action in ("drive", "play"):
        from .conditions import WEATHER_PRESETS
        from .drive import TileDrive, record_drive
        from .reactive import validate_scene_file

        traffic, scene_weather = a.traffic, {}
        if a.scene:
            scene = validate_scene_file(json.loads(a.scene.read_text()))
            if scene["version"] == 2:
                traffic, scene_weather = scene["traffic"], scene["environment"]
            else:
                traffic = scene
        environment = {
            k: getattr(a, k)
            for k in ("rain", "visibility", "exposure", "twilight")
            if getattr(a, k) is not None
        }
        if (a.weather or a.weather_file) and environment:
            raise ValueError("Choose a weather preset, a weather file or fixed conditions")
        if a.weather:
            environment = WEATHER_PRESETS[a.weather]
        elif a.weather_file:
            environment = json.loads(a.weather_file.read_text())
            if not isinstance(environment, dict):
                raise ValueError("Expected an environment object")
        elif not environment:
            environment = scene_weather
        if a.action == "play":
            from .play import check_scene

            check_scene(a.tile, a.forecast)
        sim = TileDrive(
            a.tile,
            physics=a.physics,
            speed=a.speed,
            initial_speed=a.initial_speed,
            start=a.start,
            offset=a.offset,
            barrier=a.barrier,
            traffic=traffic,
            seed=a.seed,
            mesh_lidar=a.mesh_lidar,
            sensors={k: getattr(a, k) for k in ("range_m", "dropout", "camera_hz", "lidar_hz")},
            environment=environment,
            forecast=a.forecast,
        )
        if a.action == "play":
            from .play import serve

            if a.live_camera and a.foxglove_port is None:
                raise ValueError("--live-camera requires --foxglove-port")
            return serve(sim, a.port, not a.no_open, a.foxglove_port, a.live_camera)
        if a.eve:
            a.stack = True
            if sim.signal and not (a.socket or a.camera or a.cpu_camera):
                raise ValueError("Signalized EVE trials require a camera source")
            if a.lidar_hz != 10:
                raise ValueError("EVE tracker is configured for 10 Hz LiDAR")
        if a.stack:
            if a.controller and a.controller != "mpc":
                raise ValueError("The unified WATO stack requires MPC")
            a.controller = "mpc"
            a.patchwork = True
        if a.patchwork and not a.controller:
            raise ValueError("--patchwork needs --controller")
        if a.controller and a.scenario != "auto":
            raise ValueError("WATO controls the auto scenario only")
        camera = None
        if a.imagine and not (a.camera or a.socket or a.cpu_camera):
            raise ValueError("--imagine requires --camera, --cpu-camera or --socket")
        if a.camera or a.socket or a.cpu_camera:
            if not (a.mcap or a.controller or a.imagine):
                raise ValueError("Use --mcap, --controller or --imagine to consume images")
            from .drive_render import Front, socket_camera

        with ExitStack() as ctx:
            if a.cpu_camera:
                from tempfile import TemporaryDirectory

                from .synthesis import SynthesisFront

                camera = SynthesisFront(a.tile, Path(ctx.enter_context(TemporaryDirectory())))
            elif a.camera or a.socket:
                camera = Front(a.tile) if a.camera else socket_camera(a.socket)
            bridge = None
            if a.controller:
                from .drive_ros import isolated_bridge

                bridge = ctx.enter_context(
                    isolated_bridge(a.controller, a.patchwork, stack_mode=a.stack, eve=a.eve)
                )
            return record_drive(
                sim,
                a.out,
                a.seconds,
                a.scenario,
                bag=a.mcap,
                bridge=bridge,
                images=camera,
                imagine=a.imagine,
            )
    if a.action == "reality-view":
        from .reality_view import render

        if a.output.exists():
            raise ValueError("Choose a new output path")
        a.output.parent.mkdir(exist_ok=True, parents=True)
        render(
            a.tile,
            a.tile / "scene.ply",
            a.tile / ("lower" if a.lower else "chase"),
            a.output,
            start=a.start,
            end=a.end,
            fps=a.fps,
            scale=a.scale,
            lower=a.lower,
            raw=a.raw,
            surface=not a.no_surface,
        )
        return {
            "output": str(a.output),
            "mode": "raw" if a.raw else "observer",
            "motion": "recorded",
        }
    if a.action == "list":
        return [p.stem for p in sorted(SCENARIOS.glob("*.json"))]
    if a.action == "verify":
        result = verify(a.native)
        if a.report:
            write_json(a.report, result)
        return result
    if a.action == "replay":
        scenario, dropout, external = load_replay(a.recording)
        reference = json.loads((a.recording / "metrics.json").read_text())
        descriptor = json.loads((a.recording / "manifest.json").read_text())
        if a.lidar is None and descriptor.get("lidar", "analytic") != "analytic":
            raise ValueError("Replaying RTX depth requires explicit --lidar isaac-depth")
        opts = replace(
            options(a),
            physics=a.physics or descriptor.get("physics", "bicycle"),
            dropout=dropout if a.dropout is None else a.dropout,
            cautious=reference.get("policy") == "cautious" or reference.get("cautious", False),
        )
        result = run(
            scenario,
            opts,
            a.out,
            policy="recorded",
            external=external,
            bag=a.mcap,
            grids=a.grids,
            weights=a.forecast,
            fusion=a.fusion,
            device=a.device,
        )
        result["passed"] = all(
            result[key] == reference[key] for key in ("motion_sha256", "lidar_sha256")
        )
        write_json(a.out / "metrics.json", result)
        return result

    def load(shift):
        return Scenario.load(
            a.scenario,
            duration=a.duration,
            seed=a.seed,
            delay=a.delay_ticks,
            actor_shift=shift,
            map_path=a.map_path,
        )

    if a.action == "sweep":
        root = newdir(a.out)
        cases = []
        for i, shift in enumerate(a.shifts):
            result = run(
                load(shift),
                Options(native=a.native, physics=a.physics or "bicycle"),
                root / f"case-{i:03}",
                policy=a.policy,
            )
            cases.append({"actor_shift_s": shift, **result})
        summary = {"runs": cases, "contacts": sum(bool(r["contacts_ns"]) for r in cases)}
        write_json(root / "summary.json", summary)
        return summary
    return run(
        load(a.actor_shift),
        options(a),
        a.out,
        policy=a.policy,
        bag=a.mcap,
        grids=a.grids,
        weights=a.forecast,
        fusion=a.fusion,
        device=a.device,
        own_tf=not a.external_localization,
    )


def main():
    a = parser().parse_args()
    try:
        result = execute(a)
    except (OSError, KeyError, TypeError, ValueError, RuntimeError, ImportError) as exc:
        print(f"watosim: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(result, indent=2, allow_nan=False))
    return 1 if isinstance(result, dict) and result.get("passed") is False else 0
