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
"""Local, tick-driven Ring Road session. No ROS sockets or remote assets."""

from __future__ import annotations

import hashlib
import json
import math
import os
import threading
import webbrowser
from copy import copy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

import numpy as np


def snapshot(sim, lidar=False):
    state = sim.state()
    if lidar:
        pts = sim.last_scan.points
        h = sim.scan_heights
        mask = (pts[:, 0] > -7) & (pts[:, 0] < 31) & (abs(pts[:, 1]) < 15) & np.isfinite(h)
        # One compact packet per scan. Coordinates in decimetres.
        view = np.column_stack([pts[mask, :2] * 10, h[mask] * 10])
        state["cloud"] = np.rint(view[:: max(1, len(view) // 2200)]).astype(int).ravel().tolist()
    return state


def _trace_row(sim):
    row = sim.state()
    if sim.tick % sim.scan_period == 0:
        row["scan_sha256"] = hashlib.sha256(sim.last_scan.points.tobytes()).hexdigest()
    return json.dumps(row, allow_nan=False, separators=(",", ":")).encode() + b"\n"


def step(sim, packet, trace=None, notify=None):
    count = packet.get("ticks", 0)
    if type(count) is not int or not 0 <= count <= 10:
        raise ValueError("Expected 0 to 10 ticks")
    args = {k: float(packet.get(k, 0.0)) for k in ("steer", "throttle", "brake")}
    mode = packet.get("mode", "auto")
    if mode not in ("manual", "auto") or not all(map(math.isfinite, args.values())):
        raise ValueError("Invalid driver command")
    if packet.get("reset"):
        from .tile_traffic import MODES

        traffic = packet.get("scene", packet.get("traffic", sim.traffic_source))
        if traffic == "custom" and isinstance(sim.traffic_source, dict):
            traffic = sim.traffic_source
        if not isinstance(traffic, dict) and traffic not in MODES:
            raise ValueError("Unknown scene")
        from .conditions import sensors, weather_profile
        from .reactive import validate

        if isinstance(traffic, dict):
            traffic = validate(traffic)
        conditions = weather_profile(packet.get("environment", sim.weather_profile))
        instruments = sensors(packet.get("sensors", sim.sensors))
        use_mesh = packet.get("mesh_lidar", sim.lidar.mesh_actors)
        if type(use_mesh) is not bool:
            raise ValueError("Expected a boolean for mesh_lidar")
        # Reset replaces the per-run state. Share the static tile geometry, but
        # keep all changes private until the new scene's first scan succeeds.
        candidate = copy(sim)
        candidate.weather_profile = conditions
        candidate.sensors = instruments
        candidate.lidar = copy(sim.lidar)
        candidate.lidar.mesh_actors = use_mesh
        candidate.reset(traffic=traffic)
        vars(sim).update(vars(candidate))
        if trace is not None:
            trace.clear()
    for _ in range(count):
        if sim.finished:
            break
        sim.control(mode, **args)
        if trace is not None:
            tick = sim.tick
            row = _trace_row(sim)
        sim.advance()
        if sim.tick >= 360 * 60 and not sim.finished:
            sim.finished = "timeout"
        if trace is not None:
            # A coverage failure can stop the vehicle without advancing the clock.
            if sim.tick != tick:
                trace.append(row)
            if sim.finished:
                trace.append(_trace_row(sim))
        if notify:
            notify()
    return snapshot(
        sim, packet.get("cloud") and packet.get("last", -1) != sim.tick // sim.scan_period
    )


def check_scene(tile: Path, forecast: bool = False) -> None:
    """Catch a missing or partially unzipped drive pack before starting the renderer."""
    required = [
        "map.npz",
        "terrain.npz",
        "obstacles.npz",
        "scene.ply",
        "surface.npz",
        "surface.jpg",
        "chase/eve.png",
        "chase/shadow.png",
    ]
    if forecast:
        required.append("forecast.npz")
    missing = [name for name in required if not (tile / name).is_file()]
    if missing:
        hint = (
            "Omit --forecast for this scene."
            if missing == ["forecast.npz"]
            else (
                "Pass the unpacked ring-road folder from the WATOSim drive pack. "
                "See tools/watosim/README.md for setup and the offline test scene."
            )
        )
        raise ValueError(f"Scene {tile} is missing {', '.join(missing)}. {hint}")


def brand_assets():
    """Use local WATO typefaces without packaging font binaries in the wheel."""
    folder = Path(os.environ.get("WATOSIM_FONT_DIR") or Path.cwd() / ".wato-fonts")
    rules = []
    fonts = {}
    for style, weight in (("Regular", 400), ("Medium", 500), ("Bold", 700), ("Black", 900)):
        path = folder / f"StyreneA-{style}.otf"
        if path.is_file():
            url = f"/fonts/{path.name}"
            fonts[url] = path
            rules.append(
                "@font-face{font-family:'Styrene A';"
                f"src:url('{url}') format('opentype');font-weight:{weight};font-display:swap}}"
            )
    return ("\n".join(rules) + "\n").encode(), fonts


def server(sim, port, live_port=None, live_camera=False):
    from .lap import LapSession

    lap_session = LapSession(sim.tile)
    from .actor_render import mesh_bytes
    from .survey import Survey
    from .traffic_cars import NAMES, ROOT, catalog, vertex_buffer
    from .web_scene import WebScene

    assets = WebScene(sim.tile)
    survey = Survey(sim.tile, assets)
    meshes = mesh_bytes(compact=True)
    trace = []
    lock = threading.Lock()
    web = Path(__file__).with_name("web")
    faces, fonts = brand_assets()
    files = {
        "/watonomous.png": "watonomous.png",
        "/lap": "lap.html",
        "/lap.js": "lap.js",
        "/lap.css": "lap.css",
        "/lap_view.js": "lap_view.js",
        "/": "index.html",
        "/inter.woff2": "inter.woff2",
        "/wato-mark.png": "wato-mark.png",
        "/workspace.js": "workspace.js",
        "/icons.js": "icons.js",
        "/cloud.js": "cloud.js",
        "/plot.js": "plot.js",
        "/survey": "survey.html",
        "/survey.js": "survey.js",
        "/survey.css": "survey.css",
        "/view.js": "view.js",
        "/sort.js": "sort.js",
        "/vehicle.js": "vehicle.js",
        "/actors.js": "actors.js",
        "/follow.js": "follow.js",
        "/app.js": "app.js",
        "/foxglove.js": "foxglove.js",
        "/foxglove-sdk.mjs": "foxglove-sdk.mjs",
        "/foxglove-layout.json": "foxglove-layout.json",
        "/editor.js": "editor.js",
        "/placement.js": "placement.js",
        "/recording.js": "recording.js",
        "/timeline.js": "timeline.js",
        "/editor.css": "editor.css",
    }
    types = {
        "html": "text/html; charset=utf-8",
        "js": "text/javascript",
        "mjs": "text/javascript",
        "json": "application/json",
        "css": "text/css",
        "jpg": "image/jpeg",
        "png": "image/png",
        "woff2": "font/woff2",
    }

    reports = sim.tile.parent / "reports"
    pages = {
        "/dashboard": "validation13/dashboard.html",
        "/sweeps": "sweeps/inspector.html",
        "/field": "field/inspector.html",
        "/integration": "integration/index.html",
        "/evidence": "evidence/inspector.html",
        "/parity": "parity21/inspector.html",
        "/qualification": "qualification/index.html",
        "/circuit": "ring/inspector.html",
        "/futures": "branches/inspector.html",
    }
    recordings = {
        "/stack-run": ("stack20", "junction"),
        "/stack-merge": ("stack20", "merge"),
        "/stack-cycle": ("stack20", "cycle"),
        "/eve-junction": ("eve21", "junction"),
        "/eve-merge": ("eve21", "merge"),
        "/eve-cycle": ("eve21", "cycle"),
    }
    scores = {
        "/results": reports / "validation13/summary.json",
        "/results-before": reports / "validation13/before/summary.json",
        "/results-after": reports / "validation13/after/summary.json",
        "/wato-scores": reports / "stack20/junction/report.json",
        "/tile-scores": reports / "branches/ring-road/tile_scores.json",
        "/model-scores": reports / "branches/metrics.json",
        "/network": sim.tile / "ring.json",
    }

    def resources():
        # Advertise only files this tile can serve. No local paths reach the browser.
        links = [url for url, page in pages.items() if (reports / page).is_file()]
        if (sim.tile / "ring.npz").is_file():
            links.append("/lap")
        if (sim.tile / "scenes.json").is_file():
            links.append("/survey")
        runs = []
        for url, (group, scene) in recordings.items():
            directory = reports / group / scene
            if all((directory / f).is_file() for f in ("states.jsonl", "config.json")):
                runs.append(url)
        if (reports / "editor/experiment.json").is_file():
            runs.append("/example-run")
        return {
            "procedural": (sim.tile / "procedural.txt").is_file(),
            "links": links,
            "runs": runs,
            "results": all(path.is_file() for path in scores.values()),
        }

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def local(self):
            host = self.headers.get("Host")
            origin = self.headers.get("Origin")
            allowed = [f"{x}:{self.server.server_port}" for x in ("localhost", "127.0.0.1")]
            if host not in allowed or (origin and origin != "http://" + host):
                self.send_error(403)
                return False
            return True

        def reply(self, data, mime="application/json", code=200):
            if not isinstance(data, bytes):
                data = json.dumps(data, allow_nan=False, separators=(",", ":")).encode()
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            embed = ""
            if live and urlsplit(self.path).path == "/":
                embed = (
                    "; frame-src https://embed.foxglove.dev"
                    f"; connect-src 'self' ws://127.0.0.1:{live.ws.port}"
                )
            self.send_header(
                "Content-Security-Policy",
                "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data:; frame-ancestors 'none'"
                if self.path
                in (
                    "/dashboard",
                    "/circuit",
                    "/futures",
                    "/sweeps",
                    "/field",
                    "/qualification",
                    "/integration",
                    "/evidence",
                    "/parity",
                )
                else "default-src 'self'; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'; object-src 'none'"
                + embed,
            )
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if not self.local():
                return
            path = urlsplit(self.path).path
            if path == "/lap-map":
                return self.reply(lap_session.map())
            if path == "/control-token" and live:
                return self.reply({"token": live.control_token})
            if path == "/live" and live:
                with lock:
                    result = live.status()
                    if result["owner"] == "foxglove":
                        result["state"] = snapshot(sim, urlsplit(self.path).query != "cloud=0")
                return self.reply(result)
            if path in pages:
                name = pages[path]
                page = reports / name
                if page.is_file():
                    return self.reply(page.read_bytes(), types["html"])
                return self.send_error(404)
            if path == "/survey-track" or path.startswith("/survey-bin/"):
                try:
                    if path == "/survey-track":
                        return self.reply(survey.track())
                    return self.reply(survey.data(int(path[12:])), "application/octet-stream")
                except (ValueError, OSError, KeyError):
                    return self.send_error(404)
            if path in recordings:
                group, scene = recordings[path]
                root = reports / group / scene
                if not (root / "states.jsonl").is_file():
                    return self.send_error(404)
                from .stack_preview import load_preview

                history = (root / "states.jsonl").read_bytes()
                config = (root / "config.json").read_bytes()
                preview = load_preview(root, config, history)
                trace_data = b",".join(history.splitlines())
                return self.reply(
                    b'{"version":1,"config":'
                    + config
                    + b',"lidarPreview":'
                    + preview
                    + b',"states":['
                    + trace_data
                    + b"]}"
                )
            if path == "/example-run":
                path = reports / "editor/experiment.json"
                return self.reply(path.read_bytes()) if path.is_file() else self.send_error(404)
            if path == "/experiment.json":
                with lock:
                    blob = (
                        b'{"version":1,"config":'
                        + json.dumps(sim.config(), allow_nan=False).encode()
                        + b',"states":['
                        + b",".join(trace)
                        + b"]}"
                    )
                return self.reply(blob)
            if path == "/editor":
                from .conditions import WEATHER_PRESETS
                from .fleet import FLEET
                from .reactive import PRESETS, preset

                with lock:
                    data = {
                        "config": sim.config(),
                        "survey": (sim.tile / "scenes.json").is_file(),
                        "models": FLEET,
                        "presets": {n: preset(n, sim.seed) for n in PRESETS},
                        "weather_presets": WEATHER_PRESETS,
                        "lane": [
                            [float(x), float(sim.lane.spline(x)), float(sim.lane.spline(x, 1))]
                            for x in np.arange(8, 134.2, 0.2)
                        ],
                    }
                return self.reply(data)
            if path in scores:
                source = scores[path]
                return self.reply(source.read_bytes() if source.is_file() else {})
            if path == "/states.jsonl":
                with lock:
                    log = b"".join(trace)
                return self.reply(log, "application/x-ndjson")
            if path == "/fleet.json":
                return self.reply(catalog())
            if path in {f"/{m}{s}.bin" for m in NAMES for s in ("", "-far")}:
                return self.reply(
                    vertex_buffer(path[1:-4], compact=True), "application/octet-stream"
                )
            if path in {f"/{m}-atlas.jpg" for m, meta in catalog().items() if meta.get("atlas")}:
                return self.reply((ROOT / path[1:]).read_bytes(), "image/jpeg")
            if path == "/actor_meshes.json":
                return self.reply(meshes)
            if path == "/meta":
                with lock:
                    data = dict(
                        assets.meta,
                        resources=resources(),
                        live=dict(port=live.ws.port, **live.status()) if live else None,
                        physics=sim.physics,
                        forecast=sim.forecast_enabled,
                        finish=sim.finish,
                        start=sim.spawn.x,
                        state=snapshot(sim, True),
                    )
                return self.reply(data)
            if path == "/style.css":
                theme = (web / "style.css").read_bytes() + (web / "brand.css").read_bytes()
                return self.reply(faces + theme, types["css"])
            if path in fonts:
                return self.reply(fonts[path].read_bytes(), "font/otf")
            if path in files:
                name = files[path]
                return self.reply((web / name).read_bytes(), types[name.split(".")[-1]])
            if path in (
                "/surface.jpg",
                "/terrain",
                "/scene",
                "/shadow.png",
                "/eve.png",
                "/confidence",
            ):
                mime = (
                    "image/png"
                    if path == "/confidence"
                    else types.get(path.split(".")[-1], "application/octet-stream")
                )
                return self.reply(assets.get(path), mime)
            self.send_error(404)

        def do_POST(self):
            if not self.local():
                return
            if self.path not in ("/step", "/validate", "/lap-step"):
                return self.send_error(404)
            if self.headers.get_content_type() != "application/json":
                return self.send_error(415)
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 32768:
                    raise ValueError
                packet = json.loads(self.rfile.read(size))
                if not isinstance(packet, dict):
                    raise ValueError
                if self.path == "/validate":
                    from .reactive import validate_scene_file

                    return self.reply(validate_scene_file(packet))
                if self.path == "/lap-step":
                    return self.reply(lap_session.step(packet))
                with lock:
                    result = live.browser(packet) if live else step(sim, packet, trace)
            except (ValueError, TypeError, OverflowError, RecursionError) as e:
                return self.reply({"error": str(e)[:160] or "Invalid simulation request"}, code=400)
            except RuntimeError as e:
                return self.reply({"error": str(e)[:160] or "Simulation failed"}, code=500)
            return self.reply(result)

    live = None

    class SimulatorServer(ThreadingHTTPServer):
        def server_close(self):
            if self.live:
                self.live.close()
                self.live = None
            super().server_close()

    http = SimulatorServer(("127.0.0.1", port), Handler)
    http.live = None
    if live_port is not None:
        try:
            from .live import Live

            http.live = live = Live(sim, trace, lock, live_port, live_camera)
        except BaseException:
            http.server_close()
            raise
    return http


def serve(sim, port=8765, launch=True, live_port=None, live_camera=False):
    with server(sim, port, live_port, live_camera) as http:
        if http.live:
            print(f"Foxglove ready at ws://127.0.0.1:{http.live.ws.port}", flush=True)
        url = f"http://127.0.0.1:{http.server_port}/"
        print(f"WATOSim ready at {url}  •  Ctrl+C to stop", flush=True)
        if launch:
            webbrowser.open(url)
        try:
            http.serve_forever()
        except KeyboardInterrupt:
            pass
    return {"ticks": sim.tick, "travel_m": sim.distance}
