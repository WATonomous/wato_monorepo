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
"""Runs under Kit's own interpreter. No import of the host package or its pxr."""

import json
import sys
import time
import traceback
from pathlib import Path


def run(app, job, config):
    import numpy as np
    import omni.replicator.core as rep
    import omni.usd
    from pxr import Gf, UsdGeom

    context = omni.usd.get_context()
    if not context.open_stage(str(job / "scene.usdc")):
        raise RuntimeError("Kit could not open the generated USD stage")
    for _ in range(8):
        app.update()
    stage = context.get_stage()
    products = []

    def sensor(path, size, channel):
        product = rep.create.render_product(path, tuple(size))
        products.append(product)
        reader = rep.AnnotatorRegistry.get_annotator(channel)
        reader.attach([product])
        return reader

    color = {name: sensor(path, config["size"], "rgb") for name, path in config["views"].items()}
    depth = [
        sensor(path, config["depth_size"], "distance_to_image_plane") for path in config["depth"]
    ]
    rep.orchestrator.set_capture_on_play(False)
    rep.orchestrator.step(rt_subframes=8, delta_time=0.0, pause_timeline=True)
    out = job / "out"

    def position(path, pose):
        prim = stage.GetPrimAtPath(path)
        visible = UsdGeom.Imageable(prim).GetVisibilityAttr()
        if pose is None:
            visible.Set("invisible")
            return
        visible.Set("inherited")
        x, y, degrees = pose
        prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(x, y, 0))
        prim.GetAttribute("xformOp:rotateZ").Set(degrees)

    (out / "ready").touch()
    request = out / "request.json"
    last = time.monotonic()
    while not (out / "quit").exists():
        if not request.exists():
            if time.monotonic() - last > 300:
                raise TimeoutError("No request from the simulation host for five minutes")
            time.sleep(0.003)
            continue
        data = json.loads(request.read_text())
        request.unlink()
        position("/World/Ego", data["ego"])
        for key, path in config["bodies"].items():
            position(path, data["actors"].get(key))
        # Commit USD changes while paused. The simulation host owns all clocks.
        rep.orchestrator.step(rt_subframes=3, delta_time=0.0, pause_timeline=True)
        arrays = {"tick": data["tick"]}
        if data["rgb"]:
            for name, reader in color.items():
                image = np.asarray(reader.get_data())
                arrays[name] = np.ascontiguousarray(image[:, :, :3])
        if data["depth"]:
            w, h = config["depth_size"]
            arrays["depth"] = np.stack([np.asarray(a.get_data()).reshape(h, w) for a in depth])
        np.savez(out / "next.npz", **arrays)
        (out / "next.npz").replace(out / "result.npz")
        last = time.monotonic()
    for product in products:
        product.destroy()


def main():
    job = Path(sys.argv[1]).resolve()
    config = json.loads((job / "config.json").read_text())
    app = None
    try:
        from isaacsim import SimulationApp

        app = SimulationApp(
            {
                "headless": True,
                "renderer": "RayTracedLighting",
                "width": config["size"][0],
                "height": config["size"][1],
                "anti_aliasing": 0,
                "multi_gpu": False,
                "extra_args": ["--/app/asyncRendering=false"],
            }
        )
        run(app, job, config)
    except Exception:
        (job / "out" / "error").write_text(traceback.format_exc())
        raise
    finally:
        if app:
            app.close()


if __name__ == "__main__":
    main()
