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
"""Optional Eclipse SUMO worker. Only the other traffic is read back."""

import math
import shutil
import subprocess
import time
from dataclasses import replace
from itertools import pairwise
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

from .types import XY, Body, Pose


class SumoTraffic:
    """One private TraCI session per finite, single-lane straight corridor."""

    def __init__(self, centerline: tuple[XY, ...], ego: Pose, actors: tuple[Body, ...], seed: int):
        if len(centerline) < 2 or math.dist(centerline[0], centerline[-1]) < 5:
            raise ValueError("SUMO needs a straight corridor at least 5 m long")
        self._start, self._end = centerline[0], centerline[-1]
        self._length = math.dist(self._start, self._end)
        self._dx, self._dy = (
            (b - a) / self._length for a, b in zip(self._start, self._end, strict=False)
        )
        if not math.isclose(
            sum(math.dist(a, b) for a, b in pairwise(centerline)),
            self._length,
            abs_tol=1e-6,
        ):
            raise ValueError("SUMO only supports a straight, one-way centerline")
        if any(b.kind != "car" for b in actors) or len({b.id for b in actors}) != len(actors):
            raise ValueError("SUMO actors must be cars with unique IDs")
        self._ego = Body("ego", "car", ego, 4.2, 1.8, 1.5)
        self._actors = {f"car{i}": b for i, b in enumerate(actors)}
        self._seed = seed
        self._conn = self._proc = self._tmp = None

    def _front(self, p: Pose, length: float) -> float:
        x, y = p.x - self._start[0], p.y - self._start[1]
        s = x * self._dx + y * self._dy + length / 2
        if not (
            0 <= s < self._length
            and abs(x * self._dy - y * self._dx) < 1.6
            and math.cos(p.yaw) * self._dx + math.sin(p.yaw) * self._dy > 0.95
            and math.isfinite(p.speed)
            and p.speed >= 0
        ):
            raise ValueError("SUMO expects forward traffic within the single straight lane")
        return s

    def _write_inputs(self, folder: Path) -> None:
        nodes = ET.Element("nodes")
        for name, (x, y) in zip(("a", "b"), (self._start, self._end), strict=False):
            ET.SubElement(nodes, "node", id=name, x=str(x), y=str(y))
        ET.ElementTree(nodes).write(folder / "road.nod.xml")
        (folder / "road.edg.xml").write_text(
            '<edges><edge id="road" from="a" to="b" numLanes="1" speed="13.9" '
            'spreadType="center"/></edges>',
            encoding="utf-8",
        )
        subprocess.run(
            [
                "netconvert",
                "-n",
                "road.nod.xml",
                "-e",
                "road.edg.xml",
                "--offset.disable-normalization",
                "-o",
                "road.net.xml",
            ],
            cwd=folder,
            check=True,
            stdout=subprocess.DEVNULL,
            timeout=120,
        )

        routes = ET.Element("routes")
        cars = {"ego": self._ego, **self._actors}
        positions = {key: self._front(b.pose, b.length) for key, b in cars.items()}
        for key, b in cars.items():
            ET.SubElement(
                routes,
                "vType",
                id="type_" + key,
                length=str(b.length),
                width=str(b.width),
                height=str(b.height),
                sigma="0",
                speedDev="0",
            )
        ET.SubElement(routes, "route", id="through", edges="road")
        for key in sorted(cars, key=positions.get, reverse=True):
            ET.SubElement(
                routes,
                "vehicle",
                id=key,
                type="type_" + key,
                route="through",
                depart="0",
                departPos=str(positions[key]),
                departSpeed=str(cars[key].pose.speed),
            )
        ET.ElementTree(routes).write(folder / "traffic.rou.xml")

    def __enter__(self):
        try:
            import traci
            from sumolib.miscutils import getFreeSocketPort
        except ImportError as exc:
            raise RuntimeError("Install the SUMO extra (see docs/integrations.md)") from exc
        if not all(shutil.which(name) for name in ("netconvert", "sumo")):
            raise RuntimeError("Activate the SUMO environment so sumo and netconvert are on PATH")
        if self._conn is not None:
            raise RuntimeError("SUMO worker already running")
        self._tmp = TemporaryDirectory(prefix="watosim-sumo-")
        try:
            folder = Path(self._tmp.name)
            self._write_inputs(folder)
            port = getFreeSocketPort()
            if port is None:
                raise RuntimeError("No free TraCI port")
            self._proc = subprocess.Popen(
                [
                    "sumo",
                    "-n",
                    "road.net.xml",
                    "-r",
                    "traffic.rou.xml",
                    "--step-length",
                    "0.001",
                    "--seed",
                    str(self._seed),
                    "--time-to-teleport",
                    "-1",
                    "--collision.action",
                    "warn",
                    "--remote-port",
                    str(port),
                    "--no-step-log",
                ],
                cwd=folder,
                stdout=subprocess.DEVNULL,
            )
            # No global traci.start / traci.switch state. Workers can run concurrently.
            deadline = time.monotonic() + 120
            while True:
                try:
                    self._conn = traci.connect(
                        port, host="127.0.0.1", numRetries=0, proc=self._proc
                    )
                    break
                except (traci.FatalTraCIError, traci.TraCIException):
                    if self._proc.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError(
                            "Could not start SUMO on its private TraCI port"
                        ) from None
                    time.sleep(0.05)
            self._conn.simulationStep()  # inserted vehicles define WATOSim t=0
            self._start_ms = round(self._conn.simulation.getTime() * 1000)
            self._tick = 0
            self._last_ms = self._start_ms
            if set(self._conn.vehicle.getIDList()) != {"ego", *self._actors}:
                raise ValueError("SUMO could not insert all cars. Check starting gaps and speeds.")
            self._conn.vehicle.setSpeedMode("ego", 0)  # externally driven proxy only
            return self
        except BaseException:
            self.close()
            raise

    def step(self, ego: Pose) -> tuple[Body, ...]:
        """Advance to the next 60 Hz boundary using the newly integrated ego pose."""
        if self._conn is None:
            raise RuntimeError("Use SumoTraffic inside a with block")
        s = self._front(ego, self._ego.length)
        self._tick += 1
        # Round absolute boundaries to ms, avoiding a 17 ms per-tick drift.
        target_ms = self._start_ms + (1000 * self._tick + 30) // 60
        v = self._conn.vehicle
        v.slowDown("ego", ego.speed, (target_ms - self._last_ms) / 1000)
        self._last_ms = target_ms
        self._conn.simulationStep((target_ms - 1) / 1000)
        # moveToXY overrides only one internal step. Apply it on the last ms.
        v.moveToXY(
            "ego",
            "road",
            0,
            self._start[0] + s * self._dx,
            self._start[1] + s * self._dy,
            angle=(90 - math.degrees(ego.yaw)) % 360,
            keepRoute=1,
        )
        self._conn.simulationStep()
        v.setPreviousSpeed("ego", ego.speed)
        live = set(v.getIDList())
        result = []
        for key, body in self._actors.items():
            if key in live:
                x, y = v.getPosition(key)  # SUMO reports front bumper in ENU
                yaw = math.radians(90 - v.getAngle(key))
                pose = Pose(
                    x - math.cos(yaw) * body.length / 2,
                    y - math.sin(yaw) * body.length / 2,
                    math.atan2(math.sin(yaw), math.cos(yaw)),
                    v.getSpeed(key),
                )
                result.append(replace(body, pose=pose))
        return tuple(result)

    def close(self) -> None:
        try:
            if self._conn is not None:
                self._conn.close(wait=False)
        finally:
            self._conn = None
            if self._proc is not None:
                try:
                    self._proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    self._proc.kill()
                    self._proc.wait()
                self._proc = None
            if self._tmp is not None:
                self._tmp.cleanup()
                self._tmp = None

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()
