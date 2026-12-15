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
"""Single-writer, simulation-time event loop. Consumers can stream frames without buffering."""

from collections import deque
from collections.abc import Callable, Iterator
from contextlib import ExitStack
from dataclasses import dataclass

from .autonomy import Planner, control
from .dynamics import BRAKE, TICK_HZ, Vehicle, propagate, stamp
from .perception import LocalWorld
from .scenario import Scenario
from .sensing import Lidar
from .types import Command, Frame, Imu


@dataclass(frozen=True)
class Options:
    native: str | None = None
    cameras: tuple[str, ...] = ()
    fps: int = 5
    size: tuple[int, int] = (320, 180)
    splats: str | None = None
    # Impairment windows in simulation seconds. Useful for regression tests.
    dropout: tuple[float, float] | None = None
    cautious: bool = False
    physics: str = "bicycle"
    renderer: str = "cpu"
    lidar: str = "analytic"
    splat_anchor: str | None = None


class Simulator:
    def __init__(self, scenario: Scenario, options: Options | None = None):
        if options is None:
            options = Options()
        self.scenario = scenario
        self.options = options
        if not 1 <= options.fps <= 60 or 60 % options.fps:
            raise ValueError("Camera FPS must divide 60")
        if options.splat_anchor and not options.splats:
            raise ValueError("--splat-anchor requires --splats")
        if options.splats and not options.cameras:
            raise ValueError("Choose a camera to render splats")
        self.world = LocalWorld()
        self.capture_pose = None
        if options.physics not in ("bicycle", "chrono"):
            raise ValueError("Unknown physics backend")
        if options.renderer not in ("cpu", "isaac") or options.lidar not in (
            "analytic",
            "isaac-depth",
        ):
            raise ValueError("Unknown sensor backend")
        if options.renderer == "isaac" and (not options.cameras or options.splats):
            raise ValueError("Isaac needs --views and a USD scene without CPU --splats")
        if options.lidar == "isaac-depth" and options.native:
            raise ValueError("Choose one LiDAR backend")
        if options.physics == "chrono":
            from .chrono_vehicle import ChronoVehicle

            self.vehicle = ChronoVehicle(scenario.ego)
        else:
            self.vehicle = Vehicle(scenario.ego)
        self.lidar = Lidar(scenario.seed, options.native)
        self.rig = None
        if options.cameras:
            from .render import VIEWS, CameraRig, align_recording

            if any(c not in VIEWS + ("chase",) for c in options.cameras):
                raise ValueError("Unknown camera view")
            anchor = (
                align_recording(options.splat_anchor, scenario.ego)
                if options.splat_anchor
                else None
            )
            self.rig = CameraRig(options.splats, *options.size, world_from_ply=anchor)
        self._started = False

    def frames(self, external: Callable[[int], Command | None] | None = None) -> Iterator[Frame]:
        """external(tick) replaces internal commands. None means no fresh command.

        An external controller sees the previous output frame before the next call.
        A live responder can therefore never react before an observation was delivered.
        """
        if self._started:
            raise RuntimeError("Construct a fresh Simulator for each run")
        self._started = True
        s = self.scenario
        options = self.options
        vehicle = self.vehicle
        estimate = s.ego
        imu = Imu(0.0, 0.0)
        planner = Planner(s.route, s.cruise, cautious=options.cautious)
        pending = deque()
        requested = BRAKE
        with ExitStack() as stack:
            worker = None
            if options.renderer == "isaac" or options.lidar == "isaac-depth":
                from .isaac import IsaacWorker

                worker = stack.enter_context(IsaacWorker(s, options))
            traffic = None
            bodies = tuple(a.at(0.0) for a in s.actors)
            if s.traffic == "sumo":
                from .sumo import SumoTraffic

                traffic = stack.enter_context(SumoTraffic(s.route.points, s.ego, bodies, s.seed))
            final = round(s.duration * TICK_HZ)
            for tick in range(final + 1):
                t = tick / TICK_HZ
                ns = stamp(tick)
                if tick:
                    imu = vehicle.step()
                    estimate = propagate(estimate, imu, 1 / TICK_HZ)
                    bodies = (
                        traffic.step(vehicle.pose) if traffic else tuple(a.at(t) for a in s.actors)
                    )
                lidar_due = tick % 4 == 0 and not (
                    options.dropout and options.dropout[0] <= t < options.dropout[1]
                )
                image_due = bool(self.rig and tick % (60 // options.fps) == 0)
                images = {}
                rtx_due = lidar_due and options.lidar == "isaac-depth"
                rgb_due = image_due and options.renderer == "isaac"
                if worker and (rtx_due or rgb_due):
                    images, depth = worker.capture(tick, vehicle.pose, bodies, rgb_due, rtx_due)
                if lidar_due:
                    if rtx_due:
                        from .isaac import scan_depth

                        hit = scan_depth(self.lidar, depth, ns)
                    else:
                        hit = self.lidar.capture(vehicle.pose, bodies, ns)
                    pending.append((tick + s.delay_ticks, hit, estimate))
                scan = None
                if pending and pending[0][0] == tick:
                    _, scan, self.capture_pose = pending.popleft()
                    self.world.observe(scan, self.capture_pose)
                if tick % 2 == 0:
                    plan = planner.plan(estimate, self.world, t)
                if external is not None:
                    new = external(tick)
                else:
                    new = control(estimate, plan, requested) if tick % 3 == 0 else None
                self.submitted = new is not None
                if new is not None:
                    requested = new
                    vehicle.submit(new, ns)
                elif external is not None and vehicle.expired:
                    requested = BRAKE
                if image_due and not rgb_due:
                    images = self.rig.capture(
                        vehicle.pose, bodies, s.route.points, options.cameras, path=plan.path
                    )
                yield Frame(
                    tick,
                    ns,
                    vehicle.pose,
                    bodies,
                    scan,
                    imu,
                    estimate,
                    self.world.tracks(t),
                    plan,
                    requested,
                    images,
                )
