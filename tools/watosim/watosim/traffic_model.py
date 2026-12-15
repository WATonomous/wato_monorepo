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
"""Learn a distribution over car-pair spacing from a single-sensor ROS 2 log."""

import argparse
import json
import math
from collections import defaultdict
from dataclasses import dataclass, replace
from itertools import combinations
from pathlib import Path

import numpy as np

from .evaluation import Score
from .record import write_json
from .runtime import Simulator
from .scenario import SCENARIOS, SHAPE, ProfileActor, Scenario
from .types import Body, Command, Pose

TOPIC = "/perception/detections_3D_tracked"
PAST = np.linspace(-1, 0, 6)
FUTURE = np.linspace(0.2, 1, 5)


def _pair_observations(detections):
    """All boxes share one sensor timestamp. Rigid ego motion cancels in separation."""
    cars = {}
    for detection in detections:
        if not detection.id or not detection.results:
            continue
        hypothesis = detection.results[0].hypothesis
        box = detection.bbox
        p, q = box.center.position, box.center.orientation
        if str(hypothesis.class_id) != "0" or not 2.8 <= max(box.size.x, box.size.y) <= 6.5:
            continue
        if detection.id in cars:
            raise ValueError("Duplicate track ID in one frame")
        axis = 2 * math.atan2(q.z, q.w) + (math.pi / 2 if box.size.y > box.size.x else 0.0)
        cars[detection.id] = (p.x, p.y, axis, hypothesis.score)
    for a, b in combinations(sorted(cars), 2):
        x, y, u, s = cars[a]
        xx, yy, v, ss = cars[b]
        bearing = math.atan2(yy - y, xx - x)
        gap = math.hypot(xx - x, yy - y)
        lateral = gap * max(abs(math.sin(bearing - u)), abs(math.sin(bearing - v)))
        if all(math.isfinite(z) for z in (gap, lateral, s, ss)):
            yield (a, b), (gap, lateral, min(s, ss))


def read_pairs(path):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    pairs = defaultdict(list)
    first = previous = frame = None
    count = 0
    with Path(path).open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()])
        for schema, _, _, msg in reader.iter_decoded_messages(topics=[TOPIC]):
            if schema.name != "vision_msgs/msg/Detection3DArray":
                raise ValueError("Expected vision_msgs/msg/Detection3DArray")
            stamp = msg.header.stamp
            ns = stamp.sec * 10**9 + stamp.nanosec
            if first is None:
                first, frame = ns, msg.header.frame_id
            if previous is not None and ns <= previous:
                raise ValueError("Track timestamps must increase")
            if not frame or msg.header.frame_id != frame:
                raise ValueError("Expected one sensor coordinate frame")
            for detection in msg.detections:
                item = detection.header
                if item.frame_id != frame or item.stamp.sec * 10**9 + item.stamp.nanosec != ns:
                    raise ValueError("All detections must share the array timestamp and frame")
            for pair, values in _pair_observations(msg.detections):
                pairs[pair].append(((ns - first) * 1e-9, *values))
            previous = ns
            count += 1
    if not count:
        raise ValueError(f"Missing {TOPIC}")
    return pairs, {"frames": count, "duration_s": (previous - first) * 1e-9}


@dataclass(frozen=True)
class Window:
    pair: tuple[str, str]
    time: float
    history: np.ndarray
    future: np.ndarray


def _windows(pair, rows, stride):
    """Anchor on an actual observation so history interpolation cannot see the future."""
    data = np.asarray(rows, dtype=float)
    for segment in np.split(data, np.flatnonzero(np.diff(data[:, 0]) > 0.16) + 1):
        times, gaps, lateral, confidence = segment.T
        ready = times[0] + 1
        for i, t in enumerate(times):
            if t < ready or t + 1 > times[-1]:
                continue
            past = slice(np.searchsorted(times, t - 1), i + 1)
            if np.median(confidence[past]) < 0.2 or np.median(lateral[past]) > 3.5:
                continue
            history = np.interp(t + PAST, times, gaps)
            if history.min() < 5 or history.max() > 55:
                continue
            future = np.interp(t + FUTURE, times, gaps)
            yield Window(pair, t, history, future)
            ready = t + stride


def split_windows(pairs, duration):
    """Use the final quarter for evaluation and remove any reused training IDs."""
    cutoff = 0.75 * duration
    train, candidates = [], []
    for pair, rows in sorted(pairs.items()):
        left = [row for row in rows if row[0] < cutoff]
        right = [row for row in rows if row[0] >= cutoff]
        if left:
            train.extend(_windows(pair, left, 0.25))
        if right:
            candidates.extend(_windows(pair, right, 2.01))
    seen = {track for w in train for track in w.pair}
    test = [w for w in candidates if seen.isdisjoint(w.pair)]
    if len(train) < 32 or not test:
        raise ValueError("Too few usable pairs for a disjoint fit and evaluation")
    return train, test


def _rate(history):
    # Least-squares slope, in metres per second, over the six past observations.
    t = PAST - PAST.mean()
    return history @ t / (t @ t)


def _features(history):
    rate = _rate(history)
    recent = (history[..., -1] - history[..., -3]) / 0.4
    return np.stack((history[..., -1] / 20, rate / 1.5, (recent - rate) / 1.5), axis=-1)


class GapModel:
    """Kernel regression on deviations from a linear forecast, with temporal covariance."""

    def __init__(self, windows):
        history = np.stack([w.history for w in windows])
        self.features = _features(history)
        forecast = history[:, -1:] + _rate(history)[:, None] * FUTURE
        self.residuals = np.stack([w.future for w in windows]) - forecast

    def distribution(self, history):
        history = np.asarray(history)
        if history.shape != (6,) or not np.isfinite(history).all():
            raise ValueError("Expected six finite spacing observations")
        squared = np.sum((self.features - _features(history)) ** 2, axis=1)
        idx = np.argsort(squared, kind="stable")[:32]
        weights = np.exp(-squared[idx] / max(0.01, squared[idx[-1]]))
        weights /= weights.sum()
        residual = self.residuals[idx]
        mean = weights @ residual
        centered = residual - mean
        covariance = (centered.T * weights) @ centered + np.eye(5) * 0.05**2
        return history[-1] + _rate(history) * FUTURE + mean, covariance

    def sample(self, history, rng):
        mu, cov = self.distribution(history)
        return mu + np.linalg.cholesky(cov) @ rng.standard_normal(5)


def evaluate(model, train, test):
    errors = defaultdict(list)
    covered = []
    widths = []
    for w in test:
        mu, covariance = model.distribution(w.history)
        last = w.history[-1]
        errors["constant_gap"].append(abs(last - w.future))
        errors["constant_rate"].append(abs(last + _rate(w.history) * FUTURE - w.future))
        errors["learned_mean"].append(abs(mu - w.future))
        radius = 1.644854 * np.sqrt(np.diag(covariance))
        covered.extend(abs(mu - w.future) <= radius)
        widths.extend(2 * radius)
    return {
        "train_windows": len(train),
        "train_pairs": len({w.pair for w in train}),
        "test_windows": len(test),
        "test_pairs": len({w.pair for w in test}),
        "nominal_90pct_coverage": float(np.mean(covered)),
        "mean_interval_width_m": float(np.mean(widths)),
        "errors": {
            key: {"mean_abs_m": float(np.mean(v)), "at_1s_m": float(np.mean(np.asarray(v)[:, -1]))}
            for key, v in errors.items()
        },
    }


class Follower:
    """Online simulated actor, emitting an ordinary speed profile for frozen replay."""

    def __init__(self, model, initial: Body, gap, seed):
        self.model = model
        self.rng = np.random.default_rng(seed)
        self.history = np.full(6, gap, dtype=float)
        self.actor = ProfileActor(initial, 0, 3600, ((0.0, initial.pose.speed),))

    def at(self, t):
        return self.actor.at(t)

    def react(self, tick, ego, follower):
        # Only the synthetic traffic policy sees simulator state. The planner
        # continues to observe the added car through the existing sensor path.
        self.history[:-1] = self.history[1:]
        self.history[-1] = math.hypot(ego.x - follower.x, ego.y - follower.y)
        sample = self.model.sample(self.history, self.rng)
        # On this straight road, gap rate = ego speed - follower speed.
        slope = FUTURE @ (sample - self.history[-1]) / (FUTURE @ FUTURE)
        target = np.clip(ego.speed - slope, 0, 15)
        speed = follower.speed + np.clip(target - follower.speed, -4 * 0.2, 2.5 * 0.2)
        knot = ((tick + 12) / 60, float(speed))
        self.actor = replace(self.actor, speed_profile=(*self.actor.speed_profile, knot))


def rollout(model, seed, policy, gap=16.0):
    """Simulate a fresh crossing. The seed controls traffic draws only."""
    if policy not in ("auto", "constant") or not 6 <= gap <= 35:
        raise ValueError("Choose auto or constant and an initial spacing of 6–35 m")
    scene = Scenario.load("crossing")
    initial = Pose(scene.ego.x - gap, scene.ego.y, 0.0, scene.ego.speed)
    follower = Follower(model, Body("follower", "car", initial, *SHAPE["car"]), gap, seed)
    scene = replace(scene, actors=(*scene.actors, follower))
    score = Score(scene)
    external = (lambda _: Command(scene.cruise, 0)) if policy == "constant" else None
    for frame in Simulator(scene).frames(external):
        score.add(frame)
        if frame.tick % 12 == 0 and frame.tick < round(scene.duration * 60):
            follower.react(frame.tick, frame.ego, frame.bodies[-1].pose)
    # Save a synthetic replay input, never a training track or model checkpoint.
    case = json.loads((SCENARIOS / "crossing.json").read_text())
    case["name"] = f"follower-{policy}-{seed}"
    case["actors"].append(
        {
            "id": "follower",
            "kind": "car",
            "s": case["ego"]["s"] - gap,
            "speed": scene.ego.speed,
            "speed_profile": follower.actor.speed_profile,
        }
    )
    return case, score.result()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mcap", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--samples", type=int, default=1, help="paired synthetic cases")
    parser.add_argument("--seed", type=int, default=37)
    parser.add_argument("--gap", type=float, default=16, help="initial centre separation in metres")
    args = parser.parse_args()
    if args.samples < 0 or args.seed < 0 or not 6 <= args.gap <= 35:
        parser.error("Expected nonnegative seed and samples, with gap in [6,35]")
    if args.out.exists() and any(args.out.iterdir()):
        parser.error("Choose a new or empty output directory")
    pairs, report = read_pairs(args.mcap)
    train, test = split_windows(pairs, report["duration_s"])
    model = GapModel(train)
    report.update(evaluate(model, train, test))
    args.out.mkdir(parents=True, exist_ok=True)
    write_json(args.out / "evaluation.json", report)
    print(json.dumps(report, indent=2))
    for seed in range(args.seed, args.seed + args.samples):
        for policy in ("auto", "constant"):
            case, scores = rollout(model, seed, policy, args.gap)
            path = args.out / case["name"]
            write_json(path.with_suffix(".json"), case)
            write_json(path.with_suffix(".metrics.json"), scores)


if __name__ == "__main__":
    main()
