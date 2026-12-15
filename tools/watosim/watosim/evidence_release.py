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
"""Apply the frozen non-regression decision. No parameter optimization is done here."""

from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path

from .evidence import _digest


def release(model, results, tile):
    frozen = model / "frozen.json"
    policy = json.loads(frozen.read_text())
    if (
        _digest(model / "evidence.npz") != policy["evidence_sha256"]
        or _digest(tile / "field.npz") != policy["field_sha256"]
    ):
        raise ValueError("Changed expert checkpoint")
    evidence = {}
    for name, role in (("measured", "score"), ("simulated", "simulated"), ("separate", "other")):
        path = results / (name + ".json")
        if name == "separate" and not path.exists():
            continue
        d = json.loads(path.read_text())
        if d["frozen_sha256"] != _digest(frozen) or d["role"] != role:
            raise ValueError("Mismatched evaluation")
        p = d["methods"]["candidate"]
        required = ("field", d["validation_history"] + "_tuned")
        passed = True
        for k in required:
            baseline = d["methods"][k]
            passed &= p["pooled_f1"] >= baseline["pooled_f1"] and all(
                a >= b - 0.02 for a, b in zip(p["f1"], baseline["f1"], strict=True)
            )
        if d["passes"] != passed:
            raise ValueError("Inconsistent benchmark gate")
        evidence[name] = {"sha256": _digest(path), "passes": passed}
    policy["gates"] = evidence
    policy["use_for_simulation"] = all(r["passes"] for r in evidence.values())
    policy["frozen_sha256"] = _digest(frozen)
    shutil.copyfile(model / "evidence.npz", tile / "evidence.npz")
    (tile / "evidence.json").write_text(json.dumps(policy, indent=2, allow_nan=False))
    return policy["use_for_simulation"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("model", "results", "tile"):
        parser.add_argument(key, type=Path)
    print("Use candidate as primary simulation advisor", release(**vars(parser.parse_args())))
