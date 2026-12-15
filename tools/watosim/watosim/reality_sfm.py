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
"""Estimate camera poses and sparse structure with COLMAP's global mapper."""

import argparse
from pathlib import Path


def solve(root):
    import pycolmap as pc

    out = root / "sparse"
    out.mkdir(exist_ok=True)
    o = pc.GlobalPipelineOptions(num_threads=7, random_seed=29, multiple_models=False)
    o.mapper.bundle_adjustment.refine_focal_length = False
    o.mapper.bundle_adjustment.refine_extra_params = False
    o.mapper.bundle_adjustment.ceres.use_gpu = False
    o.mapper.ba_num_iterations = 3
    o.mapper.min_tri_angle_deg = 1.25
    o.mapper.skip_retriangulation = True
    models = pc.global_mapping(root / "sift.db", root / "images", out, o)
    if not models:
        raise ValueError("No usable reconstruction")
    print(models[0].summary())


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    solve(p.parse_args().root.resolve())
