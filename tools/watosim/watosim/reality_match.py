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
"""Match temporal and overlapping panoramic views for metric outdoor reconstruction."""

import argparse
import json
from pathlib import Path

import numpy as np


def match(root):
    import pycolmap as pc

    images = root / "images"
    db = root / "sift.db"
    rows = json.loads((root / "capture.json").read_text())
    byname = {r["name"]: r for r in rows}
    names = sorted(n for n in byname if n.startswith("nn/") or int(Path(n).stem) % 2 == 1)
    options = pc.FeatureExtractionOptions(num_threads=6)
    options.sift.first_octave = 0
    options.sift.max_num_features = 2200
    pc.extract_features(
        db,
        images,
        image_names=names,
        camera_mode=pc.CameraMode.PER_FOLDER,
        reader_options=pc.ImageReaderOptions(camera_model="PINHOLE"),
        extraction_options=options,
        device=pc.Device.cpu,
    )
    with pc.Database.open(db) as conn:
        for cam in conn.read_all_cameras():
            name = next(im.name for im in conn.read_all_images() if im.camera_id == cam.camera_id)
            k = np.array(byname[name]["K"])
            cam.params = [k[0, 0], k[1, 1], k[0, 2], k[1, 2]]
            cam.has_prior_focal_length = True
            conn.update_camera(cam)
    pairs = []
    for c in {s.split("/")[0] for s in names}:
        seq = [n for n in names if n.startswith(c + "/")]
        for i, n in enumerate(seq):
            for j in (1, 2, 4, 7):
                if i + j < len(seq):
                    pairs.append((n, seq[i + j]))
            if c in ("nw", "ne"):
                for dt in (0, 0.32, 0.75, 1.45):
                    t = byname[n]["t"] - dt
                    a = min(
                        (f for f in names if f.startswith("nn/")),
                        key=lambda f: abs(byname[f]["t"] - t),
                    )
                    if abs(byname[a]["t"] - t) < 0.1:
                        pairs.append((n, a))
    (root / "pairs.txt").write_text("".join(f"{a} {b}\n" for a, b in pairs))
    po = pc.ImportedPairingOptions(match_list_path=root / "pairs.txt", block_size=100)
    mo = pc.FeatureMatchingOptions(num_threads=7)
    pc.match_image_pairs(db, pairing_options=po, matching_options=mo, device=pc.Device.cpu)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    match(p.parse_args().root.resolve())
