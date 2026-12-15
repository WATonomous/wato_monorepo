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
"""CPU Gaussian renderer for live sensor previews and reproducible offline comparisons."""

import ctypes
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

from .splats import GaussianCloud


class PreviewScene:
    """CPU projection of the tile's spherical-harmonic DC component."""

    device = "cpu"

    def __init__(self, ply, directory):
        lib = directory / "draw.so"
        flag = "-dynamiclib" if sys.platform == "darwin" else "-shared"
        subprocess.run(
            [
                os.environ.get("CXX", "c++"),
                "-std=c++17",
                "-O3",
                "-ffast-math",
                "-fPIC",
                flag,
                str(Path(__file__).parent / "native" / "preview_splats.cpp"),
                "-o",
                str(lib),
            ],
            check=True,
        )
        self.lib = ctypes.CDLL(str(lib))
        pf = np.ctypeslib.ndpointer(dtype=np.float32, flags="C_CONTIGUOUS")
        i = ctypes.c_int
        self.lib.draw.argtypes = [pf, i, pf, pf, i, i, pf]
        self.lib.draw.restype = None
        self.lib.draw_layers.argtypes = [pf, i, pf, pf, i, i, pf, pf, pf]
        self.lib.draw_layers.restype = None
        g = GaussianCloud.read(ply)
        self.p = np.ascontiguousarray(
            np.column_stack([g.means, g.opacity, g.covariance.reshape(-1, 9), g.rgb / 255]), "f"
        )

    def raster(self, c2w, K, width, height):
        """Return a NumPy raster of premultiplied RGB, opacity and optical depth."""
        if (
            np.shape(c2w) != (4, 4)
            or np.shape(K) != (3, 3)
            or not np.isfinite(c2w).all()
            or not np.isfinite(K).all()
        ):
            raise ValueError("Invalid preview camera")
        out = np.zeros((height, width, 5), np.float32)
        self.lib.draw(
            self.p,
            len(self.p),
            np.ascontiguousarray(c2w, "f"),
            np.ascontiguousarray(K, "f"),
            width,
            height,
            out,
        )
        return out

    def render(self, c2w, K, width, height):
        import torch

        t = torch.from_numpy(self.raster(c2w, K, width, height))
        return t[:, :, :3], t[:, :, 3:4], t[:, :, 4]

    def layers(self, c2w, K, gate):
        """Return the static raster plus four premultiplied RGB, alpha and depth sums.

        Each optical Z gate terminates one of four mesh rays. A zero gate means no
        intersection. All four rays share the same pixel-centre Gaussian footprint.
        """
        if (
            np.shape(c2w) != (4, 4)
            or np.shape(K) != (3, 3)
            or not np.isfinite(c2w).all()
            or not np.isfinite(K).all()
        ):
            raise ValueError("Invalid preview camera")
        gate = np.ascontiguousarray(gate, "f")
        if (
            gate.ndim != 3
            or gate.shape[2] != 4
            or not gate.size
            or gate.size > 64_000_000
            or not np.isfinite(gate).all()
            or gate.min() < 0
        ):
            raise ValueError("Expected four finite nonnegative optical depths per pixel")
        h, w, _ = gate.shape
        out = np.zeros((h, w, 5), np.float32)
        prefix = np.zeros((h, w, 4, 5), np.float32)
        self.lib.draw_layers(
            self.p,
            len(self.p),
            np.ascontiguousarray(c2w, "f"),
            np.ascontiguousarray(K, "f"),
            w,
            h,
            out,
            gate,
            prefix,
        )
        return out, prefix
