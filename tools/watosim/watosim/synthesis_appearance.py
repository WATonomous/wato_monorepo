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
"""Bounded, capture-fitted correction of static splat colours."""

from pathlib import Path

import numpy as np
import torch
from torch import nn


class Appearance(nn.Module):
    def __init__(self):
        super().__init__()
        self.net = nn.Sequential(
            nn.Conv2d(5, 16, 3, padding=1, padding_mode="replicate"),
            nn.SiLU(),
            nn.Conv2d(16, 16, 3, padding=1, padding_mode="replicate"),
            nn.SiLU(),
            nn.Conv2d(16, 3, 1),
        )
        nn.init.zeros_(self.net[-1].weight)
        nn.init.zeros_(self.net[-1].bias)

    def forward(self, x):
        residual = 0.125 * torch.tanh(self.net(2 * x - 1))
        return (x[:, :3] + residual).clamp(0, 1)

    @torch.inference_mode()
    def apply_frame(self, image, a, z):
        x = np.concatenate([image, a[..., None], 1 / (1 + z[..., None] / 8)], axis=-1)
        return (
            self(torch.as_tensor(x, dtype=torch.float32).permute(2, 0, 1)[None])[0]
            .permute(1, 2, 0)
            .numpy()
        )


def load_appearance(file):
    net = Appearance()
    with np.load(Path(file), allow_pickle=False) as d:
        weights = {key: torch.from_numpy(d[key]) for key in d.files}
    if not all(torch.isfinite(w).all() for w in weights.values()):
        raise ValueError("Non-finite appearance weights")
    net.load_state_dict(weights)
    return net.eval()
