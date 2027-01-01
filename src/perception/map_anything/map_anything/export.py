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
"""MapAnything split into the three graphs the C++ server runs as TensorRT engines (offline only).

* ``RaysGraph``: ray directions of one camera -> their encoding. Constant per camera, so the server
  runs it once per camera and keeps the result.
* ``EncoderGraph``: normalized images -> DINOv2 features and the class token, one batch item per
  image. The server encodes each frame set once and reuses it in the next request.
* ``CoreGraph``: the encoded views of every image of a request (plus optional lidar depth) ->
  every camera's pose in the first camera's frame, metric.

``CoreGraph`` is a batched rewrite of upstream's fusion, alternating-attention transformer and pose
/ scale heads: upstream takes a Python list of views, which fixes the number of views when the graph
is exported. Here every view is one batch item, so one engine serves any number of views. It only
computes what the pose needs (no dense head). ``check_core_against_upstream`` verifies it.

Upstream runs the image encoder and the transformer under bf16 autocast (matrix products in bf16,
residual stream, norms and softmax in fp32) and everything else in fp32. The graphs run the same
regions under autocast, so the exported graph carries upstream's casts.
"""

from typing import Tuple

import torch
from torch import nn

PATCH = 14


def load_for_export(checkpoint: str, device: str = "cuda"):
    """The upstream model (fp32 weights, eval mode)."""
    from mapanything.models import MapAnything

    return MapAnything.from_pretrained(checkpoint).to(device).eval()


def _bf16_autocast():
    return torch.autocast("cuda", dtype=torch.bfloat16)


# DINOv2 image normalization (ImageNet mean / std), RGB in [0, 1]
IMAGE_MEAN = (0.485, 0.456, 0.406)
IMAGE_STD = (0.229, 0.224, 0.225)


def crop_box(intrinsics, image_hw, crop_bottom: int, model_hw):
    """The region of an image the model sees: (left, top, width, height) in pixels.

    The largest box of the model's aspect ratio centred on the principal point (MapAnything's
    poses assume a centred principal point, see model.centred_view) that leaves out the bottom
    ``crop_bottom`` rows (the car's own roof rack). The C++ server computes the same box.
    """
    height, width = image_hw
    model_h, model_w = model_hw
    cx, cy = float(intrinsics[0][2]), float(intrinsics[1][2])
    half_w = min(cx, width - cx)
    half_h = min(cy, height - crop_bottom - cy)
    if half_w <= 0 or half_h <= 0:
        raise ValueError("the principal point is outside the image that would remain")
    if half_w / half_h > model_w / model_h:
        half_w = half_h * model_w / model_h
    else:
        half_h = half_w * model_h / model_w
    left, top = int(round(cx - half_w)), int(round(cy - half_h))
    return left, top, int(round(2 * half_w)), int(round(2 * half_h))


def model_intrinsics(intrinsics, box, model_hw):
    """Intrinsics of the model input made from ``box`` of an image with ``intrinsics``."""
    left, top, box_w, box_h = box
    model_h, model_w = model_hw
    sx, sy = model_w / box_w, model_h / box_h
    out = torch.zeros(3, 3, dtype=torch.float64)
    out[0, 0], out[1, 1] = float(intrinsics[0][0]) * sx, float(intrinsics[1][1]) * sy
    out[0, 2], out[1, 2] = (
        (float(intrinsics[0][2]) - left) * sx,
        (float(intrinsics[1][2]) - top) * sy,
    )
    out[2, 2] = 1.0
    return out


def model_image(rgb: torch.Tensor, box, model_hw) -> torch.Tensor:
    """(3, H, W) normalized model input from an (h, w, 3) uint8 RGB image: crop ``box``, resize
    with an antialiased bicubic filter, normalize. The C++ server's CUDA kernel computes the same
    (up to rounding)."""
    left, top, box_w, box_h = box
    patch = (
        rgb[top : top + box_h, left : left + box_w].permute(2, 0, 1)[None].float()
        / 255.0
    )
    patch = torch.nn.functional.interpolate(
        patch, size=model_hw, mode="bicubic", antialias=True, align_corners=False
    ).clamp(0, 1)[0]
    mean = torch.tensor(IMAGE_MEAN, device=patch.device)[:, None, None]
    std = torch.tensor(IMAGE_STD, device=patch.device)[:, None, None]
    return (patch - mean) / std


def lidar_depth(
    points, intrinsics, box, model_hw, min_depth=0.5, max_depth=80.0
) -> torch.Tensor:
    """(H, W) depth along each model pixel's ray, 0 where unknown, from points (N, 3) in the
    camera's optical frame at the image's time.

    As upstream's preprocessing does with a depth map: the points are projected into the cropped
    image at its own resolution (nearest point wins, as depth.sparse_depth), that map is resized to
    the model's size with nearest-neighbour sampling, and z is turned into distance along the ray
    of the model pixel. The C++ server computes the same.
    """
    left, top, box_w, box_h = box
    model_h, model_w = model_hw
    pts = torch.as_tensor(points, dtype=torch.float64).reshape(-1, 3)
    z = pts[:, 2]
    ok = torch.isfinite(pts).all(dim=1) & (z > min_depth) & (z < max_depth)
    pts, z = pts[ok], z[ok]
    fx, fy, cx, cy = (
        float(intrinsics[0][0]),
        float(intrinsics[1][1]),
        float(intrinsics[0][2]),
        float(intrinsics[1][2]),
    )
    u = torch.floor(fx * pts[:, 0] / z + cx).long() - left
    v = torch.floor(fy * pts[:, 1] / z + cy).long() - top
    inside = (u >= 0) & (u < box_w) & (v >= 0) & (v < box_h)
    u, v, z = u[inside], v[inside], z[inside]
    crop = torch.zeros(box_h, box_w, dtype=torch.float64)
    order = torch.argsort(-z)  # farthest first, so the nearest is written last
    crop[v[order], u[order]] = z[order]
    rows = torch.floor(
        torch.arange(model_h, dtype=torch.float64) * box_h / model_h
    ).long()
    cols = torch.floor(
        torch.arange(model_w, dtype=torch.float64) * box_w / model_w
    ).long()
    depth_z = crop[rows][:, cols]
    k = model_intrinsics(intrinsics, box, model_hw)
    rays = ray_directions(k[None].float(), model_h, model_w)[0].double()
    return (depth_z * (1.0 / rays[2])).float() * (depth_z > 0)


def ray_directions(intrinsics: torch.Tensor, height: int, width: int) -> torch.Tensor:
    """(B, 3, H, W) unit ray directions of pinhole cameras (B, 3, 3), as upstream: pixel (u, v) is
    at integer coordinates (no half-pixel offset)."""
    v, u = torch.meshgrid(
        torch.arange(height, device=intrinsics.device, dtype=torch.float32),
        torch.arange(width, device=intrinsics.device, dtype=torch.float32),
        indexing="ij",
    )
    fx, fy = intrinsics[:, 0, 0, None, None], intrinsics[:, 1, 1, None, None]
    cx, cy = intrinsics[:, 0, 2, None, None], intrinsics[:, 1, 2, None, None]
    rays = torch.stack(((u - cx) / fx, (v - cy) / fy, torch.ones_like(u - cx)), dim=1)
    return rays / rays.norm(dim=1, keepdim=True)


class RaysGraph(nn.Module):
    """rays (B, 3, H, W) float32 -> ray_features (B, C, H/14, W/14) float32."""

    def __init__(self, model):
        super().__init__()
        self.encoder = model.ray_dirs_encoder

    def forward(self, rays):
        from uniception.models.encoders.base import ViTEncoderNonImageInput

        return self.encoder(ViTEncoderNonImageInput(data=rays)).features


class EncoderGraph(nn.Module):
    """images (B, 3, H, W) float32, DINOv2-normalized -> features (B, C, h, w), cls (B, C, 1)."""

    def __init__(self, model):
        super().__init__()
        self.encoder = model.encoder

    def forward(self, images):
        from uniception.models.encoders.base import ViTEncoderInput

        with _bf16_autocast():
            out = self.encoder(ViTEncoderInput(image=images, data_norm_type="dinov2"))
        return out.features.float(), out.registers.float()


class CoreGraph(nn.Module):
    """Poses of V views from their encodings.

    Inputs (V = number of images in the request, view 0 is the reference frame):
      features (V, C, h, w), cls (V, C, 1): EncoderGraph outputs
      ray_features (V, C, h, w): RaysGraph output of each view's camera
      depth (V, 1, H, W): metric depth along each pixel's ray, 0 where unknown
      depth_mask (V,): 1 for views whose depth is used, 0 otherwise
    Outputs:
      translations (V, 3) metres, quaternions (V, 4) x, y, z, w: camera-to-world (OpenCV camera
      axes) in view 0's frame.
    """

    def __init__(self, model, image_hw: Tuple[int, int]):
        super().__init__()
        info = model.info_sharing
        if (
            info.use_pe_for_non_reference_views
            or info.custom_positional_encoding is not None
        ):
            raise ValueError(
                "this checkpoint's transformer options are not supported by CoreGraph"
            )
        self.image_hw = image_hw
        self.depth_encoder = model.depth_encoder
        self.depth_scale_encoder = model.depth_scale_encoder
        self.fusion_norm = model.fusion_norm_layer
        self.proj_embed = info.proj_embed
        self.blocks = info.self_attention_blocks
        self.norm = info.norm
        self.distinguish_ref = info.distinguish_ref_and_non_ref_views
        self.register_buffer(
            "ref_view_pe", info.view_pos_table[0].detach().clone().float()
        )
        self.register_buffer("scale_token", model.scale_token.detach().clone().float())
        self.pose_head, self.pose_adaptor = model.pose_head, model.pose_adaptor
        self.scale_head, self.scale_adaptor = model.scale_head, model.scale_adaptor

    def forward(self, features, cls, ray_features, depth, depth_mask):
        from uniception.models.encoders.base import ViTEncoderNonImageInput
        from uniception.models.encoders.base import EncoderGlobalRepInput
        from uniception.models.prediction_heads.base import (
            AdaptorInput,
            PredictionHeadInput,
            PredictionHeadTokenInput,
        )

        views, channels, h, w = features.shape
        # ---- optional depth (upstream _encode_and_fuse_depths, metric scale) ----
        valid = (depth > 0).float()
        norm_factor = (depth * valid).sum(dim=(1, 2, 3)) / (
            valid.sum(dim=(1, 2, 3)) + 1e-8
        )
        norm_factor = norm_factor.clamp(min=1e-8)
        # apply_log_to_norm on a 1-channel map: d / |d| * log1p(|d|) = log1p(d) for d >= 0
        log_depth = torch.log1p(depth / norm_factor[:, None, None, None])
        mask = depth_mask.float()
        depth_features = self.depth_encoder(
            ViTEncoderNonImageInput(data=log_depth)
        ).features
        scale_features = self.depth_scale_encoder(
            EncoderGlobalRepInput(data=torch.log(norm_factor + 1e-8)[:, None])
        ).features
        fused = (
            features
            + ray_features
            + depth_features * mask[:, None, None, None]
            + (scale_features * mask[:, None])[:, :, None, None]
        )
        fused = self.fusion_norm(fused.permute(0, 2, 3, 1)).permute(0, 3, 1, 2)

        # ---- alternating-attention transformer, one batch item per view ----
        with _bf16_autocast():
            tokens = torch.cat((fused.reshape(views, channels, h * w), cls), dim=2)
            tokens = self.proj_embed(tokens.permute(0, 2, 1))  # (V, T, D)
            per_view = tokens.shape[1]
            dim = tokens.shape[2]
            if self.distinguish_ref:
                is_ref = (torch.arange(views, device=tokens.device) == 0).float()
                tokens = tokens + self.ref_view_pe * is_ref[:, None, None]
            scale = self.proj_embed(self.scale_token.reshape(1, 1, -1))
            x = torch.cat((tokens.reshape(1, views * per_view, dim), scale), dim=1)
            for depth_idx, block in enumerate(self.blocks):
                if depth_idx % 2 == 0:  # global: all views and the scale token
                    x = block(x)
                else:  # frame: each view on its own, the scale token waits
                    body = block(x[:, :-1].reshape(views, per_view, dim))
                    x = torch.cat(
                        (body.reshape(1, views * per_view, dim), x[:, -1:]), dim=1
                    )
            x = self.norm(x)

        # ---- pose and metric scale heads (fp32) ----
        body = x[:, :-1].reshape(views, per_view, dim)[:, : h * w].float()
        spatial = body.permute(0, 2, 1).reshape(views, dim, h, w)
        pose = self.pose_head(PredictionHeadInput(last_feature=spatial))
        pose = self.pose_adaptor(
            AdaptorInput(
                adaptor_feature=pose.decoded_channels, output_shape_hw=self.image_hw
            )
        ).value
        scale_token = x[:, -1:].permute(0, 2, 1).float()  # (1, D, 1)
        metric = self.scale_head(PredictionHeadTokenInput(last_feature=scale_token))
        metric = self.scale_adaptor(
            AdaptorInput(
                adaptor_feature=metric.decoded_channels, output_shape_hw=self.image_hw
            )
        ).value.reshape(1, 1)
        translations, quaternions = pose.split([3, 4], dim=-1)
        return translations * metric, quaternions
