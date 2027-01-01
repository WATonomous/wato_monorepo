#!/usr/bin/env python3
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
"""Export MapAnything to the ONNX graphs the C++ map_anything server runs (offline).

Writes into --out:
  rays.onnx     ray directions of one camera -> their encoding (dynamic batch)
  encoder.onnx  normalized images -> DINOv2 features + class token (dynamic batch)
  core.onnx     encoded views (+ optional lidar depth) -> camera poses (dynamic number of views)
  export.json   what the server must know: image size, checkpoint, precision

The server builds a TensorRT engine from each graph on the GPU it runs on (first start only; the
engines are cached next to the graphs). With --calib-bag, the encoder and the core get FP8
quantize/dequantize nodes before every linear layer and around the core's attention, with
activation ranges recorded on real images of that bag (see map_anything/quantize.py).

Needs torch, mapanything and onnx/onnxscript (and rosbags for --calib-bag): an offline
environment, not the server's.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
import torch

PERCEPTION = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PERCEPTION / "map_anything"))
sys.path.insert(0, str(PERCEPTION / "visual_odometry"))  # TF tree for --lidar-topic
from map_anything.export import (  # noqa: E402
    CoreGraph,
    EncoderGraph,
    RaysGraph,
    crop_box,
    lidar_depth,
    load_for_export,
    model_image,
    model_intrinsics,
    ray_directions,
)

CHANNELS = 1536  # DINOv2 giant embedding width; checked against the model below


def export(module, args, path, input_names, output_names, dynamic_shapes):
    start = time.perf_counter()
    with torch.inference_mode():
        torch.onnx.export(
            module.eval(),
            args,
            str(path),
            input_names=input_names,
            output_names=output_names,
            dynamic_shapes=dynamic_shapes,
            dynamo=True,
            opset_version=20,
            external_data=True,
        )
    print(f"wrote {path} in {time.perf_counter() - start:.0f} s", flush=True)


class CalibrationBag:
    """Frame sets (and optionally lidar depth) from a rosbag2 bag, for FP8 calibration."""

    def __init__(self, path: Path, cameras, image_topic, info_topic, lidar_topic):
        from rosbags.highlevel import AnyReader
        from rosbags.typesys import Stores, get_typestore

        self.reader = AnyReader(
            [path], default_typestore=get_typestore(Stores.ROS2_HUMBLE)
        )
        self.reader.open()
        self.cameras, self.lidar_topic = cameras, lidar_topic
        self.image_conns = {
            c: self._conns(image_topic.format(camera=c)) for c in cameras
        }
        self.intrinsics, self.frames = {}, {}
        for c in cameras:
            info = next(self._read(self._conns(info_topic.format(camera=c))))
            self.intrinsics[c] = np.array(info.p, dtype=float).reshape(3, 4)[:, :3]
            self.frames[c] = info.header.frame_id or c
        self.camera_from_lidar = {}
        if lidar_topic:
            from visual_odometry.geometry import make_transform
            from visual_odometry.tf_tree import StaticTfTree

            tree = StaticTfTree()
            for msg in self._read(self._conns("/tf_static")):
                for tr in msg.transforms:
                    t, q = tr.transform.translation, tr.transform.rotation
                    tree.add(
                        tr.header.frame_id,
                        tr.child_frame_id,
                        make_transform([t.x, t.y, t.z], [q.x, q.y, q.z, q.w]),
                    )
            lidar_frame = next(self._read(self._conns(lidar_topic))).header.frame_id
            self.camera_from_lidar = {
                c: tree.lookup(self.frames[c], lidar_frame) for c in cameras
            }

    def _conns(self, topic):
        conns = [c for c in self.reader.connections if c.topic == topic]
        if not conns:
            raise SystemExit(f"{topic} is not in the bag")
        return conns

    def _read(self, conns, start=None, stop=None):
        for conn, _, raw in self.reader.messages(conns, start=start, stop=stop):
            yield self.reader.deserialize(raw, conn.msgtype)

    def span(self):
        return self.reader.start_time, self.reader.end_time

    def frame_set(self, t_ns, window_ns=60_000_000):
        """{camera: (rgb uint8 (h, w, 3), points in its optical frame or None)} nearest to t_ns."""
        import cv2

        out = {}
        cloud = None
        if self.lidar_topic:
            msgs = list(
                self._read(
                    self._conns(self.lidar_topic),
                    t_ns - 100_000_000,
                    t_ns + 100_000_000,
                )
            )
            if msgs:
                from map_anything.depth import xyz_from_cloud

                msg = min(
                    msgs,
                    key=lambda m: abs(
                        m.header.stamp.sec * 10**9 + m.header.stamp.nanosec - t_ns
                    ),
                )
                offsets = {f.name: f.offset for f in msg.fields}
                cloud = xyz_from_cloud(
                    bytes(msg.data),
                    msg.point_step,
                    msg.width * msg.height,
                    (offsets["x"], offsets["y"], offsets["z"]),
                ).astype(np.float64)
        for c in self.cameras:
            msgs = list(
                self._read(self.image_conns[c], t_ns - window_ns, t_ns + window_ns)
            )
            if not msgs:
                return None
            msg = min(
                msgs,
                key=lambda m: abs(
                    m.header.stamp.sec * 10**9 + m.header.stamp.nanosec - t_ns
                ),
            )
            bgr = cv2.imdecode(
                np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR
            )
            points = None
            if cloud is not None:
                T = self.camera_from_lidar[c]
                points = cloud @ T[:3, :3].T + T[:3, 3]
            out[c] = (cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), points)
        return out


def calibrate(model, graphs, bag: CalibrationBag, args):
    """Run real requests through the graphs while recording the FP8 calibration ranges."""
    from map_anything.quantize import Calibration

    rays_graph, encoder_graph, core_graph = graphs
    H, W = args.height, args.width
    calibration = Calibration()
    start, end = bag.span()
    times = np.linspace(
        start + 0.1 * (end - start),
        end - 0.1 * (end - start) - args.calib_gap * 1e9,
        args.calib_requests,
    )
    done = 0
    with (
        torch.inference_mode(),
        calibration.record(encoder_graph),
        calibration.record(core_graph),
    ):
        for i, t in enumerate(times):
            sets = [bag.frame_set(int(t)), bag.frame_set(int(t + args.calib_gap * 1e9))]
            if None in sets:
                continue
            images, rays, depths = [], [], []
            for frame_set in sets:
                for camera, (rgb, points) in frame_set.items():
                    K = bag.intrinsics[camera]
                    box = crop_box(K, rgb.shape[:2], args.crop_bottom, (H, W))
                    images.append(
                        model_image(torch.from_numpy(rgb).cuda(), box, (H, W))
                    )
                    rays.append(
                        ray_directions(
                            model_intrinsics(K, box, (H, W))[None].float().cuda(), H, W
                        )[0]
                    )
                    use_depth = (
                        points is not None and i % 2 == 0
                    )  # half of the requests with depth
                    depths.append(
                        lidar_depth(points, K, box, (H, W)).cuda()
                        if use_depth
                        else torch.zeros(H, W, device="cuda")
                    )
            images, rays, depth = (
                torch.stack(images),
                torch.stack(rays),
                torch.stack(depths)[:, None],
            )
            features, cls = encoder_graph(images)
            ray_features = rays_graph(rays)
            core_graph(
                features,
                cls,
                ray_features,
                depth,
                (depth.flatten(1).amax(1) > 0).float(),
            )
            done += 1
    print(f"calibrated on {done} requests of {2 * len(bag.cameras)} views", flush=True)
    return calibration


def quantize(path: Path, calibration, attention: bool):
    import onnx

    from map_anything.quantize import insert_qdq

    model = onnx.load(str(path))
    summary = insert_qdq(model, calibration, attention=attention)
    weights = path.with_suffix(".onnx.data")
    if weights.exists():
        weights.unlink()
    onnx.save(model, str(path), save_as_external_data=True, location=weights.name)
    print(f"{path.name}: FP8 {summary}", flush=True)
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--checkpoint", default="facebook/map-anything-apache")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument(
        "--width", type=int, default=518, help="model input width (multiple of 14)"
    )
    parser.add_argument(
        "--height", type=int, default=336, help="model input height (multiple of 14)"
    )
    parser.add_argument(
        "--max-views", type=int, default=16, help="most images in one request"
    )
    fp8 = parser.add_argument_group(
        "FP8 calibration (without --calib-bag the graphs stay bf16)"
    )
    fp8.add_argument(
        "--calib-bag",
        type=Path,
        help="rosbag2 bag (directory or .mcap) with the cameras",
    )
    fp8.add_argument(
        "--cameras",
        nargs="+",
        default=[
            f"camera_pano_{c}" for c in ("nn", "ne", "ee", "se", "ss", "sw", "ww", "nw")
        ],
    )
    fp8.add_argument("--image-topic", default="/{camera}/image_rect_compressed")
    fp8.add_argument("--info-topic", default="/{camera}/camera_info")
    fp8.add_argument(
        "--lidar-topic",
        default="",
        help="also calibrate with lidar depth (half of the requests)",
    )
    fp8.add_argument(
        "--crop-bottom", type=int, default=110, help="as the server's crop_bottom"
    )
    fp8.add_argument("--calib-requests", type=int, default=12)
    fp8.add_argument(
        "--calib-gap",
        type=float,
        default=0.5,
        help="s between the two frame sets of a request",
    )
    fp8.add_argument(
        "--no-fp8-attention", action="store_true", help="FP8 only in the linear layers"
    )
    args = parser.parse_args()
    if args.width % 14 or args.height % 14:
        parser.error("width and height must be multiples of 14")

    args.out.mkdir(parents=True, exist_ok=True)
    model = load_for_export(args.checkpoint)
    if model.encoder.enc_embed_dim != CHANNELS:
        raise SystemExit(f"unexpected encoder width {model.encoder.enc_embed_dim}")
    H, W = args.height, args.width
    h, w = H // 14, W // 14
    cuda = dict(device="cuda")
    batch = torch.export.Dim("batch", min=1, max=args.max_views)
    views = torch.export.Dim("views", min=2, max=args.max_views)

    export(
        RaysGraph(model),
        (torch.randn(2, 3, H, W, **cuda),),
        args.out / "rays.onnx",
        ["rays"],
        ["ray_features"],
        {"rays": {0: batch}},
    )
    export(
        EncoderGraph(model),
        (torch.randn(2, 3, H, W, **cuda),),
        args.out / "encoder.onnx",
        ["images"],
        ["features", "cls"],
        {"images": {0: batch}},
    )
    n = 4
    export(
        CoreGraph(model, (H, W)),
        (
            torch.randn(n, CHANNELS, h, w, **cuda),
            torch.randn(n, CHANNELS, 1, **cuda),
            torch.randn(n, CHANNELS, h, w, **cuda),
            torch.rand(n, 1, H, W, **cuda) * 30,
            torch.ones(n, **cuda),
        ),
        args.out / "core.onnx",
        ["features", "cls", "ray_features", "depth", "depth_mask"],
        ["translations", "quaternions"],
        {
            "features": {0: views},
            "cls": {0: views},
            "ray_features": {0: views},
            "depth": {0: views},
            "depth_mask": {0: views},
        },
    )
    precision = "bf16"
    if args.calib_bag:
        if len(args.cameras) * 2 > args.max_views:
            parser.error("--max-views must hold two frame sets of --cameras")
        bag = CalibrationBag(
            args.calib_bag,
            args.cameras,
            args.image_topic,
            args.info_topic,
            args.lidar_topic,
        )
        graphs = (
            RaysGraph(model).eval(),
            EncoderGraph(model).eval(),
            CoreGraph(model, (H, W)).eval(),
        )
        calibration = calibrate(model, graphs, bag, args)
        quantize(args.out / "encoder.onnx", calibration, attention=False)
        quantize(
            args.out / "core.onnx", calibration, attention=not args.no_fp8_attention
        )
        precision = "fp8 linear" if args.no_fp8_attention else "fp8 linear + attention"
        (args.out / "calibration.json").write_text(
            json.dumps(
                {
                    "bag": str(args.calib_bag),
                    "linear": calibration.linear,
                    "attention": calibration.attention,
                },
                indent=1,
            )
            + "\n"
        )
    info = {
        "checkpoint": args.checkpoint,
        "width": W,
        "height": H,
        "channels": CHANNELS,
        "max_views": args.max_views,
        "precision": precision,
    }
    (args.out / "export.json").write_text(json.dumps(info, indent=2) + "\n")
    print(json.dumps(info))
    return 0


if __name__ == "__main__":
    sys.exit(main())
