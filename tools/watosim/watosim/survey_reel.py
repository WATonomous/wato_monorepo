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
"""Encode separately registered Ring Road observer clips with explicit section labels."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

from .survey import directed_strips


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def clips(root, source, *, sections=None):
    """Require fresh renders of the packaged sections, with their original clocks."""
    registry = list(directed_strips(root))
    allowed = {key for key, *_ in registry if key != "main"}
    if sections is None:
        selected = allowed
    else:
        selected = set(sections)
        if not selected or len(selected) != len(sections) or not selected <= allowed:
            raise ValueError("Choose distinct registered sections other than the main drive")
    rows = []
    frames = 0
    for key, label, folder, direction in registry:
        if key not in selected:
            continue
        report = json.loads((source / f"{key}.json").read_text())
        paths = json.loads((folder / "scenes.json").read_text())["scenes"]
        expected = [digest(folder / p["path"] / "scene.ply") for p in paths]
        if report["scene_sha256"] != expected or report["movie_sha256"] != digest(
            source / f"{key}.mp4"
        ):
            raise ValueError(f"Unverified clip for {key}")
        if (report["fps"], report["width"], report["height"]) != (30, 1280, 720) or report[
            "frames"
        ] < 2:
            raise ValueError("Render each section at 1280 x 720 and 30 fps")
        rows.append(
            {
                "key": key,
                "label": label,
                "direction": direction,
                "first_frame": frames,
                "render": report,
            }
        )
        frames += report["frames"]
    if not rows:
        raise ValueError("No separate observer strips to encode")
    return rows, frames


def plate(row, number, total):
    """Use the same brand and section notation as the observer controls."""

    def font(size, weight=False):
        for path in (
            "Arial Bold.ttf" if weight else "Arial.ttf",
            "DejaVuSans-Bold.ttf" if weight else "DejaVuSans.ttf",
        ):
            try:
                return ImageFont.truetype(path, size)
            except OSError:
                pass
        return ImageFont.load_default(size=size)

    label = row["label"].replace(" – ", " - ")
    travel = "Forward" if row["direction"] > 0 else "Reverse"
    heading = f"Ring Road    /    {travel}    /    {number} of {total}"
    detail = f"{label}    |    {row['render']['camera_track_m']:.0f} m"
    h = font(32, True)
    d = font(29)
    width = 148 + round(max(h.getlength(heading), d.getlength(detail)))
    img = Image.new("RGBA", (width, 126))
    draw = ImageDraw.Draw(img)
    draw.rounded_rectangle(
        (0, 0, width - 1, 125),
        radius=14,
        fill=(12, 16, 21, 222),
        outline=(255, 255, 255, 56),
        width=2,
    )
    mark = Image.open(Path(__file__).with_name("web") / "wato-mark.png").convert("RGBA")
    mark.thumbnail((94, 94), Image.Resampling.LANCZOS)
    img.alpha_composite(mark, ((120 - mark.width) // 2, (126 - mark.height) // 2))
    draw.text((120, 37), heading, fill="#f6f8fa", anchor="lm", font=h)
    draw.text((120, 85), detail, fill="#66ddc8", anchor="lm", font=d)
    return img.resize((width // 2, 63), Image.Resampling.LANCZOS)


def encode(root, source, output, limit=19_950_000, *, sections=None):
    """Concatenate with hard cuts so gaps never acquire synthesized camera motion."""
    import cv2

    report = output.with_suffix(".json")
    if output.suffix != ".mp4" or output.exists() or report.exists():
        raise ValueError("Choose a fresh MP4 and JSON stem")
    rows, frames = clips(root, source, sections=sections)
    duration = frames / 30
    bitrate = int(0.94 * limit * 8 / (duration * 1000))
    if bitrate < 100:
        raise ValueError("Byte budget too small for this duration")
    with tempfile.TemporaryDirectory(dir=output.parent) as work:
        directory = Path(work)
        dest = directory / "reel.mp4"
        cmd = ["ffmpeg", "-loglevel", "error", "-nostdin", "-y"]
        filters = []
        for i, row in enumerate(rows):
            badge = directory / f"{i}.png"
            plate(row, i + 1, len(rows)).save(badge)
            cmd.extend(["-i", str(source / (row["key"] + ".mp4")), "-i", str(badge)])
            filters.append(f"[{2 * i}:v][{2 * i + 1}:v]overlay=24:22[v{i}]")
        channels = "".join(f"[v{i}]" for i in range(len(rows)))
        filters.append(f"{channels}concat=n={len(rows)}:v=1:a=0[video]")
        cmd.extend(
            [
                "-filter_complex",
                ";".join(filters),
                "-map",
                "[video]",
                "-an",
                "-c:v",
                "libx264",
                "-r",
                "30",
                "-pix_fmt",
                "yuv420p",
                "-preset",
                "medium",
                "-passlogfile",
                str(directory / "pass"),
            ]
        )
        for _ in range(3):
            args = [*cmd, "-b:v", str(bitrate) + "k"]
            subprocess.run([*args, "-pass", "1", "-f", "null", os.devnull], check=True)
            subprocess.run([*args, "-pass", "2", "-movflags", "+faststart", str(dest)], check=True)
            if dest.stat().st_size < limit:
                break
            bitrate = int(bitrate * 0.90 * limit / dest.stat().st_size)
        else:
            raise ValueError("Encoding exceeded the requested budget")
        cap = cv2.VideoCapture(str(dest))
        decoded = 0
        while cap.grab():
            decoded += 1
        cap.release()
        if decoded != frames:
            raise ValueError(f"Frame count changed, {decoded} vs {frames}")
        metrics = {
            "frames": frames,
            "decoded_frames": decoded,
            "fps": 30,
            "width": 1280,
            "height": 720,
            "duration_s": duration,
            "movie_bytes": dest.stat().st_size,
            "movie_sha256": digest(dest),
            "two_pass_kbps": bitrate,
            "max_bytes": limit,
            "camera_track_sum_m": sum(r["render"]["camera_track_m"] for r in rows),
            "sections": rows,
        }
        dest.rename(output)
        report.write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")
        return metrics


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("source", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--max-bytes", type=int, default=19_950_000)
    p.add_argument(
        "--section",
        action="append",
        help="Include a named section. Repeat to select several in registry order.",
    )
    opts = p.parse_args()
    result = encode(opts.root, opts.source, opts.output, opts.max_bytes, sections=opts.section)
    print(json.dumps(result, indent=2))
