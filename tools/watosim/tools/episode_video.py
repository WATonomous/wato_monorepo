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
"""Encode a two-view simulator recording and its measured speed trace with FFmpeg."""

import argparse
import json
import subprocess
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


def font(size, bold=False):
    for name in (
        ("/System/Library/Fonts/SFNS.ttf", "DejaVuSans-Bold.ttf", "arialbd.ttf")
        if bold
        else ("/System/Library/Fonts/SFNS.ttf", "DejaVuSans.ttf", "arial.ttf")
    ):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


def video(folder, target, title):
    manifest = json.loads((folder / "manifest.json").read_text())
    trace = [json.loads(row) for row in (folder / "trace.jsonl").read_text().splitlines()]
    fps = manifest["fps"]
    ticks = manifest["rates_hz"]["world"]
    if not {"front", "chase"}.issubset(manifest["cameras"]) or len(trace) < 2 or ticks % fps:
        raise ValueError("Record the run with --views front,chase and a valid rate")
    if target.exists():
        raise FileExistsError(target)
    keyframes = trace[: -1 : ticks // fps]
    width, height = 1464, 684
    ink = "#e9eef2"
    muted = "#99a8b2"
    gold = "#ffbd57"
    green = "#64ddba"
    base = Image.new("RGB", (width, height), "#11171d")
    draw = ImageDraw.Draw(base)
    small = font(17)
    medium = font(22)
    draw.text((16, 18), title, font=font(28, True), fill=ink)
    draw.text(
        (1450, 34),
        f"WATOSim   /   {manifest['physics'].title()}    ·    {manifest['renderer'].title()} RGB    ·    {manifest['lidar']} LiDAR",
        font=small,
        fill=muted,
        anchor="rm",
    )
    draw.text((16, 640), "Chase camera", font=medium, fill=ink, anchor="lm")
    draw.text(
        (980, 640), "Front camera and simulated vehicle speed", font=small, fill=muted, anchor="lm"
    )
    maximum = max(5, 5 * int(1 + max(r["pose"]["speed"] for r in trace) / 5))
    span = trace[-1]["time_ns"] / 1e9

    def point(row):
        return (
            1016 + 416 * row["time_ns"] / 1e9 / span,
            560 - 139 * row["pose"]["speed"] / maximum,
        )

    draw.text((1004, 374), "Speed", font=medium, fill=ink, anchor="lm")
    for j in range(3):
        y = 560 - 139 * j / 2
        draw.line([(1016, y), (1432, y)], fill="#35414b", width=1)
        draw.text((1008, y), f"{maximum * j / 2:g}", font=small, fill=muted, anchor="rm")
    for j in range(5):
        x = 1016 + j * 104
        draw.text((x, 580), f"{span * j / 4:g}s", font=small, fill=muted, anchor="mm")
    curve = [point(r) for r in trace]
    draw.line(curve, fill="#495960", width=2)
    command = [
        "ffmpeg",
        "-nostdin",
        "-loglevel",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{width}x{height}",
        "-r",
        str(fps),
        "-i",
        "pipe:0",
        "-an",
        "-c:v",
        "libx264",
        "-crf",
        "16",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(target),
    ]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as proc:
        for row in keyframes:
            canvas = base.copy()
            tick = row["tick"]
            for view, w, loc in [("chase", 960, (8, 68)), ("front", 480, (976, 68))]:
                with Image.open(folder / "images" / f"{tick:06}" / f"{view}.png") as src:
                    if src.width * 9 != src.height * 16:
                        raise ValueError("Use a 16:9 recording")
                    canvas.paste(src.resize((w, w * 9 // 16), Image.Resampling.LANCZOS), loc)
            draw = ImageDraw.Draw(canvas)
            draw.line(curve[: tick + 1], fill=green, width=4)
            x, y = curve[tick]
            draw.ellipse((x - 6, y - 6, x + 6, y + 6), fill=ink)
            draw.text(
                (1432, 374),
                f"{row['pose']['speed']:.2f} m/s",
                font=font(28),
                fill=green,
                anchor="rm",
            )
            draw.text(
                (940, 640), f"{row['time_ns'] / 1e9:05.2f} s", font=medium, fill=ink, anchor="rm"
            )
            label = row["decision"].replace("_", " ").title()
            draw.text(
                (475, 640),
                "Planner    " + label,
                font=medium,
                fill=gold if label == "Yield" else ink,
                anchor="mm",
            )
            proc.stdin.write(canvas.tobytes())
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("FFmpeg did not finish encoding")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--title", default="Ring Road   /   Cyclist crossing")
    args = parser.parse_args()
    video(args.recording, args.output, args.title)
