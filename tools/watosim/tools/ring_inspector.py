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
"""Bake a self-contained, offline Ring Road geometry inspector from a local network."""

import argparse
import base64
import hashlib
import json
from html import escape
from pathlib import Path

import numpy as np

from watosim.ring_network import EDGE, FILL, MAP, SCAN, TILE, RingNetwork

KINDS = ("map_only", "short_fill", "extra_roof", "visual_tile")
ROOT = Path(__file__).resolve().parents[1]


def pack(array, dtype):
    """Little-endian contiguous data for sized typed arrays in the offline page."""
    return base64.b64encode(np.ascontiguousarray(array, dtype).tobytes()).decode("ascii")


def payload(tile):
    tile = Path(tile)
    net = RingNetwork.load(tile)
    report = json.loads((tile / "ring.json").read_text())
    route = net.route
    coverage = [
        float(route.lengths[net.evidence.max(1) == i].sum()) for i in [MAP, FILL, SCAN, TILE]
    ]
    # A stale report during an incremental ingest must not label a different mesh.
    if (
        not np.allclose(coverage, [report["coverage_m"][k] for k in KINDS], atol=0.005, rtol=0)
        or len(net.obstacles) != report["obstacle_cells"]
        or len(net.xy) != report["stations"]
        or abs(net.length - report["length_m"]) > 0.001
        or any((net.evidence == i).sum() != report["cells"][k] for i, k in enumerate(KINDS))
    ):
        raise ValueError(
            "ring.json does not describe this ring.npz. Finish transferring both files."
        )
    captures = report.get("recordings", [])
    if np.any((net.evidence >= SCAN) != (net.source != 0)) or np.any(
        (net.evidence == TILE) != ((net.source & 1) > 0)
    ):
        raise ValueError("Inconsistent surface evidence and source flags")
    if np.any(net.source.astype(np.uint64) >> (1 + len(captures))):
        raise ValueError("No matching recording for one or more source flags")
    edge = float(report.get("obstacle_edge_m", EDGE))
    keys = np.floor(net.obstacles / edge).astype(np.int32)
    if np.any(np.abs(keys) > 32767) or not np.allclose(
        (keys + 0.5) * edge, net.obstacles, atol=0.0001
    ):
        raise ValueError("Expected obstacle centres on the reported voxel grid")
    s, d = net.project(net.stops.mean(axis=1))
    stops = [
        {"s": float(a), "main": bool(abs(b) < net.width), "line": x.tolist()}
        for a, b, x in zip(s, d, net.stops, strict=True)
    ]
    return {
        "length": net.length,
        "width": net.width,
        "origin": net.origin.tolist(),
        "rotation": net.utm_rotation.tolist(),
        "epsg": report["epsg"],
        "stations": len(net.xy),
        "lateral": net.lateral.tolist(),
        "levels": coverage,
        "captures": [
            {
                "hash": c["sha256"],
                "scans": c.get("scans", 0),
                "duration": round(c.get("duration_s", 0), 1),
            }
            for c in captures
        ],
        "triangles": report["road_triangles"],
        "edge": edge,
        "mesh": hashlib.sha256((tile / "ring.npz").read_bytes()).hexdigest(),
        "stops": sorted(stops, key=lambda x: x["s"]),
        "spur": net.spur.tolist(),
        "xy": pack(net.xy, "<f4"),
        "left": pack(net.left, "<f4"),
        "z": pack(net.z, "<f4"),
        "evidence": pack(net.evidence, "u1"),
        "source": pack(net.source, "<u4"),
        "station": pack(net.route.s, "<f8"),
        "relation": pack(net.relation, "<i4"),
        "obstacles": pack(keys, "<i2"),
        "support": pack(net.obstacle_support, "<u4"),
    }


def generate(tile, output):
    encoded = json.dumps(payload(tile), ensure_ascii=True, separators=(",", ":"), allow_nan=False)
    encoded = encoded.replace("<", r"\u003c").replace(">", r"\u003e").replace("&", r"\u0026")
    notice = (ROOT / "watosim/data/NOTICE.txt").read_text()
    license_text = (ROOT / "docs/WATO-LICENSE").read_text()
    html = PAGE.replace("__NOTICE__", escape(notice + "\n" + license_text)).replace(
        "__PAYLOAD__", encoded
    )
    output = Path(output)
    if output.suffix.lower() != ".html":
        raise ValueError("Choose an HTML output path")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(html, encoding="utf-8")
    return output


PAGE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'">
<title>Ring Road · Geometry inspector · WATOSim</title>
<style>
:root{color-scheme:dark;--bg:#101113;--pane:#17191b;--line:#303235;--sub:#BCCEE0;--accent:#D3E3F3;--red:#ff9182;--mono:ui-monospace,'SFMono-Regular',Consolas,monospace}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:#F6F8FA;font:14px/1.45 'Styrene A','StyreneA',-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;font-variant-numeric:tabular-nums}
header{background:#131416;border-bottom:1px solid var(--line)}
header>div,main{width:min(1280px,95%);margin:auto}
.row,header>div,figcaption,.timeline,.key,.tools,details ul li{display:flex;align-items:center;gap:10px}
header>div{height:60px}
.brand{font-weight:800;display:flex;align-items:center;letter-spacing:-.5px;font-size:17px}
.brand svg{color:var(--accent);width:32px;margin-right:9px}
.brand span{color:var(--sub);font-weight:550;margin-left:4px}
h1,h2,h3,p,figure,dl,dd,ul{margin:0}
h1{font-size:15px;font-weight:500;padding-left:14px;border-left:1px solid #43464a}
h2{font-size:20px;font-weight:570;letter-spacing:-.5px}
button,input,select{border:1px solid #393c40;background:#202225;color:#F6F8FA;border-radius:6px;font:inherit;font-size:13px;padding:6px 10px;min-height:32px;max-width:100%}
button,select,summary{cursor:pointer}
button:hover,select:hover,button[aria-pressed=true]{background:#303336}
:focus-visible{outline:2px solid var(--accent);outline-offset:2px}
input[type=range],input[type=checkbox]{cursor:pointer;accent-color:#4A7EB3;padding:0}
input[type=checkbox]{min-height:0;margin:0 3px 0 0;vertical-align:middle}
a{color:var(--sub)}
a:hover{color:white}
#play{background:#1F5D96;border:0;color:#F6F8FA;font-weight:650;min-width:83px}
#play:hover{box-shadow:inset 0 0 0 2px #4A7EB3}
.muted,small,dt,details,.key,.chart,.fine{color:var(--sub)}
small,.fine,.chart,.key,details,dt{font-size:12px}
.mono,output,dd,code,.stats b{font:12px var(--mono)}
.spacer{flex:1}
.stats{display:grid;grid-template-columns:1fr 1fr 1fr 1fr 1fr;padding:19px 0;border-bottom:1px solid var(--line)}
.stats div{border-left:1px solid var(--line);padding-left:clamp(12px,2vw,30px)}
.stats div:first-child{padding:0;border:0}
.stats span{color:#c7cacf;font-size:13px}
.stats strong{font-weight:520;display:block;font-size:clamp(23px,2.2vw,31px);line-height:1.3;letter-spacing:-.65px}
.stats b{font-size:14px;color:var(--sub)}
.label{display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:10px;margin:15px 0 12px}
.label p{font-size:13px;margin-top:3px;color:var(--sub)}
.tools{flex-wrap:wrap;gap:6px}
.deck{border:1px solid #33363a;border-radius:10px;overflow:hidden;background:var(--pane)}
.views{display:grid;grid-template-columns:44% 1fr;gap:1px;background:#35373a}
figure{min-width:0;background:var(--pane);display:flex;flex-direction:column}
figcaption{height:48px;padding:8px 14px;font-weight:570}
figcaption button,figcaption select{min-height:28px;padding:4px 8px;font-size:12px}
figcaption .tools{margin-left:auto}
figure label{font-size:12px;font-weight:450;color:#d0d3d7}
canvas{display:block;width:100%;touch-action:none;cursor:crosshair;background:#121519}
.mapbox{position:relative;flex:1;min-height:310px}
#map{position:absolute;inset:0;height:100%}
#map.drag{cursor:grabbing}
#detail{height:clamp(215px,21vw,296px)}
#profile{height:102px;background:transparent}
.key{flex-wrap:wrap;padding:10px 14px;gap:5px 14px}
.key span{display:inline-flex;align-items:center;gap:5px}
.key i{background:var(--c);width:9px;height:9px;border-radius:2px}
.key .stop{border-radius:50%;border:2px solid var(--red);background:transparent}
#current{display:inline-flex;align-items:center;gap:6px;font-size:12px}
#current:before{content:"";width:8px;height:8px;background:currentColor;border-radius:50%}
.data{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;padding:11px 15px}
dd{font-size:13px;margin-top:3px}
.strip{margin:0 14px 11px;display:flex;gap:2px}
.strip button{height:13px;min-height:0;flex:1;padding:0;border:0;border-radius:2px;opacity:.7}
.strip button[aria-pressed=true]{opacity:1;outline:2px solid white;outline-offset:1px}
.readout{padding:0 14px 11px;min-height:28px}
.readout .mono{font-size:11px;text-align:right}
.chart{border-top:1px solid var(--line);padding:9px 14px 0;background:#151619}
.timeline{border-top:1px solid var(--line);padding:10px 14px;gap:10px}
.timeline input{flex:1;min-width:50px}
.timeline output{min-width:78px;text-align:right;font-size:13px}
.timeline select{font:12px var(--mono)}
#meter{width:93px;font:13px var(--mono);background:#151619}
details{margin:16px 0 24px;line-height:1.6}
summary{color:#d7d9da;font-size:13px}
details p,details ul{margin:8px 0}
details ul{padding:0 8px}
details li{flex-wrap:wrap;padding:6px 0;border-top:1px solid var(--line)}
code,.mono{overflow-wrap:anywhere}
pre{white-space:pre-wrap;overflow-wrap:anywhere;max-height:18em;overflow:auto;font-size:11px}
footer{display:flex;flex-wrap:wrap;gap:6px 16px;padding:0 0 24px}
@media(max-width:930px){.views{grid-template-columns:42% 1fr}.label{align-items:flex-start}.wide{display:none}.data{grid-template-columns:1fr 1fr}.stats{grid-template-columns:repeat(4,1fr)}.stats div:nth-child(5){display:none}.readout{flex-wrap:wrap;gap:5px}.readout .mono{text-align:left}}
@media(max-width:700px){.views{display:block}.mapbox{min-height:320px}figcaption{border-top:1px solid var(--line)}.stats{grid-template-columns:1fr 1fr;row-gap:12px}.stats div:nth-child(3){padding:0;border:0}.data{grid-template-columns:repeat(4,1fr)}.timeline{flex-wrap:wrap}.timeline input{flex-basis:calc(100% - 185px)}.tools{gap:5px}#meter{width:81px}figcaption,.timeline{padding-left:10px;padding-right:10px}.readout{justify-content:space-between}#detail{height:220px}h1{font-size:14px}}
@media(max-width:475px){.data{grid-template-columns:1fr 1fr}figcaption{gap:5px;font-size:13px}.timeline input{order:-1;flex-basis:100%}.timeline{gap:6px}.timeline output{margin-left:auto}.timeline select{padding:6px}#current{font-size:11px}.brand{font-size:15px}.label p{font-size:12px}#play{min-width:76px}.tools label{font-size:12px}}
</style>
</head>
<body>
<header><div><div class="brand"><svg viewBox="0 0 36 24" aria-hidden="true"><path d="M1 3l9 18 8-15 8 15 9-18M10 3l3 6m10 0 3-6" stroke="currentColor" stroke-width="3.8" stroke-linejoin="round" fill="none"/></svg>WATO<span>SIM</span></div><h1>Geometry inspector</h1><span class="spacer"></span><span class="muted wide">Ring Road</span><a id="sourceLink" href="#sources">Sources</a></div></header>
<main>
<div class="stats" id="stats"></div>
<section>
<div class="label"><div><h2>Ring Road</h2><p>Pick a point on the loop or elevation profile. Drag the map to pan and scroll to zoom.</p></div>
<div class="tools"><label for="meter">Station</label><input id="meter" type="number" step="0.1" min="0" aria-label="Station in metres"><span class="fine">m</span>
<select id="jump" aria-label="Jump to feature"><option value="">Jump to…</option></select>
<button id="next">Next stop</button></div></div>
<div class="deck">
<div class="views">
<figure><figcaption>Route <span id="scale" class="fine"></span><div class="tools"><label><input type="checkbox" id="stops" checked> Stops</label><button id="less" aria-label="Zoom out">−</button><button id="more" aria-label="Zoom in">+</button><button id="fit">Fit</button></div></figcaption>
<div class="mapbox"><canvas id="map" aria-label="North-up map of the loop, evidence and stop lines" tabindex="0"></canvas></div>
<div class="key"><span><i style="--c:#8c9caf"></i>Map prior</span><span><i style="--c:#bd9aff"></i>Short fill</span><span><i style="--c:#81dfbd"></i>Roof LiDAR</span><span><i style="--c:#73b9ff"></i>Gaussian tile</span><span><i class="stop"></i>Stop line</span></div>
</figure>
<figure><figcaption>Road section <span id="current"></span><div class="tools"><label><input id="obs" type="checkbox" checked> Obstacles</label><select id="angle" aria-label="Section perspective"><option value="tilt">Oblique</option><option value="top">Plan</option></select></div></figcaption>
<canvas id="detail" aria-label="Selected road section with obstacle cells and heading marker" tabindex="0"></canvas>
<dl class="data"><div><dt>Heading</dt><dd id="heading"></dd></div><div><dt>Lane height</dt><dd id="height"></dd></div><div><dt>10 m grade</dt><dd id="grade"></dd></div><div><dt>Next stop</dt><dd id="distance"></dd></div></dl>
<div class="strip" id="strip" aria-label="Surface samples from left to right"></div><div class="row readout fine"><span id="point"></span><span class="spacer"></span><span class="mono" id="relation"></span></div>
</figure>
</div>
<div class="chart">
<div class="row"><strong>Lane elevation</strong><span>Local Z · m</span><span class="spacer"></span><output id="extent"></output></div>
<canvas id="profile" aria-label="Elevation and strongest evidence across each station, increasing station from left to right" tabindex="0"></canvas>
</div>
<div class="timeline"><button id="play">▶ Play</button><input type="range" id="scrub" min="0" step=".1" aria-label="Route progress in metres"><output id="station"></output>
<select id="direction" aria-label="Travel direction"><option value="1">Forward</option><option value="-1">Reverse</option></select>
<select id="speed" aria-label="Inspection rate"><option value="5">5 m/s</option><option value="20">20 m/s</option><option value="60" selected>60 m/s</option><option value="120">120 m/s</option></select></div>
</div>
</section>
<details id="sources"><summary>Surface evidence and recording sources</summary>
<p id="measure"></p><p id="coordinates" class="mono"></p>
<p>Station follows the smoothed divider. The heading arrow uses the selected lane. The moving marker is a geometry walkthrough at the selected inspection rate. It does not run vehicle dynamics or stop at signs. Heading is clockwise from UTM grid north. Profile heights are local to the tile origin. The grade uses two points 10 m apart along the divider.</p>
<p>Map colour shows the strongest evidence among all lateral samples at each station. Select a coloured cell beneath the section view to check its own height and sources. The blue interval marks surface observations in the original Gaussian tile. Green marks additional direct LiDAR coverage. Purple marks small interpolated gaps. Grey follows the projected WATO map and a grade prior. The blue band indicates the original visual interval. Any separately trained camera windows are outside this geometry view.</p>
<p id="obstacleNote"></p><p id="sourcecell"></p><ul id="records"></ul>
<p id="digest" class="mono"></p><details><summary>Map attribution and repository license</summary><pre>__NOTICE__</pre></details>
</details>
<footer class="fine"><span>University of Waterloo · WATO Lanelet2</span><span>© OpenStreetMap contributors · ODbL</span><span class="spacer"></span><span>Geometry only · Offline snapshot</span></footer>
</main>
<script id="network" type="application/json">__PAYLOAD__</script>
<script>
"use strict";
const $ = (id) => document.getElementById(id);
const data = JSON.parse($("network").textContent);
function decode(name, Type) {
  const value = new Type(Uint8Array.from(atob(data[name]), (c) => c.charCodeAt(0)).buffer);
  delete data[name];
  return value;
}
const xy = decode("xy", Float32Array),
  left = decode("left", Float32Array),
  z = decode("z", Float32Array),
  ev = decode("evidence", Uint8Array),
  src = decode("source", Uint32Array),
  s = decode("station", Float64Array),
  rel = decode("relation", Int32Array),
  cells = decode("obstacles", Int16Array),
  support = decode("support", Uint32Array);
const L = data.length,
  N = data.stations,
  A = data.lateral,
  M = A.length,
  ut = data.rotation,
  cc = data.levels;
const colors = ["#8c9caf", "#bd9aff", "#81dfbd", "#73b9ff"],
  names = ["Map prior", "Short fill", "Roof LiDAR", "Gaussian tile"];
const text = (id, str) => ($(id).textContent = str),
  num = (x) => x.toLocaleString("en-US"),
  fix = (x, d = 1) => x.toFixed(d),
  pct = (x) => fix((x / L) * 100) + "%";
const gold = "#ffda6b",
  sub = "#adb1b7",
  red = "#ff9182",
  mono = "11px ui-monospace,Consolas,monospace";
const clamp = (v, a, b) => Math.max(a, Math.min(b, v)),
  wrap = (x) => ((x % L) + L) % L,
  idx = (i) => ((i % N) + N) % N;
const best = Array.from({ length: N }, (_, i) => Math.max(...ev.subarray(i * M, (i + 1) * M)));
const north = (x, y) => [x * ut[0][0] + y * ut[0][1], x * ut[1][0] + y * ut[1][1]];
const stations = best.map((_, i) => north(xy[i * 2], xy[i * 2 + 1]));
const stops = data.stops.filter((t) => t.main);
function locate(d) {
  let a = 0,
    b = N;
  while (b - a > 1) {
    const i = (a + b) >> 1;
    if (s[i] > d) b = i;
    else a = i;
  }
  return a;
}
let dir = 1,
  col = Math.round((M - 1) / 4),
  selected = col;
function vertex(i, j) {
  return [xy[2 * i] + left[2 * i] * A[j], xy[2 * i + 1] + left[2 * i + 1] * A[j], z[i * M + j]];
}
function sample(d, j = col) {
  d = wrap(d);
  const i = locate(d),
    b = (i + 1) % N,
    u = (d - s[i]) / (s[i + 1] - s[i]),
    p = vertex(i, j),
    q = vertex(b, j);
  return p.map((x, k) => x + (q[k] - x) * u);
}
function pose(d) {
  const p = sample(d),
    a = sample(d - 0.35 * dir),
    b = sample(d + 0.35 * dir),
    len = Math.hypot(b[0] - a[0], b[1] - a[1]),
    u = (b[0] - a[0]) / len,
    v = (b[1] - a[1]) / len,
    [e, n] = north(u, v);
  return { p, u, v, heading: ((Math.atan2(e, n) * 180) / Math.PI + 360) % 360, i: locate(wrap(d)) };
}
function longest(kind, mask = best) {
  let bestLen = 0,
    d = null;
  for (let i = 0; i < N; i++) {
    if (mask[i] !== kind || mask[idx(i - 1)] === kind) continue;
    let j = i,
      w = 0;
    while (j < i + N && mask[idx(j)] === kind) {
      w += s[idx(j) + 1] - s[idx(j)];
      j++;
    }
    if (w > bestLen) {
      bestLen = w;
      d = wrap(s[i] + w * 0.5);
    }
  }
  return d ?? (mask[0] === kind ? 0 : null);
}
let meter = longest(3) ?? longest(2) ?? 0;
function nextStop() {
  return stops
    .map((t) => ({ s: t.s, d: wrap(dir * (t.s - meter)) }))
    .map((a) => (a.d < 0.15 ? { ...a, d: a.d + L } : a))
    .sort((a, b) => a.d - b.d)[0];
}
function addEntry(name, value) {
  const option = document.createElement("option");
  option.value = value;
  option.textContent = name;
  $("jump").append(option);
}
for (const kind of [3, 2, 1, 0]) {
  const d = longest(kind);
  if (d != null) addEntry(names[kind], d);
}
addEntry("Start of loop", 0);
stops.forEach((t, i) => addEntry("Stop " + (i + 1) + " · " + fix(t.s) + " m", t.s));
$("next").disabled = !stops.length;
for (const [title, val, unit, color] of [
  ["Loop length", fix(L / 1000, 3), "km", ""],
  ["Gaussian tile", fix(cc[3]), "m", colors[3]],
  ["Additional LiDAR", fix(cc[2]), "m", colors[2]],
  ["Inferred surface", fix(cc[0] + cc[1]), "m", ""],
  ["Obstacle cells", num(support.length), "", ""],
]) {
  const box = document.createElement("div"),
    label = document.createElement("span"),
    value = document.createElement("strong"),
    suffix = document.createElement("b");
  label.textContent = title;
  value.textContent = val + " ";
  suffix.textContent = unit;
  value.style.color = color;
  value.append(suffix);
  box.append(label, value);
  $("stats").append(box);
}
text(
  "measure",
  num(N) +
    " stations · " +
    M +
    " samples across each section · " +
    num(data.triangles) +
    " road and curb triangles · " +
    stops.length +
    " through stops · " +
    (data.stops.length - stops.length) +
    " branch stops. Direct height support covers " +
    pct(cc[2] + cc[3]) +
    " of divider length. Short gaps account for " +
    fix(cc[1], 2) +
    " m and the map prior accounts for " +
    fix(cc[0], 2) +
    " m.",
);
text(
  "obstacleNote",
  "Points are centres of retained " +
    fix(data.edge * 100, 0) +
    " cm roadside obstacle cells. Brighter points indicate greater observation support. The dashed branch lies outside the lap. Absence of recorded obstacles does not establish clearance.",
);
text("digest", "Mesh SHA-256   " + data.mesh);
for (let k = 0; k < data.captures.length; k++) {
  const log = data.captures[k],
    li = document.createElement("li"),
    code = document.createElement("code");
  // A cross-section can have contributions from multiple recordings.
  let reach = 0;
  const seen = new Uint8Array(N);
  for (let i = 0; i < N; i++) {
    for (let j = 0; j < M; j++) {
      if ((src[i * M + j] >>> (k + 1)) & 1) {
        seen[i] = 1;
        reach += s[i + 1] - s[i];
        break;
      }
    }
  }
  const centre = longest(1, seen), title = "Capture " + (k + 1);
  if (centre !== null) addEntry(title + " · " + fix(reach) + " m", centre);
  li.append(title + " · " + num(log.scans) + " scans · " + log.duration + " s · " + fix(reach) + " m including overlaps");
  code.textContent = log.hash;
  li.append(code);
  $("records").append(li);
}
function sources(bits) {
  const items = bits & 1 ? ["Visual tile"] : [];
  for (let k = 0; k < data.captures.length; k++)
    if ((bits >>> (k + 1)) & 1) items.push("Capture " + (k + 1));
  return items.join(" + ") || "No direct return";
}
function strip() {
  $("strip").replaceChildren();
  for (let k = 0; k < M; k++) {
    const j = dir === 1 ? M - k - 1 : k,
      cell = document.createElement("button");
    cell.dataset.j = j;
    cell.onclick = () => {
      selected = j;
      draw();
    };
    $("strip").append(cell);
  }
}
function update(P) {
  const i = P.i,
    key = i * M + selected,
    stop = nextStop(),
    c = ev[i * M + col];
  $("station").value = fix(meter) + " m";
  $("scrub").value = fix(meter);
  if (document.activeElement !== $("meter")) $("meter").value = fix(meter);
  text("heading", fix(P.heading) + "°");
  text("height", fix(P.p[2], 2) + " m");
  text("grade", fix((sample(meter + 5 * dir)[2] - sample(meter - 5 * dir)[2]) * 10, 2) + "%");
  text("distance", stop ? fix(stop.d) + " m" : "—");
  text("current", names[c]);
  $("current").style.color = colors[c];
  text("relation", "Lanelet " + rel[i]);
  for (const button of $("strip").children) {
    const j = Number(button.dataset.j),
      q = i * M + j;
    button.style.background = colors[ev[q]];
    button.setAttribute("aria-pressed", String(j === selected));
    button.title =
      (A[j] === 0
        ? "Divider"
        : fix(Math.abs(A[j]), 2) + " m " + (A[j] * dir > 0 ? "left" : "right") + " of divider") +
      " · " +
      names[ev[q]] +
      " · " +
      fix(z[q], 2) +
      " m · " +
      sources(src[q]);
    button.setAttribute("aria-label", button.title);
  }
  const a = A[selected] * dir;
  text(
    "point",
    (a === 0 ? "Divider" : fix(Math.abs(a), 2) + " m " + (a > 0 ? "left" : "right")) +
      " · " +
      names[ev[key]] +
      " · Z " +
      fix(z[key], 2) +
      " m",
  );
  const [e, n] = north(P.p[0], P.p[1]);
  text(
    "coordinates",
    "Lane centre · EPSG " +
      data.epsg +
      " · E " +
      fix(e + data.origin[0], 2) +
      " m · N " +
      fix(n + data.origin[1], 2) +
      " m · local XYZ " +
      P.p.map((x) => fix(x, 2)).join(", ") +
      " m",
  );
  text(
    "sourcecell",
    "Selected sample at station " +
      fix(s[i], 2) +
      " m · " +
      names[ev[key]] +
      " · " +
      sources(src[key]),
  );
}
const cloud = new Map(),
  block = 16;
for (let i = 0; i < support.length; i++) {
  const x = (cells[i * 3] + 0.5) * data.edge,
    y = (cells[i * 3 + 1] + 0.5) * data.edge;
  const key = Math.floor(x / block) * 65536 + Math.floor(y / block);
  if (!cloud.has(key)) cloud.set(key, []);
  cloud.get(key).push(i);
}
function canvas(id) {
  const el = $(id),
    w = el.clientWidth,
    h = el.clientHeight,
    k = Math.min(2, devicePixelRatio || 1);
  const W = Math.round(w * k),
    H = Math.round(h * k);
  if (W !== el.width || H !== el.height) {
    el.width = W;
    el.height = H;
  }
  const ctx = el.getContext("2d");
  ctx.setTransform(k, 0, 0, k, 0, 0);
  ctx.clearRect(0, 0, w, h);
  ctx.font = mono;
  ctx.textBaseline = "middle";
  ctx.lineCap = "round";
  ctx.lineJoin = "round";
  return { ctx, w, h };
}
function line(c, path, color, width = 1, fill = false) {
  if (!path.length) return;
  c.beginPath();
  c.moveTo(...path[0]);
  for (let i = 1; i < path.length; i++) c.lineTo(...path[i]);
  if (fill) {
    c.fillStyle = color;
    c.closePath();
    c.fill();
  } else {
    c.lineWidth = width;
    c.strokeStyle = color;
    c.stroke();
  }
}
function arrow(c, x, y, angle) {
  c.save();
  c.translate(x, y);
  c.rotate(angle);
  const a = [
    [0, -12],
    [8, 9],
    [0, 5],
    [-8, 9],
    [0, -12],
  ];
  line(c, a, "#0a0b0e", 4);
  line(c, a, gold, 1, true);
  c.restore();
}
function dot(c, x, y, color, r = 3) {
  c.fillStyle = color;
  c.beginPath();
  c.arc(x, y, r, 0, Math.PI * 2);
  c.fill();
}
function label(c, x, y, value, color = sub, align = "left") {
  c.textAlign = align;
  c.strokeStyle = "#121519";
  c.lineWidth = 3;
  c.strokeText(value, x, y);
  c.fillStyle = color;
  c.fillText(value, x, y);
}
function bounds(values) {
  return [Math.min(...values), Math.max(...values)];
}
const [xmin, xmax] = bounds(stations.map((p) => p[0])),
  [ymin, ymax] = bounds(stations.map((p) => p[1]));
const base = [(xmin + xmax) / 2, (ymin + ymax) / 2];
let focus = base.slice(),
  zoom = 1,
  mapView,
  following = false,
  drag = null,
  profileBox,
  targets = [];
function drawMap(P) {
  const { ctx: c, w, h } = canvas("map"),
    k = zoom * Math.min((w - 84) / (xmax - xmin), (h - 58) / (ymax - ymin));
  const here = north(P.p[0], P.p[1]);
  if (following && zoom > 1) focus = here;
  const screen = ([e, n]) => [w / 2 + k * (e - focus[0]), h / 2 - k * (n - focus[1])];
  const unproject = ([x, y]) => [(x - w / 2) / k + focus[0], (h / 2 - y) / k + focus[1]];
  mapView = { screen, unproject, k, w, h };
  const step = [1, 2, 5, 10, 20, 50, 100, 200, 500].find((x) => k * x > 40) || 500;
  const [a, d] = unproject([0, 0]),
    [b, f] = unproject([w, h]);
  for (let i = Math.ceil(a / step) * step; i < b; i += step)
    line(c, [screen([i, d]), screen([i, f])], "#20262a");
  for (let i = Math.ceil(f / step) * step; i < d; i += step)
    line(c, [screen([a, i]), screen([b, i])], "#20262a");
  const points = stations.map(screen);
  const width = Math.max(5, k * data.width * 2);
  c.setLineDash([4, 4]);
  line(
    c,
    data.spur.map((p) => screen(north(...p))),
    "#8c9caf",
    2,
  );
  c.setLineDash([]);
  line(c, [...points, points[0]], "#080a0c", width + 4);
  for (let i = 0; i < N; ) {
    let j = i + 1;
    while (j < N && best[j] === best[i]) j++;
    const span = points.slice(i, j);
    span.push(points[j % N]);
    line(c, span, colors[best[i]], width);
    i = j;
  }
  if (width > 10) {
    c.setLineDash([3, 6]);
    line(c, [...points, points[0]], "#31415a", 1.5);
    c.setLineDash([]);
  }
  if ($("stops").checked)
    for (const t of data.stops) {
      const [u, v] = t.line.map((p) => screen(north(...p)));
      if (width > 12) line(c, [u, v], red, 3);
      else {
        const x = (u[0] + v[0]) / 2,
          y = (u[1] + v[1]) / 2;
        dot(c, x, y, "#101113", 5);
        dot(c, x, y, red, 4);
        dot(c, x, y, t.main ? "#14161a" : "#702e29", 2);
      }
    }
  const every = zoom > 14 ? 25 : zoom > 5 ? 50 : zoom > 2 ? 100 : 500;
  for (let d = 0; d < L; d += every) {
    const i = locate(d),
      [x, y] = points[i];
    if (x < -20 || x > w + 20 || y < 0 || y > h) continue;
    const side = x > w / 2 ? -1 : 1;
    dot(c, x, y, "#e4edf3", 2.2);
    label(c, x + side * (width / 2 + 9), y, d + " m", "#c6d1d9", side === 1 ? "left" : "right");
  }
  const [x, y] = screen(here);
  if (x >= 0 && x <= w && y >= 0 && y <= h) arrow(c, x, y, (P.heading * Math.PI) / 180);
  else label(c, w - 11, h - 17, "Fit to locate marker", gold, "right");
  label(c, 21, 17, "N", "#f3f3f1", "center");
  line(
    c,
    [
      [17, 36],
      [21, 25],
      [25, 36],
      [21, 34],
    ],
    "#f3f3f1",
    1,
    true,
  );
  const seg = step * k;
  line(
    c,
    [
      [14, h - 17],
      [14, h - 12],
      [14 + seg, h - 12],
      [14 + seg, h - 17],
    ],
    sub,
    1.2,
  );
  label(c, 14 + seg / 2, h - 25, step + " m", sub, "center");
  text("scale", fix(zoom, 1) + "×");
}
function selectMap(pixel) {
  const [u, v] = mapView.unproject(pixel);
  let closest = Infinity,
    target = 0;
  for (let i = 0; i < N; i++) {
    const [x, y] = stations[i],
      [x1, y1] = stations[(i + 1) % N],
      dx = x1 - x,
      dy = y1 - y;
    const f = clamp(((u - x) * dx + (v - y) * dy) / (dx * dx + dy * dy), 0, 1);
    const r = (u - x - dx * f) ** 2 + (v - y - dy * f) ** 2;
    if (r < closest) {
      target = s[i] + f * (s[i + 1] - s[i]);
      closest = r;
    }
  }
  seek(target, false);
}
function magnify(f, at) {
  const old = mapView,
    anchor = at ? old.unproject(at) : north(...sample(meter));
  const next = clamp(zoom * f, 1, 48);
  focus =
    next === 1
      ? base.slice()
      : at
        ? anchor.map((x, i) => x - ((x - focus[i]) * zoom) / next)
        : anchor;
  following = !at && next > 1;
  zoom = next;
  draw();
}
let detailScale = 1;
function drawDetail(P) {
  const { ctx: c, w, h } = canvas("detail"),
    top = $("angle").value === "top";
  const scale = detailScale * Math.min(w / 71, h / (top ? 57 : 37));
  const cos = top ? 1 : 0.76,
    sin = top ? 0 : Math.sqrt(1 - cos * cos),
    slope = top ? 1 : 0.61,
    vertical = top ? 0 : 0.793;
  const project = ([x, y, H]) => {
    x -= P.p[0];
    y -= P.p[1];
    const along = P.u * x + P.v * y,
      side = P.v * x - P.u * y;
    return [
      w * 0.47 + scale * (side * cos + along * sin),
      h * 0.56 + scale * (slope * (side * sin - along * cos) - vertical * (H - P.p[2])),
    ];
  };
  const grid = (t) => [P.p[0] + t[0], P.p[1] + t[1], P.p[2]];
  const limit = Math.ceil(Math.hypot(w, h) / scale / slope);
  const step = detailScale < 1 ? 10 : detailScale > 1.5 ? 2 : 5;
  for (let i = -Math.floor(limit / step) * step; i <= limit; i += step) {
    const q = Math.round((P.p[0] + i) / step) * step - P.p[0],
      r = Math.round((P.p[1] + i) / step) * step - P.p[1];
    line(
      c,
      [
        [q, -limit],
        [q, limit],
      ]
        .map(grid)
        .map(project),
      "#1e252c",
      1,
    );
    line(
      c,
      [
        [-limit, r],
        [limit, r],
      ]
        .map(grid)
        .map(project),
      "#1e252c",
      1,
    );
  }
  const extent = Math.ceil(limit * 2.3),
    mid = (M - 1) / 2;
  targets = [];
  let a = idx(P.i - extent),
    p0 = project(vertex(a, 0)),
    p1 = project(vertex(a, M - 1)),
    center = project(vertex(a, mid));
  const dark = ["#35414f", "#594774", "#315f58", "#285177"];
  for (let m = -extent; m < extent; m++) {
    const b = idx(P.i + m + 1),
      q0 = project(vertex(b, 0)),
      q1 = project(vertex(b, M - 1)),
      q = project(vertex(b, mid));
    if (q[0] > -scale * 6 && q[0] < w + scale * 6 && q[1] > -scale * 6 && q[1] < h + scale * 6) {
      let uniform = true;
      for (let j = 1; j < M; j++)
        if (ev[a * M + j] !== ev[a * M]) {
          uniform = false;
          break;
        }
      if (uniform) {
        const shape = [p0, q0, q1, p1];
        line(c, shape, dark[best[a]], 1, true);
        line(c, [p0, p1], dark[best[a]], 1.3);
      } else
        for (let j = 0; j < M - 1; j++) {
          const path = [
            project(vertex(a, j)),
            project(vertex(b, j)),
            project(vertex(b, j + 1)),
            project(vertex(a, j + 1)),
          ];
          const fill = dark[ev[a * M + j]];
          line(c, path, fill, 1, true);
          line(c, [path[0], path[3]], fill, 1);
        }
      line(c, [p0, q0], colors[ev[a * M]], 1.3);
      line(c, [p1, q1], colors[ev[a * M + M - 1]], 1.3);
      if (s[a] % 5 < 2.6) line(c, [center, q], "#dfe7ec", 1.2);
      targets.push([q[0], q[1], s[b]]);
    }
    a = b;
    p0 = q0;
    p1 = q1;
    center = q;
  }
  if ($("stops").checked)
    for (const t of data.stops) {
      const h = sample(t.s, mid)[2];
      line(
        c,
        t.line.map((p) => project([...p, h])),
        red,
        3,
      );
    }
  let count = 0;
  if ($("obs").checked) {
    const points = [[], [], [], []];
    const lowX = Math.floor((P.p[0] - limit) / block),
      hiX = Math.floor((P.p[0] + limit) / block),
      lowY = Math.floor((P.p[1] - limit) / block),
      hiY = Math.floor((P.p[1] + limit) / block);
    for (let ix = lowX; ix <= hiX; ix++)
      for (let iy = lowY; iy <= hiY; iy++) {
        const entries = cloud.get(ix * 65536 + iy);
        if (!entries) continue;
        for (const id of entries) {
          const [x, y] = project([
            (cells[id * 3] + 0.5) * data.edge,
            (cells[id * 3 + 1] + 0.5) * data.edge,
            (cells[id * 3 + 2] + 0.5) * data.edge,
          ]);
          if (x < 0 || x > w || y < 0 || y > h) continue;
          const k = support[id] >= 24 ? 3 : support[id] >= 12 ? 2 : support[id] >= 7 ? 1 : 0;
          points[k].push(x, y);
          count++;
        }
      }
    const r = clamp(data.edge * scale * 0.65, 1, 4);
    points.forEach((coords, k) => {
      c.fillStyle = ["#637785aa", "#7995a6b3", "#aac1cfc4", "#e3ebf3d9"][k];
      for (let i = 0; i < coords.length; i += 2)
        c.fillRect(coords[i] - r / 2, coords[i + 1] - r / 2, r, r);
    });
  }
  const axis = A.map((_, j) => project(vertex(P.i, j)));
  line(c, axis, "#ffda6baa", 1);
  dot(c, ...axis[selected], gold, 3);
  arrow(c, ...project(P.p), Math.atan2(sin, cos * slope));
  label(c, 11, h - 14, step + " m grid", "#d1d5d7");
  label(
    c,
    w - 11,
    h - 14,
    $("obs").checked ? num(count) + " obstacle cells" : "Obstacles hidden",
    "#d1d5d7",
    "right",
  );
}
let laneRange;
function drawChart() {
  const { ctx: c, w, h } = canvas("profile"),
    pad = 33,
    bottom = h - 34,
    top = 9;
  const [low, high] = laneRange,
    span = Math.max(0.01, high - low);
  const X = (d) => pad + ((w - pad - 20) * d) / L,
    Y = (v) => bottom - ((bottom - top) * (v - low)) / span;
  profileBox = { w: w - pad - 20, pad };
  const samples = best.map((_, i) => [X(s[i]), Y(z[i * M + col])]);
  samples.push([X(L), Y(z[col])]);
  line(c, [[X(0), bottom], ...samples, [X(L), bottom]], "#222932", 1, true);
  for (const v of [low, high]) {
    line(
      c,
      [
        [X(0), Y(v)],
        [X(L), Y(v)],
      ],
      "#383f46",
    );
    label(c, 2, Y(v), fix(v), sub);
  }
  for (let i = 0; i < N; ) {
    let j = i + 1;
    while (j < N && best[j] === best[i]) j++;
    c.fillStyle = colors[best[i]];
    c.fillRect(X(s[i]), bottom + 5, Math.max(1, Math.ceil(X(s[j])) - X(s[i])), 6);
    i = j;
  }
  line(c, samples, "#ced8e0", 1.4);
  for (let d = 0; d < L; d += w < 620 ? 1000 : 500) {
    const x = X(d);
    line(
      c,
      [
        [x, top],
        [x, bottom],
      ],
      "#ffffff12",
    );
    label(c, x, h - 10, d === 0 ? "0" : fix(d / 1000) + " km", sub, "center");
  }
  if ($("stops").checked) for (const t of stops) dot(c, X(t.s), bottom + 8, red, 2);
  const x = X(meter);
  line(
    c,
    [
      [x, 2],
      [x, bottom + 12],
    ],
    gold,
    1.5,
  );
  dot(c, x, Y(sample(meter)[2]), gold, 3.7);
}
function draw() {
  const p = pose(meter);
  drawMap(p);
  drawDetail(p);
  drawChart();
  update(p);
}
function mode() {
  dir = Number($("direction").value);
  col = Math.round((M - 1) * (dir === 1 ? 0.25 : 0.75));
  selected = col;
  laneRange = bounds(best.map((_, i) => z[i * M + col]));
  text("extent", laneRange.map((v) => fix(v, 2)).join(" to ") + " m");
  strip();
  draw();
}
let running = false,
  prev = 0,
  frameId = 0;
function animate(now) {
  if (!running) return;
  const elapsed = prev ? Math.min(0.15, (now - prev) / 1000) : 0;
  prev = now;
  meter = wrap(meter + elapsed * dir * Number($("speed").value));
  draw();
  frameId = requestAnimationFrame(animate);
}
function play(on) {
  running = on;
  prev = 0;
  cancelAnimationFrame(frameId);
  if (on) {
    following = zoom > 1;
    frameId = requestAnimationFrame(animate);
  }
  text("play", running ? "Ⅱ Pause" : "▶ Play");
}
function seek(value, follow = true) {
  if (!Number.isFinite(value)) return;
  play(false);
  meter = wrap(value);
  following = follow && zoom > 1;
  draw();
}
function offset(el, e) {
  const box = el.getBoundingClientRect();
  return [e.clientX - box.left, e.clientY - box.top];
}
for (const id of ["scrub", "meter"]) $(id).max = String(Math.floor(L * 10) / 10);
$("play").onclick = () => play(!running);
$("scrub").oninput = (e) => seek(Number(e.target.value));
$("meter").onchange = (e) => {
  seek(clamp(Number(e.target.value), 0, L - 0.001));
  e.target.value = fix(meter);
};
$("jump").onchange = (e) => {
  if (e.target.value !== "") seek(Number(e.target.value));
  e.target.value = "";
};
$("next").onclick = () => {
  if (stops.length) seek(nextStop().s);
};
$("direction").onchange = mode;
for (const id of ["stops", "obs", "angle"]) $(id).onchange = draw;
$("more").onclick = () => magnify(2);
$("less").onclick = () => magnify(0.5);
$("fit").onclick = () => {
  focus = base.slice();
  zoom = 1;
  detailScale = 1;
  following = false;
  draw();
};
$("map").onwheel = (e) => {
  e.preventDefault();
  magnify(Math.exp(clamp(-e.deltaY * 0.004, -0.7, 0.7)), offset($("map"), e));
};
$("map").onpointerdown = (e) => {
  const el = $("map");
  el.setPointerCapture(e.pointerId);
  drag = { start: offset(el, e), focus: focus.slice(), moved: false };
  play(false);
};
$("map").onpointermove = (e) => {
  if (!drag) return;
  const el = $("map"),
    p = offset(el, e),
    dx = p[0] - drag.start[0],
    dy = p[1] - drag.start[1];
  if (!drag.moved && Math.hypot(dx, dy) < 4) return;
  drag.moved = true;
  following = false;
  el.classList.add("drag");
  focus = [drag.focus[0] - dx / mapView.k, drag.focus[1] + dy / mapView.k];
  drawMap(pose(meter));
};
$("map").onpointerup = (e) => {
  if (drag && !drag.moved) selectMap(offset($("map"), e));
  drag = null;
  $("map").classList.remove("drag");
};
$("map").onpointercancel = () => {
  drag = null;
  $("map").classList.remove("drag");
};
$("detail").onwheel = (e) => {
  e.preventDefault();
  detailScale = clamp(detailScale * Math.exp(-e.deltaY * 0.0025), 0.6, 3.5);
  drawDetail(pose(meter));
};
$("detail").onclick = (e) => {
  const [x, y] = offset($("detail"), e);
  let dist = Infinity,
    d = meter;
  for (const [u, v, t] of targets) {
    const r = (u - x) ** 2 + (v - y) ** 2;
    if (r < dist) {
      d = t;
      dist = r;
    }
  }
  seek(d);
};
function profileSeek(e) {
  const x = offset($("profile"), e)[0];
  seek(clamp(((x - profileBox.pad) * L) / profileBox.w, 0, L - 0.1));
}
$("profile").onpointerdown = (e) => {
  $("profile").setPointerCapture(e.pointerId);
  profileSeek(e);
};
$("profile").onpointermove = (e) => {
  if ($("profile").hasPointerCapture(e.pointerId)) profileSeek(e);
};
for (const id of ["profile", "detail", "map"])
  $(id).onkeydown = (e) => {
    if (e.key === "ArrowRight" || e.key === "ArrowLeft") {
      e.preventDefault();
      seek(meter + (e.key === "ArrowRight" ? 1 : -1) * (e.shiftKey ? 10 : 1));
    } else if (e.key === " ") {
      e.preventDefault();
      play(!running);
    }
  };
$("sourceLink").onclick = () => { $("sources").open = true };
window.addEventListener("resize", draw);
document.addEventListener("visibilitychange", () => {
  if (document.hidden) play(false);
});
mode();
</script>
</body>
</html>
"""


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tile", type=Path, default=ROOT / "ring-road")
    parser.add_argument("--output", type=Path, default=ROOT / "reports/ring/inspector.html")
    args = parser.parse_args()
    page = generate(args.tile, args.output)
    print(f"{page} ({page.stat().st_size:,} bytes)")
