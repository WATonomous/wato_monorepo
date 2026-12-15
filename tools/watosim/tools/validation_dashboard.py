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
"""Generate one self-contained, offline validation explorer from saved reports."""

import argparse
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np

from watosim.drive import Lane
from watosim.tile_map import TileMap


def suite(folder):
    result = json.loads((folder / "summary.json").read_text())
    payload = (folder / "cases.jsonl").read_bytes()
    if hashlib.sha256(payload).hexdigest() != result["manifest_sha256"]:
        raise ValueError(f"Manifest checksum mismatch in {folder}")
    rows = [json.loads(line) for line in payload.splitlines()]
    if len(rows) != result["count"]:
        raise ValueError("Manifest length mismatch")
    return {"summary": result, "rows": rows}


def series(folder, record):
    data = []
    with gzip.open(folder / record["trace"], "rt") as stream:
        for i, line in enumerate(stream):
            r = json.loads(line)
            if i != r["tick"]:
                raise ValueError("Missing trace tick")
            actors = []
            for a in r["actors"]:
                actors.append(
                    [
                        a["model"],
                        round(a["x"], 4),
                        round(a["y"], 4),
                        round(a["yaw"], 5),
                        a["length"],
                        a["width"],
                        a["brake"],
                    ]
                )
            data.append(
                [
                    round(r["x"], 4),
                    round(r["y"], 4),
                    round(r["yaw"], 5),
                    round(r["speed"], 4),
                    r["reason"],
                    bool(r["contacts"]),
                    actors,
                ]
            )
    if len(data) != record["ticks"]:
        raise ValueError("Truncated confirmation trace")
    return data


def build(folder, tile):
    campaigns = [suite(folder), suite(folder / "after"), suite(folder / "before")]
    previous = {
        r["id"]: r for r in campaigns[2]["summary"]["confirmed"] if "contact" in r["issues"]
    }
    after = {r["id"]: r for r in campaigns[1]["summary"]["confirmed"]}
    paired = []
    for case, r in sorted(previous.items()):
        check = after[case]
        if any(r[k] != check[k] for k in ("seed", "initial_speed", "mode", "speed", "seconds")):
            raise ValueError("Unpaired test inputs")
        paired.append(
            {
                "id": case,
                "seed": r["seed"],
                "old": series(folder / "before", r),
                "new": series(folder / "after", check),
            }
        )
    if not paired:
        raise ValueError("This report requires paired contact traces")
    lane = Lane(TileMap(tile).route)
    x = np.arange(0, 140.1, 0.25)
    data = {
        "sets": campaigns,
        "pairs": paired,
        "route": np.round(np.column_stack((x, lane.spline(x))), 4).tolist(),
    }
    raw = json.dumps(data, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")
    return PAGE.replace("__PAYLOAD__", raw)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reports", type=Path, default=Path("reports/validation13"))
    parser.add_argument("--tile", type=Path, default=Path("ring-road"))
    args = parser.parse_args()
    target = args.reports / "dashboard.html"
    target.write_text(build(args.reports, args.tile))
    print(target)


PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; img-src data:">
<title>Ring Road · WATOSim validation</title>
<style>
:root{color-scheme:dark;--bg:#101113;--pane:#17191b;--line:#303235;--sub:#BCCEE0;--accent:#D3E3F3;--red:#ff9182;--mono:ui-monospace,'SFMono-Regular',Consolas,monospace}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:#F6F8FA;font:14px/1.45 'Styrene A','StyreneA',-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;font-variant-numeric:tabular-nums}
header{border-bottom:1px solid var(--line);background:#131416}
header>div,main{width:min(1280px,95%);margin:auto}
header>div,.row,.tools,.group,.timeline,.badge,.section-title{display:flex;align-items:center;gap:12px}
header>div{height:60px}
.brand{font-weight:800;display:flex;align-items:center;letter-spacing:-.5px;font-size:17px}
.brand svg{color:var(--accent);width:32px;margin-right:9px}
.brand span{color:var(--sub);font-weight:550;margin-left:4px}
header a{color:var(--sub);font-size:13px;text-decoration:none;padding:9px 0}
header a:hover{color:white}
h1,h2,h3,p,figure{margin:0}
h1{font-size:15px;font-weight:500;padding-left:14px;border-left:1px solid #43464a}
h2{font-size:20px;font-weight:570;letter-spacing:-.5px}
h3{font-size:14px;font-weight:600}
.mute,.small,small,.mono{color:var(--sub)}
.small,small{font-size:12px}
.mono,code,.time,.num{font-family:var(--mono);font-size:12px}
.accent{color:var(--accent)}
.good{color:var(--accent)}
.bad{color:var(--red)}
.spacer{flex:1}
.stats{display:grid;grid-template-columns:repeat(5,1fr);padding:24px 0;border-bottom:1px solid var(--line)}
.stat{border-left:1px solid var(--line);padding-left:clamp(12px,2vw,32px)}
.stat:first-child{padding-left:0;border:0}
.stat strong{display:block;font-size:clamp(22px,2.5vw,32px);font-weight:520;letter-spacing:-.65px;line-height:1.28;margin:3px 0}
.stat>span{color:#c7cacf;font-size:13px}
.stat strong small{font-size:14px;font-weight:400;letter-spacing:0}
.section-title{justify-content:space-between;flex-wrap:wrap;margin:23px 0 14px}
.section-title p{margin-top:3px;color:var(--sub);font-size:13px}
.tools{gap:8px;flex-wrap:wrap}
button,input,select{border:1px solid #393c40;background:#202225;color:#F6F8FA;border-radius:6px;font:inherit;font-size:13px;padding:7px 10px;min-height:34px;max-width:100%}
select,button{cursor:pointer}
button:hover,select:hover{background:#303336}
:focus-visible{outline:2px solid var(--accent);outline-offset:3px}
button[disabled]{opacity:.45;cursor:default}
#play{background:#1F5D96;border:0;color:#F6F8FA;font-weight:650;display:flex;align-items:center;justify-content:center;gap:7px;min-width:87px}
#play:hover{box-shadow:inset 0 0 0 2px #4A7EB3}
.deck{border:1px solid #33363a;border-radius:10px;overflow:hidden;background:var(--pane)}
.views{display:grid;grid-template-columns:1fr 1fr;gap:1px;background:#34373a}
.views figure{background:var(--pane);min-width:0}
figcaption{display:flex;padding:11px 16px;gap:8px;align-items:center;font-weight:550}
figcaption .result{font-size:12px;font-weight:520;margin-left:auto}
.dot{display:inline-block;width:8px;height:8px;background:currentColor;border-radius:50%;flex-shrink:0}
canvas{display:block;width:100%}
.viewport{height:clamp(184px,18vw,250px);background:#151815}
.foot{display:flex;align-items:center;gap:10px;padding:9px 16px;font-size:12px;color:#c0c4c7}
.foot strong{color:#e5e8ea;font-weight:550;font-family:var(--mono)}
.foot span:last-child{margin-left:auto}
#graph{height:90px;cursor:crosshair;touch-action:none}
.chart{border-top:1px solid var(--line);padding:10px 15px 0;background:#151619}
.chart-title{font-size:11px;color:var(--sub);margin-bottom:3px;display:flex;gap:12px;align-items:center}
.timeline{padding:12px 16px;border-top:1px solid var(--line);gap:10px}
.timeline input{flex:1;accent-color:#4A7EB3;padding:0;cursor:pointer;min-width:30px}
.timeline .time{min-width:105px}
.timeline select{font:12px var(--mono)}
.timeline .step{min-height:32px;padding:4px 8px}
.events{border-top:1px solid var(--line);display:flex}
.events button{display:flex;align-items:center;gap:8px;flex:1;border:0;border-radius:0;background:transparent;justify-content:center;min-height:39px;font-size:12px;white-space:nowrap}
.events button+button{border-left:1px solid var(--line)}
.events button:hover{background:#282b2d}
.events .num{font-size:11px}
.legend{display:flex;gap:15px;flex-wrap:wrap;align-items:center;color:var(--sub);font-size:12px;margin-top:10px}
.legend span{display:flex;align-items:center;gap:6px}
#explore{margin-top:30px;padding-top:1px;border-top:1px solid var(--line)}
#search{min-width:150px}
.tablebox{overflow-x:auto}
table{border-collapse:collapse;width:100%;white-space:nowrap;text-align:left;font-size:13px}
td,th{padding:10px 14px;border-bottom:1px solid #2a2c2f}
td{font-family:var(--mono);font-size:12px}
td:nth-child(2),td:nth-last-child(2){font-family:inherit}
th{font-weight:500;color:var(--sub);background:#202225;font-size:12px}
th:nth-child(n+4),td:nth-child(n+4){text-align:right}
td button{font-size:12px;padding:3px 9px;min-height:26px;font-family:'Styrene A','StyreneA',-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}
tbody tr:hover{background:#212326}
.pagination{padding:12px 15px;display:flex;align-items:center;gap:10px}
.pagination button{min-height:28px;padding:3px 10px}
.details{display:grid;grid-template-columns:1fr 1fr;gap:26px;margin:26px 0 50px;color:var(--sub);font-size:13px}
.details h3{color:#e3e5e5;margin-bottom:6px}
dialog{width:min(680px,94vw);padding:22px;background:#1a1c1e;border:1px solid #424548;border-radius:10px;color:#F6F8FA}
dialog::backdrop{background:#0009}
dialog h3{margin-top:20px}
pre{white-space:pre-wrap;overflow-wrap:anywhere;background:#101113;padding:14px;border-radius:5px;font:12px/1.65 var(--mono);color:#e6e9e8}
dialog p{margin-top:10px;color:var(--sub)}
#details{gap:8px}
@media(max-width:950px){.stat>span,.stat small{font-size:11px}.foot{padding:9px 10px}.events button{font-size:11px;gap:6px}.events .num{font-size:10px}.views figcaption{font-size:12px;padding:10px}.views .result{font-size:11px}.section-title{margin-top:17px}.stats{padding:16px 0}#pairSeed{display:none}}
@media(max-width:705px){.brand{font-size:14px}.brand svg{width:26px}header>div{height:52px}header a:first-of-type,.hide-small,.step{display:none}h1{font-size:13px}.stats{grid-template-columns:repeat(3,1fr)}.stat:nth-child(n+4){display:none}.stat strong{font-size:21px}.stat{padding-left:8px}.stat>span,.stat small{font-size:10px}.views{grid-template-columns:1fr}.viewport{height:145px}.views figcaption{padding:7px 12px}.foot{padding:5px 10px}.timeline{padding:9px;gap:6px}.time,.timeline select{font-size:11px}.timeline .time{min-width:0}.timeline input{width:30px}#play{min-width:60px;padding:5px 7px}.events{display:grid;grid-template-columns:1fr 1fr}.events button{border-top:1px solid var(--line)}.details{grid-template-columns:1fr}.legend{gap:9px}#graph{height:70px}.tools>input,.tools>select{flex:1}.badge{font-size:11px}.small,small{font-size:11px}}
</style>
</head>
<body>
<header><div><div class="brand"><svg viewBox="0 0 36 24" aria-hidden="true"><path d="M1 3l9 18 8-15 8 15 9-18M10 3l3 6m10 0 3-6" stroke="currentColor" stroke-width="3.8" stroke-linejoin="round" fill="none"/></svg>WATO<span>SIM</span></div><h1>Validation</h1><span class="spacer"></span><span class="mute hide-small">Ring Road</span><a href="#compare">Replay</a><a href="#explore">All cases ↓</a></div></header>
<main>
<section class="stats" id="stats" aria-label="Independent screen results"></section>
<section id="compare">
<div class="section-title"><div><h2>Pedestrian crossing</h2><p id="paired"></p></div><div class="tools"><span id="pairSeed" class="mono"></span><select id="pair" aria-label="Paired case"></select></div></div>
<div class="deck">
<div class="views">
<figure><figcaption><i class="dot bad"></i> Lane corridor only <span class="result bad" id="oldResult"></span></figcaption><canvas class="viewport" id="old" aria-label="Original controller and traffic on the reconstructed lane"></canvas><div class="foot" id="oldFoot"></div></figure>
<figure><figcaption><i class="dot good"></i> With lateral tracking <span class="result good" id="newResult"></span></figcaption><canvas class="viewport" id="new" aria-label="Revised controller and traffic on the same lane"></canvas><div class="foot" id="newFoot"></div></figure>
</div>
<div class="chart"><div class="chart-title"><span>EVE speed · km/h</span><span class="spacer"></span><span class="bad">━ Original</span><span class="good">━ Revised</span></div><canvas id="graph" aria-label="Ego speed over time in both runs. Drag to seek."></canvas></div>
<div class="timeline">
<button id="play">▶ Play</button>
<button class="step" id="back" aria-label="Previous frame">−1f</button><button class="step" id="next" aria-label="Next frame">+1f</button>
<input id="cursor" type="range" min="0" step="1" aria-label="Drive time">
<span class="time" id="time"></span><select aria-label="Playback speed" id="rate"><option value=".5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option></select>
</div>
<div class="events" id="events"></div>
</div>
<div class="legend"><span><i class="dot" style="color:white"></i>EVE</span><span><i class="dot accent"></i>Pedestrian</span><span><i class="dot" style="color:#78a8dc"></i>Lead car</span><span><i class="dot" style="color:#cb956d"></i>Truck</span><span class="spacer"></span>Full LiDAR replay · 60 Hz physics · 10 Hz scans</div>
</section>
<section id="explore">
<div class="section-title"><div><h2>Case explorer</h2><p>Filter by scenario, compare outcomes or reproduce a run.</p></div><select id="cohort" aria-label="Test set"></select></div>
<div class="section-title"><div class="tools"><input id="search" type="search" inputmode="numeric" placeholder="Case ID or seed" aria-label="Find case ID or seed"><select id="mode" aria-label="Scenario"></select><select id="status" aria-label="Result"><option value="">All results</option><option value="flagged">Flagged</option><option value="clear">Clear</option><option value="checked">Full scan checked</option></select></div><span id="found" class="small" aria-live="polite"></span></div>
<div class="deck">
<div class="tablebox"><table><thead><tr><th>Case</th><th>Scenario</th><th>Seed</th><th>Cruise m/s</th><th>Gap m</th><th>Peak decel m/s²</th><th>Stops</th><th>Screen result</th><th>Details</th></tr></thead><tbody id="rows"></tbody></table></div>
<div class="pagination"><span id="page" class="mono"></span><span class="spacer"></span><button id="prevPage">Previous</button><button id="nextPage">Next</button></div>
</div>
<div class="details"><div><h3>What the screen measures</h3><p id="scope"></p></div><div><h3>How to read the replay</h3><p id="replayNote"></p></div></div>
</section></main>
<dialog id="detail"><div class="row"><h2 id="detailTitle"></h2><span class="spacer"></span><button id="close">Close</button></div><p id="context"></p><h3>Rerun with current code</h3><pre id="command"></pre><div class="row" id="details"><button id="copy">Copy command</button><button id="download">Save scene JSON</button><button id="viewPair">View replay</button></div><p class="small" id="detailNote"></p></dialog>
<script type="application/json" id="data">__PAYLOAD__</script>
<script>"use strict";
const el=id=>document.getElementById(id);
const db=JSON.parse(el("data").textContent);
const [main,after,before]=db.sets.map(s=>s.summary);
const fmt=n=>n.toLocaleString("en-US");
const gold="#ffda6b",red="#ff9182",accent="#D3E3F3";
const label={junction:"Signalized crossing",reactive:"Reactive traffic",merge:"Lane change",fleet:"Fleet",cycle:"Cyclist crossing"};
const put=(id,value)=>el(id).textContent=value;
function option(id,value,name){el(id).add(new Option(name,value))}
function node(tag,name="",text=""){const p=document.createElement(tag);p.className=name;p.textContent=text;return p}
function stat(title,value,detail,accent=""){
 const box=node("div","stat");box.append(node("span","",title),node("strong",accent,value),node("small","",detail));el("stats").append(box)
}
stat("Cases screened",fmt(main.count),Object.keys(main.modes).length+" scenario families","accent");
stat("Flagged cases",fmt(main.failed),fmt(main.passed)+" passed","good");
stat("Full LiDAR checks",main.confirmed.filter(r=>!r.issues.length).length+" / "+main.confirmed.length,"Selected cases");
stat("Standstills",fmt(main.metrics.stops),"Excludes tile end");
stat("Throughput",main.rate_hz.toFixed(2)+" /s",main.workers+" workers · "+main.elapsed_s.toFixed(1)+" s");
put("paired",before.metrics.contacts+" contacts before, "+after.metrics.contacts+" after across "+before.count+" matched trials.");
put("scope","The independent screen ran "+fmt(main.simulated_s)+" simulated seconds. It uses a 241-ray planar scan of moving boxes. Only "+main.confirmed.length+" of those cases ran with the full tile scanner. Gap is the smallest projected separation between EVE and a traffic footprint. This is a short simulation test on one road segment.");
put("replayNote","Both views use logged positions from full scans in the separate paired study. Each controller received "+after.confirmed.length+" full checks. The original frame freezes at contact. The revised controller responds to lateral movement in LiDAR returns. The road and icons are drawn schematically.");
for(const p of db.pairs)option("pair",p.id,"Case "+String(p.id).padStart(3,"0"));
let pair,tick=0,playing=false,started=0,startFrame=0,handle=0;
const secs=n=>(n/60).toFixed(2);
function surface(id){
 const canvas=el(id),w=canvas.clientWidth,h=canvas.clientHeight,scale=Math.min(3,devicePixelRatio||1);
 if(canvas.width!==Math.round(w*scale)||canvas.height!==Math.round(h*scale)){canvas.width=Math.round(w*scale);canvas.height=Math.round(h*scale)}
 const c=canvas.getContext("2d");c.setTransform(scale,0,0,scale,0,0);c.clearRect(0,0,w,h);
 return [c,w,h]
}
function view(id,frames,tint){
 const i=Math.min(tick,frames.length-1),[x,y,yaw,speed,reason,contact,actors]=frames[i];
 const [c,w,h]=surface(id),s=Math.min(w/39,h/15.8),centerX=x+7.4;
 const X=a=>w/2+(a-centerX)*s,Y=b=>h/2-(b-8.5)*s;
 c.fillStyle="#131b19";c.fillRect(0,0,w,h);
 c.lineWidth=1;c.strokeStyle="#202c27";
 c.beginPath();
 for(let j=0;j<145;j+=5){c.moveTo(X(j),0);c.lineTo(X(j),h)}
 for(let j=-20;j<40;j+=5){c.moveTo(0,Y(j));c.lineTo(w,Y(j))}
 c.stroke();
 function stripe(offset,weight,color,dash=[]){
   c.beginPath();c.setLineDash(dash);c.lineWidth=weight*s;c.strokeStyle=color;
   const first=Math.max(0,Math.floor((centerX-w/s*.5-1)*4)),last=Math.min(db.route.length,Math.ceil((centerX+w/s*.5+1)*4));
   for(let j=first;j<last;j++){const [u,v]=db.route[j];c.lineTo(X(u),Y(v+offset))}
   c.stroke();c.setLineDash([]);
 }
 stripe(1.85,10.8,"#303634");stripe(1.85,8.2,"#15191a");stripe(1.85,7.7,"#636a69");
 stripe(1.85,7.48,"#252a2d");stripe(1.85,.075,"#9e8a55");stripe(0,.065,"#566369",[s*.65,s*.65]);stripe(3.7,.065,"#52595f",[s*.65,s*.65]);
 c.strokeStyle=tint;c.globalAlpha=.33;c.lineWidth=s*.25;c.beginPath();
 for(let j=Math.max(0,i-90);j<=i;j++)c.lineTo(X(frames[j][0]),Y(frames[j][1]));c.stroke();c.globalAlpha=1;
 function box(a,b,l,d,r,fill){c.fillStyle=fill;c.beginPath();c.roundRect(a,b,l,d,r);c.fill()}
 function vehicle(a,b,angle,l,d,paint,braking,ego=false,truck=false){
   c.save();c.translate(X(a),Y(b));c.rotate(-angle);c.scale(s,s);
   box(-l/2+.06,-d/2+.14,l,d,.3,"#0007");
   box(-l/2,-d/2,l,d,.28,paint);
   if(truck){box(-l/2+.16,-d/2+.16,l-2.8,d-.32,.08,"#89664f");box(l/2-1.4,-d/2+.23,.7,d-.46,.08,"#383f42");for(let j=-l/2+.45;j<l/2-2.8;j+=.62)box(j,-d/2+.29,.065,d-.58,0,"#b38b72")}
   else{box(-l*.33,-d/2+.15,l*.62,d-.3,.3,"#38464f");box(-l*.22,-d/2+.25,l*.37,d-.5,.25,paint)}
   for(const side of [-1,1]){box(l/2-.2,side*d*.31-.14,.13,.28,.03,"#fff2c5");box(-l/2,side*d*.31-.18,.14,.36,.03,braking?"#ff4239":"#933e35")}
   if(ego){box(-.29,-1.02,.22,2.04,.05,"#c5ccd0");box(-.38,-.3,.48,.6,.1,"#172026")}
   c.restore()
 }
 const walker=actors.find(a=>a[0]==="commuter"||a[0]==="pedestrian");
 for(const [model,u,v,a,l,d,braking] of actors){if(!["commuter","pedestrian"].includes(model))vehicle(u,v,a,l,d,model==="truck"?"#cc9975":"#78a8dc",braking,false,model==="truck")}
 vehicle(x,y,yaw,4.12,1.82,"#f0f0ef",reason==="yielding",true);
 function text(t,u,v,color,align="left",font="11px ui-monospace,monospace"){
   c.fillStyle=color;c.textAlign=align;c.font=font;c.fillText(t,u,v)
 }
 if(walker){
   const px=X(walker[1]),py=Y(walker[2]);
   c.lineWidth=1;c.strokeStyle="#ffda6b80";c.setLineDash([3,4]);c.beginPath();c.moveTo(px,Y(14));c.lineTo(px,Y(3));c.stroke();c.setLineDash([]);
   if(contact){c.fillStyle="#ff574933";c.strokeStyle=red;c.lineWidth=2;c.beginPath();c.arc(px,py,1.04*s,0,Math.PI*2);c.fill();c.stroke()}
   c.fillStyle=gold;c.strokeStyle="#171712";c.lineWidth=1.5;c.beginPath();c.arc(px,py,Math.max(4,.35*s),0,Math.PI*2);c.fill();c.stroke();
   if(px<w-20&&px>24){text("Walker",px,19,gold,"center","bold 11px 'Styrene A','StyreneA',-apple-system,sans-serif");}
 }
 text("EVE",X(x),Y(y)+s*1.15+10,"#f8f8f6","center","bold 11px 'Styrene A','StyreneA',-apple-system,sans-serif");
 c.lineWidth=1.3;c.strokeStyle="#a9b3ae";c.beginPath();c.moveTo(13,h-18);c.lineTo(13,h-13);c.lineTo(13+s*5,h-13);c.lineTo(13+s*5,h-18);c.stroke();text("5 m",19+s*5,h-11,"#bbc3be");
 const event=contact?"Contact":reason==="yielding"?(speed<.005?"Stopped":"Yielding"):reason==="following"?"Following":"Lane tracking";
 el(id+"Foot").replaceChildren(node("strong","",(speed*3.6).toFixed(1)+" km/h"), node("span",contact?"bad":"",event),node("span","mono",(tick>i?"Held · ":"")+secs(i)+" s"));
}
function chart(){
 const [c,w,h]=surface("graph"),dx=(w-33)/(pair.new.length-1),X=i=>24+i*dx,Y=v=>h-19-(h-28)*v/48;
 c.font="10px ui-monospace,monospace";c.fillStyle="#a9afb5";
 for(let v=0;v<=40;v+=20){
   c.strokeStyle="#303338";c.lineWidth=1;c.beginPath();c.moveTo(24,Y(v));c.lineTo(w-8,Y(v));c.stroke();c.fillText(v,0,Y(v)+3);
 }
 for(let i=0;i<pair.new.length;i+=120)c.fillText((i/60)+"s",X(i)-5,h-4);
 for(const [list,color] of [[pair.new,accent],[pair.old,red]]){
   c.beginPath();c.strokeStyle=color;c.lineWidth=2;
   list.forEach((f,i)=>c.lineTo(X(i),Y(f[3]*3.6)));c.stroke();
   if(tick<list.length){c.beginPath();c.fillStyle=color;c.arc(X(tick),Y(list[tick][3]*3.6),3,0,Math.PI*2);c.fill()}
 }
 c.lineWidth=1.1;c.strokeStyle=gold;c.beginPath();c.moveTo(X(tick),0);c.lineTo(X(tick),h-12);c.stroke()
}
function draw(){
 view("old",pair.old,red);view("new",pair.new,accent);chart();
 el("cursor").value=tick;
 put("time",secs(tick)+" / "+secs(pair.new.length-1)+" s");
 el("back").disabled=tick===0;el("next").disabled=tick===pair.new.length-1;
}
function pause(){playing=false;cancelAnimationFrame(handle);put("play","▶ Play")}
function seek(n){pause();tick=Math.max(0,Math.min(pair.new.length-1,n));draw()}
function load(){
 pair=db.pairs.find(p=>p.id===Number(el("pair").value));
 el("cursor").max=pair.new.length-1;
 put("pairSeed","Seed "+pair.seed);
 const contact=pair.old.findIndex(f=>f[5]);
 const brake=frames=>frames.findIndex(f=>f[4]==="yielding");
 const stop=pair.new.findIndex((f,i)=>i>brake(pair.new)&&f[3]<.005);
 put("oldResult","Contact · "+secs(contact)+" s");
 put("newResult",pair.new.some(f=>f[5])?"Contact":"No contact");
 el("events").replaceChildren();
 for(const [label,i,cls] of [["Revised yield",brake(pair.new),"good"],["Original yield",brake(pair.old),"bad"],["Contact",contact,"bad"],["Standstill",stop,"good"]]){
  if(i<0)continue;
  const button=node("button","",label);
  button.append(node("span","num "+cls,secs(i)+" s"));button.onclick=()=>seek(i);
  el("events").append(button)
 }
 seek(contact);
}
function play(){
 if(playing){pause();return}
 if(tick===pair.new.length-1)tick=0;
 playing=true;started=performance.now();startFrame=tick;put("play","Ⅱ Pause");
 function animate(now){
  if(!playing)return;
  tick=Math.min(pair.new.length-1,Math.floor(startFrame+Math.max(0,now-started)*.06*Number(el("rate").value)));draw();
  if(tick>=pair.new.length-1)pause();else handle=requestAnimationFrame(animate)
 }
 handle=requestAnimationFrame(animate)
}
el("rate").onchange=()=>{startFrame=tick;started=performance.now()};
el("pair").onchange=load;el("play").onclick=play;el("back").onclick=()=>seek(tick-1);el("next").onclick=()=>seek(tick+1);
el("cursor").oninput=e=>seek(Number(e.target.value));
function drag(e){const b=el("graph").getBoundingClientRect();seek(Math.round((e.clientX-b.left-24)/(b.width-33)*(pair.new.length-1)))}
el("graph").onpointerdown=e=>{el("graph").setPointerCapture(e.pointerId);drag(e)};
el("graph").onpointermove=e=>{if(el("graph").hasPointerCapture(e.pointerId))drag(e)};
window.addEventListener("resize",draw);
window.addEventListener("keydown",e=>{
 if(el("detail").open||/INPUT|BUTTON|SELECT/.test(e.target.tagName))return;
 if(e.code==="Space"){e.preventDefault();play()}
 if(e.key==="ArrowRight")seek(tick+1);if(e.key==="ArrowLeft")seek(tick-1);
});
let page=0;const limit=12;
db.sets.forEach((set,i)=>option("cohort",i,["Independent screen","Paired · revised","Paired · original"][i]+"  ("+fmt(set.rows.length)+")"));
option("mode","","All scenarios");for(const [id,name] of Object.entries(label))option("mode",id,name);
function detail(r,full,set){
 pause();
 put("detailTitle","Case "+String(r.id).padStart(3,"0")+" · "+label[r.mode]);
 put("context","Seed "+r.seed+" · Initial speed "+r.initial_speed.toFixed(2)+" m/s · Cruise "+r.speed.toFixed(2)+" m/s · "+r.seconds+" s");
 const path="reports/validation13"+["","/after","/before"][set];
 put("command","uv run --locked --extra drive --python 3.11 python -m watosim.validation --replay "+path+" --case "+r.id+" --out runs/recheck-"+r.seed);
 put("detailNote",(full?"Full scan result · "+(full.issues.join(", ")||"Clear")+". ":"Only screened with the planar scanner. ")+(set===2?"The command reruns the original inputs using the revised controller. ":"")+"Scene JSON contains road users and signal timing. Apply the separate ego settings shown above.");
 el("viewPair").hidden=!(set&&db.pairs.some(p=>p.id===r.id));
 el("viewPair").onclick=()=>{el("detail").close();el("pair").value=r.id;load();el("compare").scrollIntoView()};
 el("download").onclick=()=>{
  const uri=URL.createObjectURL(new Blob([JSON.stringify(r.scene,null,2)],{type:"application/json"}));const a=document.createElement("a");a.href=uri;a.download="case-"+r.seed+".json";a.click();setTimeout(()=>URL.revokeObjectURL(uri),500)
 };
 put("copy","Copy command"); el("detail").showModal()
}
el("copy").onclick=async()=>{
 try{await navigator.clipboard.writeText(el("command").textContent);put("copy","Copied")}
 catch{const range=document.createRange();range.selectNodeContents(el("command"));const selection=window.getSelection();selection.removeAllRanges();selection.addRange(range);put("copy","Selected · copy")}
};
el("close").onclick=()=>el("detail").close();
function table(reset=true){
 if(reset)page=0;
 const set=Number(el("cohort").value),source=db.sets[set],mode=el("mode").value,status=el("status").value;
 const q=el("search").value.trim().replace(/^#/,"");
 const confirmed=new Map(source.summary.confirmed.map(r=>[r.id,r]));
 const hits=source.rows.filter(r=>(!mode||r.mode===mode)&&(!q||Number(q)===r.id||String(r.seed).startsWith(q))&&
   (!status||(status==="flagged"&&r.issues.length)||(status==="clear"&&!r.issues.length)||(status==="checked"&&confirmed.has(r.id))));
 put("found",fmt(hits.length)+" matching · "+fmt(hits.filter(r=>r.issues.length).length)+" flagged");
 const tgt=el("rows");tgt.replaceChildren();
 for(const row of hits.slice(page*limit,page*limit+limit)){
  const tr=node("tr");const outcome=row.issues.length?row.issues.join(", "):"Clear";
  for(const text of [String(row.id).padStart(3,"0"),label[row.mode],row.seed,row.speed.toFixed(2),row.clearance?.toFixed(2)??"—",row.peak_decel.toFixed(2),row.stops])tr.append(node("td","",text));
  tr.append(node("td",row.issues.length?"bad":"good",outcome));
  const td=node("td"),b=node("button","","Inspect");b.onclick=()=>detail(row,confirmed.get(row.id),set);td.append(b);tr.append(td);tgt.append(tr)
 }
 if(!hits.length){const cell=node("td","mute","No matching cases. Clear a filter or choose another test set.");cell.colSpan=9;const row=node("tr");row.append(cell);tgt.append(row)}
 put("page",hits.length?(page*limit+1)+" – "+Math.min(hits.length,(page+1)*limit)+" of "+fmt(hits.length):"0 cases");
 el("prevPage").disabled=page===0;el("nextPage").disabled=(page+1)*limit>=hits.length
}
for(const id of ["cohort","mode","status","search"])el(id).oninput=()=>table();
el("prevPage").onclick=()=>{page--;table(false)};el("nextPage").onclick=()=>{page++;table(false)};
load();table();
</script></body></html>
"""


if __name__ == "__main__":
    main()
