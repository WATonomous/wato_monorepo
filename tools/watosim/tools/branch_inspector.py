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
"""Build an offline four-policy comparison from saved Ring Road forecasts and target scans."""

import argparse
import json
from pathlib import Path

import numpy as np

ROOT = Path("reports/branches")


def load_run(run, synthetic):
    def read(path):
        return json.loads(path.read_text())

    heldout, tile = read(synthetic), read(run / "tile_scores.json")
    report = read(run / "report.json")
    with (
        np.load(run / "futures.npz", allow_pickle=False) as pred,
        np.load(run / "tile_targets.npz", allow_pickle=False) as truth,
    ):
        times = pred["time_ns"]
        scores, hits = pred["scores"], truth["hits"]
        moves = pred["relative_ego"]
        horizons = pred["horizons_s"].tolist()
        policies = pred["policies"].tolist()
        if not len(times) or not np.array_equal(times, truth["time_ns"]):
            raise ValueError("Forecast and target times must match")
        if policies != ["maintain", "brake", "left", "right"] or len(horizons) != 3:
            raise ValueError("Expected the four model policies at three horizons")
        if scores.shape != hits.shape or hits.shape != (len(times), 4, 3, 3, 36, 72):
            raise ValueError("Unexpected map shape")
        if not np.isfinite(scores).all() or not np.isfinite(moves).all():
            raise ValueError("Missing finite scores or poses")
        for suite in (tile, heldout):
            if horizons != suite["horizons_s"] or policies != suite["actions"]:
                raise ValueError("Inconsistent action or horizon labels")
        predicted = scores >= 0.5
        axes = (0, 1, 3, 4, 5)
        denom = np.maximum(1, predicted.sum(axes) + hits.sum(axes))
        f1 = 2 * (predicted & hits).sum(axes) / denom
        if not np.allclose(f1, tile["model"]["f1"], atol=1e-6):
            raise ValueError("Hit tensors disagree with the tile scorecard")
        frames = []
        for i, ns in enumerate(times):
            branch = []
            for k in range(4):
                branch.append(
                    [
                        {
                            "move": moves[i, k, h].astype(float).round(5).tolist(),
                            "pred": np.flatnonzero(predicted[i, k, h]).tolist(),
                            "hits": np.flatnonzero(hits[i, k, h]).tolist(),
                        }
                        for h in range(3)
                    ]
                )
            frames.append({"time": float(ns) * 1e-9, "branch": branch})
    groups = ("model", "rigid_persistence", "always_maintain")
    return {
        "frames": frames,
        "actions": policies,
        "horizons": horizons,
        "tile": {k: tile[k] for k in groups},
        "synthetic": {k: heldout[k] for k in groups},
        "episodes": heldout["test_episodes"],
        "seed": report["seed"],
        "traffic": report["traffic"],
        "targets": tile["target_scans"],
    }


def build(run, synthetic):
    raw = json.dumps(load_run(run, synthetic), separators=(",", ":"), allow_nan=False)
    return PAGE.replace("__PAYLOAD__", raw.replace("<", "\\u003c"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, default=ROOT / "ring-road")
    parser.add_argument("--synthetic", type=Path, default=ROOT / "metrics.json")
    parser.add_argument("--out", type=Path, default=ROOT / "inspector.html")
    args = parser.parse_args()
    args.out.write_text(build(args.run, args.synthetic))
    print(args.out)


PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'">
<title>Ring Road · Action forecasts</title>
<style>
:root{color-scheme:dark;--bg:#101113;--pane:#17191b;--line:#303235;--sub:#BCCEE0;--accent:#D3E3F3;--gold:#ffda6b;--red:#ff9182;--blue:#87bbff;--mono:ui-monospace,'SFMono-Regular',Consolas,monospace}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:#F6F8FA;font:14px/1.45 'Styrene A','StyreneA',-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;font-variant-numeric:tabular-nums}
header{border-bottom:1px solid var(--line);background:#131416}
header>div,main{width:min(1260px,95%);margin:auto}
header>div,.row,.tools,.brand,.group,.legend,figcaption,.metric,.choices{display:flex;align-items:center;gap:12px}
header>div{height:56px}
.brand{font-weight:800;letter-spacing:-.5px;font-size:17px;gap:0}
.brand svg{color:var(--accent);width:32px;margin-right:9px}
.brand span{color:var(--sub);font-weight:550;margin-left:4px}
header a{color:var(--sub);font-size:13px;text-decoration:none;padding:8px 0}
header a:hover{color:white}
h1,h2,h3,p,figure{margin:0}
h1{font-size:15px;font-weight:500;padding-left:14px;border-left:1px solid #43464a}
h2{font-size:20px;font-weight:570;letter-spacing:-.5px}
h3{font-size:15px;font-weight:600}
.mute,.small,small,.mono{color:var(--sub)}
.small,small,.legend{font-size:12px}
.mono,code,time,td,.num{font-family:var(--mono);font-size:12px}
.accent,time{color:var(--accent)}
.good{color:var(--accent)}
.bad{color:var(--red)}
.extra{color:var(--blue)}
.spacer{flex:1}
button,select{border:1px solid #393c40;background:#202225;color:#F6F8FA;border-radius:6px;font:inherit;font-size:13px;padding:7px 10px;min-height:34px;max-width:100%;cursor:pointer}
button:hover,select:hover{background:#303336}
button:focus-visible,select:focus-visible,input:focus-visible{outline:2px solid var(--accent);outline-offset:3px}
button[disabled]{opacity:.4;cursor:default}
button[aria-pressed=true]{background:#1F5D96;color:#F6F8FA;border-color:#4A7EB3;z-index:1}
.choices{gap:0}
.choices button{border-radius:0}
.choices button:first-child{border-radius:6px 0 0 6px}
.choices button:last-child{border-radius:0 6px 6px 0}
.choices button+button{margin-left:-1px}
.intro{padding:20px 0 14px;justify-content:space-between;flex-wrap:wrap}
.intro p{margin-top:4px}
.tools{padding:12px 14px;background:var(--pane);border:1px solid var(--line);border-radius:8px;gap:10px}
.group{gap:5px}
input[type=range]{flex:1;min-width:50px;accent-color:#4A7EB3;cursor:pointer;height:21px}
#play{width:83px;background:#1F5D96;color:#F6F8FA;border-color:#1F5D96}
#play:hover{border-color:#4A7EB3}
#clock{width:50px;text-align:right}
#window{min-width:58px;text-align:center}
.legend{flex-wrap:wrap;gap:15px;padding:13px 2px}
.key{display:flex;gap:6px;align-items:center}
.key i{height:9px;width:9px;border-radius:1px;background:var(--key)}
.grid{display:grid;gap:10px;grid-template-columns:repeat(4,minmax(0,1fr))}
figure{border:1px solid var(--line);border-radius:8px;overflow:hidden;background:var(--pane)}
figcaption{padding:11px 13px;justify-content:space-between;gap:5px}
.local{font-size:13px;color:var(--accent)}
.plot{background:#111417;border-top:1px solid #282b2f;border-bottom:1px solid #282b2f}
canvas{display:block;width:100%;height:clamp(302px,43vh,463px);cursor:crosshair}
.metric{justify-content:space-between;padding:10px 12px;gap:4px}
.metric span{font:12px var(--mono)}
.metric small{text-align:right}
.motion{font:12px var(--mono);color:#c6c9cd;padding:0 12px 12px}
.kicker{font-size:12px;line-height:1.5;color:var(--sub)}
.under{margin:10px 1px 20px}
#metrics{border-top:1px solid var(--line);padding:20px 0 38px}
#metrics .row{justify-content:space-between;flex-wrap:wrap}
.scroll{overflow-x:auto}
table{border-collapse:collapse;width:100%;margin:12px 0 7px;white-space:nowrap}
td,th{padding:8px 12px;border-bottom:1px solid var(--line);text-align:right}
td:first-child,th:first-child{text-align:left;padding-left:1px}
th{font-weight:480;color:var(--sub);font-size:12px}
td:first-child{font:13px 'Styrene A','StyreneA',-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}
th.set{text-align:center;color:#e4e6e8}
.sep{border-left:1px solid var(--line)}
.here{background:#1F5D9633}
.best{color:var(--accent);font-weight:650}
.conclusion{margin:12px 0 4px;font-size:14px}
@media(max-width:970px){.grid{grid-template-columns:repeat(2,minmax(0,1fr))}.legend{gap:10px}.intro{padding:14px 0}.toolLabel{display:none}.tools{flex-wrap:wrap}.motion,.metric{text-align:center}.extraInfo{display:none}.metric{justify-content:space-around}}
@media(max-width:680px){.brand{font-size:14px}.brand svg{width:26px}header>div{height:52px;gap:8px}h1{font-size:13px;padding-left:9px}header a{font-size:11px}h2{font-size:18px}canvas{height:min(70vw,370px)}.metric{padding:8px 5px}.metric span,.motion{font-size:10px}.motion{padding:0 5px 8px}.tools{padding:9px;gap:6px}.tools .group button:not(#play){display:none}#play{width:68px}#window{display:none}.grid{gap:6px}figcaption{padding:9px 6px}h3{font-size:13px}.local{font-size:11px}.intro .row{gap:6px;flex-wrap:wrap}.intro p{font-size:12px}.legend{font-size:11px}.legend .spacer{display:none}.choices button,select{font-size:12px;padding:6px 8px}.kicker{font-size:11px}td,th{padding:8px}.hide-small{display:none}.tools .choices{margin-left:auto}}
@media(max-width:480px){.tools .choices{width:100%;margin:4px 0 0}.tools .choices button{flex:1}.toolLabel{display:none}.intro .choices{flex:1}.intro .choices button{flex:1}.intro .row{width:100%}.extraInfo{display:none}}
</style>
</head>
<body>
<header><div><div class="brand"><svg viewBox="0 0 36 24" aria-hidden="true"><path d="M1 3l9 18 8-15 8 15 9-18M10 3l3 6m10 0 3-6" stroke="currentColor" stroke-width="3.8" stroke-linejoin="round" fill="none"/></svg>WATO<span>SIM</span></div><h1>Action forecasts</h1><span class="spacer"></span><span class="mute hide-small">Ring Road</span><a href="#metrics">Scores ↓</a></div></header>
<main>
<div class="intro row">
<div><h2>Four commands from the same observation</h2><p class="mute" id="case"></p></div>
<div class="row">
<div class="choices" id="layers" role="group" aria-label="Map layers"><button aria-pressed="true">Compare</button><button aria-pressed="false">Prediction</button><button aria-pressed="false">Measured</button></div>
<select id="band" aria-label="Height above ground"><option value="-1">All heights</option><option value="0">0.18–0.98 m</option><option value="1">0.98–1.78 m</option><option value="2">1.78–2.58 m</option></select>
</div></div>
<div class="tools">
<div class="group"><button id="play">▶ Play</button><button id="back" aria-label="Previous capture">‹</button><button id="next" aria-label="Next capture">›</button></div>
<time id="clock"></time>
<input type="range" id="timeline" aria-label="Sensor capture time" step="1" min="0">
<span id="window" class="mono"></span><span class="small toolLabel">Forecast horizon</span>
<div class="choices" id="horizons" role="group" aria-label="Forecast horizon"></div>
</div>
<div class="legend">
<span id="matchKey" class="key"><i style="--key:#4A7EB3"></i>Matched</span>
<span class="key"><i style="--key:var(--blue)"></i><span id="extraKey">Predicted only</span></span>
<span class="key"><i style="--key:var(--red)"></i><span id="missKey">Measured only</span></span>
<span class="key"><i style="--key:var(--gold)"></i>Ego</span><span class="mute">↑ Forward · left is positive</span>
<span class="spacer"></span><span id="due" class="mono"></span>
</div>
<div id="maps" class="grid"></div>
<p class="kicker under" id="note"></p>
<section id="metrics">
<div class="row"><div><h2>All three height bands</h2><p class="kicker" id="scope"></p></div>
<div class="choices" id="score" role="group" aria-label="Evaluation metric"><button aria-pressed="true">F1</button><button aria-pressed="false">IoU</button><button aria-pressed="false">Brier</button></div></div>
<div class="scroll"><table aria-label="Pooled scores by horizon and data source"><thead id="columns"></thead><tbody id="rows"></tbody></table></div>
<p class="conclusion" id="finding"></p>
<p class="kicker">One drive with overlapping windows. Each target is a separate simulated LiDAR scan from the indicated future pose. Rigid persistence warps the latest hits into that pose. Repeat maintain reuses one prediction for every command. A missing return cannot establish free space.</p>
</section>
</main>
<script type="application/json" id="data">__PAYLOAD__</script>
<script>
"use strict";
const el=id=>document.getElementById(id), db=JSON.parse(el('data').textContent), last=db.frames.length-1;
const put=(id,t)=>el(id).textContent=t, names=['Maintain','Brake','Left','Right'];
const make=(tag,t='',c='')=>{const e=document.createElement(tag);e.textContent=t;e.className=c;return e};
const signed=x=>(x<-.005?'−':'+')+Math.abs(x).toFixed(2);
let index=0, horizon=2, layer=0, band=-1, metric=0, timer=null;
put('case','Ring Road · '+db.traffic+' traffic · seed '+db.seed+' · one drive');
put('scope','Pooled across four actions · '+db.targets+' simulated tile scans · '+db.episodes+' synthetic holdout episodes');
el('timeline').max=last;
for(const h of db.horizons)el('horizons').append(make('button','+'+h.toFixed(1)+' s'));
function choose(id,k){
 Array.from(el(id).children).forEach((button,i)=>button.setAttribute('aria-pressed',String(i===k)));
}
function connect(id,action){
 Array.from(el(id).children).forEach((button,i)=>button.onclick=()=>{choose(id,i);action(i);update()});
}
connect('horizons',i=>horizon=i);
connect('layers',i=>layer=i);
connect('score',i=>metric=i);
choose('horizons',horizon);
el('play').disabled=last===0;
el('band').onchange=()=>{band=Number(el('band').value);update()};
const cards=names.map((name,i)=>{
 const fig=make('figure'),caption=make('figcaption'),stat=make('span','','num local'),plot=make('div','','plot'),map=make('canvas');
 const status=make('div','','metric'),details=make('div','','motion');
 map.setAttribute('role','img');caption.append(make('h3',name),stat);plot.append(map);
 fig.append(caption,plot,status,details);el('maps').append(fig);
 return {map,stat,details,status,i}
});
function cells(arr){return new Set(arr.filter(n=>band<0||Math.floor(n/2592)===band).map(n=>n%2592))}
function draw(card,f){
 const p=cells(f.pred),actuals=cells(f.hits),both=Array.from(p).filter(n=>actuals.has(n)).length;
 const n=p.size+actuals.size, f1=n?(2*both/n).toFixed(3):'—';
 const note=card.stat;note.textContent='F1 '+f1;
 const {map,status}=card, dpr=Math.min(3,window.devicePixelRatio||1);
 const w=map.clientWidth,h=map.clientHeight; if(!w||!h)return;
 map.width=Math.round(w*dpr);map.height=Math.round(h*dpr);
 const c=map.getContext('2d');c.scale(dpr,dpr);
 const scale=Math.min((w-45)/18,(h-44)/36), ox=w/2+5,oy=(h-20+36*scale)/2;
 function xpos(y){return ox-y*scale} function ypos(x){return oy-x*scale}
 function line(x1,y1,x2,y2,color,width=1){
  c.beginPath();c.moveTo(xpos(y1),ypos(x1));c.lineTo(xpos(y2),ypos(x2));c.strokeStyle=color;c.lineWidth=width;c.stroke();
 }
 c.fillStyle='#0c0f12';c.fillRect(xpos(9),ypos(36),18*scale,36*scale);
 for(let x=0;x<=36;x+=3)line(x,9,x,-9,x%6?'#1c2126':'#2c3339');
 for(let y=-9;y<=9;y+=3)line(0,y,36,y,y===0?'#585e65':'#252b30');
 c.fillStyle='#929ba2';c.font=(w<200?'9':'10')+'px ui-monospace,monospace';
 c.textAlign='right';c.textBaseline='middle';
 for(let x=0;x<=36;x+=6)c.fillText(String(x),xpos(9)-4,ypos(x));
 c.textAlign='center';
 for(let y=-6;y<=6;y+=6)c.fillText(y===0?'0':(y>0?'+6':'−6'),xpos(y),ypos(36)-9);
 c.setLineDash([3,3]);c.strokeStyle='#8a8061';c.lineWidth=1;
 c.strokeRect(xpos(1.5),ypos(15),3*scale,12.5*scale);c.setLineDash([]);
 const cell=scale/2;
 for(const n of new Set([...p,...actuals])){
  const pr=p.has(n),actual=actuals.has(n);
  if((layer===1&&!pr)||(layer===2&&!actual))continue;
  c.fillStyle=(layer===0&&pr&&actual)?'#4A7EB3':(layer===1||(layer===0&&pr))?'#87bbff':'#ff9182';
  const row=Math.floor(n/72),col=n%72;
  c.fillRect(xpos((row+1)*.5-9)+.25,ypos((col+1)*.5)+.25,cell-.5,cell-.5)
 }
 c.fillStyle='#ffda6b'; c.beginPath(); c.moveTo(ox,oy-1.7*scale); c.lineTo(ox-.8*scale,oy+.35*scale);c.lineTo(ox,oy);c.lineTo(ox+.8*scale,oy+.35*scale);c.closePath();c.fill();
 c.fillStyle='#929ba2';c.fillText('metres',ox,oy+16);
 const m=f.move;
 status.replaceChildren(make('span',both+' hit','good'),make('span',(p.size-both)+' extra','extra'),make('span',(actuals.size-both)+' miss','bad'));
 card.details.textContent=m[0].toFixed(2)+' m  '+signed(m[1])+' m  '+signed(m[2]*180/Math.PI)+'°';
 card.details.title='Future ego displacement forward, left and change in yaw · target '+m[4].toFixed(2)+' m/s · steering '+signed(m[5]*180/Math.PI)+'°';
 map.setAttribute('aria-label',names[card.i]+' at '+db.horizons[horizon]+' seconds. '+both+' matched cells, '+(p.size-both)+' predicted only, '+(actuals.size-both)+' measured only.');
 const base='Card F1 compares horizontal cells for the chosen height at a score of 0.5. Dashed box covers 2.5–15 m ahead. Footer gives forward and left displacement and yaw change.';
 map.onpointermove=e=>{
  const x=(oy-e.offsetY)/scale,y=(ox-e.offsetX)/scale;
  if(x<0||x>=36||y< -9||y>=9){put('note',base);return}
  const n=Math.floor(x*2)+72*Math.floor(y*2+18);
  function what(a){return a.has(n)?'hit':'—'}
  put('note',names[card.i]+' · '+x.toFixed(1)+' m forward · '+signed(y)+' m left · Forecast '+what(p)+' · Measured '+what(actuals)+' · Target '+m[4].toFixed(2)+' m/s at '+signed(m[5]*180/Math.PI)+'° steering')
 };
 map.onpointerleave=()=>put('note',base);
 put('note',base)
}
function table(){
 const keys=['model','rigid_persistence','always_maintain'],metricKey=['f1','iou','brier'][metric],places=metric===2?5:3;
 const head=make('tr'),hs=make('tr');head.append(make('th'));hs.append(make('th','Predictor'));
 for(const group of ['Ring Road','Synthetic holdout']){
  const th=make('th',group,'set sep');th.colSpan=3;head.append(th);
  db.horizons.forEach((t,i)=>hs.append(make('th','+'+t.toFixed(1)+' s',(i===0?'sep ':'')+(i===horizon?'here':''))))
 }
 el('columns').replaceChildren(head,hs);el('rows').replaceChildren();
 keys.forEach((k,i)=>{
  const tr=make('tr');tr.append(make('td',['Learned branches','Rigid persistence','Repeat maintain'][i]));
  for(const sample of [db.tile,db.synthetic]){
   sample[k][metricKey].forEach((v,h)=>{
    const best=(metric===2?Math.min:Math.max)(...keys.map(m=>sample[m][metricKey][h]));
    const td=make('td',v.toFixed(places),(h===0?'sep ':'')+(h===horizon?'here ':'')+(v===best?'best':''));
    tr.append(td)
   })
  }
  el('rows').append(tr)
 });
 const better=metric===2?'Lower Brier scores are better.':'Higher scores are better.';
 const a=db.tile.model[metricKey][horizon], b=db.tile.rigid_persistence[metricKey][horizon];
 const who=a===b?'The predictors tied':((a>b)!==(metric===2)?'The learned model led rigid persistence':'Rigid persistence led the learned model');
 put('finding',who+' at +'+db.horizons[horizon].toFixed(1)+' s on this drive. '+better)
}
function update(){
 const f=db.frames[index]; el('timeline').value=index;put('window',(index+1)+' / '+db.frames.length);
 put('clock',f.time.toFixed(1)+' s');put('due','Target '+(f.time+db.horizons[horizon]).toFixed(1)+' s');
 el('back').disabled=index===0;el('next').disabled=index===last;
 for(const [id,hidden] of [['matchKey',layer!==0],['extraKey',layer===2],['missKey',layer===1]]){
  const key=id==='matchKey'?el(id):el(id).parentElement;key.style.display=hidden?'none':'flex'
 }
 put('extraKey',layer===1?'Predicted':'Predicted only');put('missKey',layer===2?'Measured':'Measured only');
 cards.forEach(c=>draw(c,f.branch[c.i][horizon]));table()
}
function pause(){clearInterval(timer);timer=null;put('play','▶ Play')}
function seek(i){pause();index=Math.min(last,Math.max(0,i));update()}
function play(){
 if(timer!==null){pause();return}
 if(index===last){index=0;update()}
 put('play','Ⅱ Pause');
 timer=setInterval(()=>{index++;update();if(index===last)pause()},400)
}
el('timeline').oninput=()=>seek(Number(el('timeline').value));
el('back').onclick=()=>seek(index-1);el('next').onclick=()=>seek(index+1);el('play').onclick=play;
document.addEventListener('keydown',e=>{
 if(e.target.closest('input,button,select')||e.altKey||e.ctrlKey||e.metaKey)return;
 if(e.code==='Space'){e.preventDefault();play()}
 if(e.key==='ArrowLeft')seek(index-1);
 if(e.key==='ArrowRight')seek(index+1)
});
window.addEventListener('resize',update);
document.addEventListener('visibilitychange',()=>{if(document.hidden)pause()});
update()
</script></body></html>
"""


if __name__ == "__main__":
    main()
