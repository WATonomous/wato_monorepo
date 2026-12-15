import {createCloud} from '/cloud.js';
import {icon, icons} from '/icons.js';
import {buildLapView} from '/lap_view.js';

const $ = (id) => document.getElementById(id);
icons();
let road, state, view, auto = true, playing = false, chase = true, splats = true, planned = true;
let previous = 0, credit = 0, request = false, queued, cloud = [], redraw = true, start, dragging = false;
const keys = new Set(), strip = $('coverage'), map = $('loop'), jump = $('jump');
const scan = createCloud($('lapCloud'));
const palette = getComputedStyle(document.body);
const swatch = (name) => palette.getPropertyValue('--' + name).trim();
const measured = swatch('measured'), inferred = swatch('inferred'), windowColor = swatch('window');
const markerColor = swatch('accent');
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
const meters = (m) => m.toFixed(1) + ' m';
const redrawView = () => (redraw = true);
let mapped = [], marker, guide;

function scale(canvas)
{
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (!w || !h) return;
  const scale = Math.min(2, devicePixelRatio || 1);
  canvas.width = Math.round(w * scale);
  canvas.height = Math.round(h * scale);
  const g = canvas.getContext('2d', {willReadFrequently: canvas === map});
  g.scale(scale, scale);
  return {g, w, h};
}

function layout()
{
  if (!road) return;
  const direction = $('direction').value === 'reverse' ? -1 : 1;
  const visible = road.windows.filter((w) => w.direction === direction);
  const layout = scale(strip);
  if (layout) {
    const {g, w, h} = layout;
    const x = (m) => (m * w) / road.length;
    for (let i = 0; i < road.sections.length; i++) {
      const row = road.sections[i];
      g.fillStyle = row[10] >= 2 ? measured : inferred;
      const left = x(row[0]), right = x(road.sections[i + 1]?.[0] ?? road.length);
      g.fillRect(left, h / 2 - 3, right - left + 0.8, 6);
    }
    for (const s of road.stops) {
      g.fillStyle = '#f6f8fa';
      g.fillRect(x(s), h / 2 - 7, 1, 14);
    }
    for (const {track: t} of visible) {
      g.fillStyle = windowColor;
      g.fillRect(x(t[0][3]), h - 5, x(t.at(-1)[3] - t[0][3]), 2);
    }
  }
  const size = scale(map);
  if (!size) return;
  const {g, w, h} = size;
  g.fillStyle = '#10151b';
  g.fillRect(0, 0, w, h);
  const [[u, v], [j, k]] = road.rotation;
  const rotate = (x, y) => [x * u + y * v, -x * j - y * k];
  const rotated = road.sections.map(([, x, y]) => rotate(x, y));
  const xs = rotated.map((r) => r[0]), ys = rotated.map((r) => r[1]);
  const minX = Math.min(...xs), maxX = Math.max(...xs), minY = Math.min(...ys), maxY = Math.max(...ys);
  const unit = Math.min((w - 36) / (maxX - minX), (h - 32) / (maxY - minY));
  const pixel = ([x, y]) => [w / 2 + (x - (minX + maxX) / 2) * unit, h / 2 + (y - (minY + maxY) / 2) * unit, ];
  mapped = rotated.map(pixel);
  for (let x = (w / 2) % 25; x < w; x += 25) {
    g.fillStyle = '#1a222e';
    g.fillRect(x, 0, 0.6, h);
  }
  for (let y = (h / 2) % 25; y < h; y += 25) g.fillRect(0, y, w, 0.6);
  g.lineJoin = g.lineCap = 'round';
  g.beginPath();
  for (const p of mapped) g.lineTo(...p);
  g.closePath();
  g.lineWidth = 9;
  g.strokeStyle = '#283444';
  g.stroke();
  const nearest = (m) => mapped[Math.round((m / road.length) * mapped.length) % mapped.length];
  for (const {track: t} of visible) {
    g.lineWidth = 8;
    g.strokeStyle = windowColor;
    g.beginPath();
    for (let m = t[0][3]; m <= t.at(-1)[3]; m += 1) g.lineTo(...nearest(m));
    g.stroke();
  }
  let color = '';
  for (let i = 0; i <= mapped.length; i++) {
    const n = i % mapped.length, row = road.sections[n], newColor = row[10] >= 2 ? measured : inferred;
    if (newColor !== color) {
      if (i) {
        g.lineTo(...mapped[n]);
        g.stroke();
      }
      g.beginPath();
      g.strokeStyle = color = newColor;
      g.lineWidth = 3.4;
    }
    g.lineTo(...mapped[n]);
  }
  g.stroke();
  for (const m of road.stops) {
    const p = nearest(m);
    g.fillStyle = '#e9eef5';
    g.beginPath();
    g.arc(...p, 3.2, 0, 2 * Math.PI);
    g.fill();
    g.strokeStyle = '#162233';
    g.lineWidth = 1.3;
    g.stroke();
  }
  guide = g.getImageData(0, 0, map.width, map.height);
  marker = (s) => {
    g.putImageData(guide, 0, 0);
    for (const a of s.actors || []) {
      const pos = pixel(rotate(a.x, a.y));
      g.fillStyle = '#ff92b5';
      g.strokeStyle = '#281b31';
      g.lineWidth = 1.2;
      g.beginPath();
      g.arc(...pos, 3.6, 0, Math.PI * 2);
      g.fill();
      g.stroke();
    }
    const [x, y] = pixel(rotate(s.x, s.y));
    const [dx, dy] = rotate(Math.cos(s.yaw), Math.sin(s.yaw));
    g.save();
    g.translate(x, y);
    g.beginPath();
    g.arc(0, 0, 12, 0, 2 * Math.PI);
    g.fillStyle = markerColor;
    g.globalAlpha = 0.6;
    g.fill();
    g.globalAlpha = 1;
    g.rotate(Math.atan2(dy, dx));
    g.beginPath();
    g.moveTo(10, 0);
    g.lineTo(-6, -6);
    g.lineTo(-3, 0);
    g.lineTo(-6, 6);
    g.closePath();
    g.strokeStyle = 'white';
    g.lineWidth = 1.5;
    g.stroke();
    g.fillStyle = markerColor;
    g.fill();
    g.restore();
  };
  redraw = true;
}

function pick(e)
{
  const box = map.getBoundingClientRect(), x = e.clientX - box.left, y = e.clientY - box.top;
  let best = 20 * 20, index = -1;
  for (let j = 0; j < mapped.length; j++) {
    const d = (mapped[j][0] - x) ** 2 + (mapped[j][1] - y) ** 2;
    if (d < best) {
      best = d;
      index = j;
    }
  }
  return index >= 0 ? road.sections[index][0] : null;
}

map.onpointermove = (e) => {
  const station = pick(e);
  $('mapTip').hidden = station == null;
  if (station != null) $('mapTip').textContent = meters(station);
};
map.onpointerleave = () => {
  $('mapTip').hidden = true;
};
map.onclick = (e) => {
  const station = pick(e);
  if (station != null) reset(station);
};

function run(on)
{
  if (!state) return;
  if (on && state.contacts.length) {
    reset(start);
    return;
  }
  playing = on;
  credit = 0;
  if (!playing) keys.clear();
  redraw = true;
}

function reset(m)
{
  run(false);
  start = m;
  queued = {
    reset: true,
    reverse: $('direction').value === 'reverse',
    station: m,
    conservative: $('strict').checked,
    traffic: $('lapTraffic').checked,
  };
}

function toggle(id, on)
{
  $(id).classList.toggle('on', on);
  $(id).setAttribute('aria-pressed', String(on));
}

function camera(useChase)
{
  chase = useChase;
  toggle('chase', chase);
  toggle('roof', !chase);
  redraw = true;
}

function mode(enabled)
{
  auto = enabled;
  toggle('automatic', auto);
  toggle('manual', !auto);
  $('pedals').hidden = auto;
  if (auto) keys.clear();
  redraw = true;
}

function showStation(value)
{
  $('location').textContent = meters(value);
  $('thumb').style.left = clamp((100 * value) / road.length, 0, 99.9) + '%';
  jump.setAttribute('aria-valuetext', meters(value));
}

jump.oninput = () => {
  dragging = true;
  run(false);
  showStation(+jump.value);
};
jump.onchange = () => {
  dragging = false;
  jump.blur();
  reset(+jump.value);
};
jump.onpointercancel = () => {
  dragging = false;
  redraw = true;
};
$('rewind').onclick = () => {
  if (state) reset(start);
};
$('driveLap').onclick = () => run(!playing);
$('single').onclick = () => {
  if (!state || state.contacts.length) return;
  run(false);
  credit = 1;
};
$('lapTraffic').onchange = $('direction').onchange = $('strict').onchange = (e) => {
  e.target.blur();
  if (e.target === $('direction')) layout();
  if (state) reset(state.station);
};
$('paceLap').onchange = (e) => e.target.blur();
$('chase').onclick = () => camera(true);
$('roof').onclick = () => camera(false);
$('automatic').onclick = () => mode(true);
$('manual').onclick = () => mode(false);
$('wide').onclick = () => {
  const side = document.querySelector('aside');
  side.hidden = !side.hidden;
  icon($('wide').firstElementChild, side.hidden ? 'Minimize2' : 'Maximize2');
  $('wide').setAttribute(
    'aria-label',
    side.hidden ? 'Restore side panels' : 'Maximize view',
  );
  redraw = true;
};
$('plan').onclick = () => {
  planned = !planned;
  $('plan').classList.toggle('active', planned);
  $('plan').setAttribute('aria-pressed', String(planned));
  redraw = true;
};
$('splats').onclick = () => {
  splats = !splats;
  $('splats').classList.toggle('active', splats);
  $('splats').setAttribute('aria-pressed', String(splats));
  redraw = true;
};
$('tips').onclick = () => {
  run(false);
  $('helpLap').showModal();
};
$('hideTips').onclick = () => $('helpLap').close();
$('orthographic').onclick = () => {
  $('orthographic').textContent = scan.toggleView() ? '3D' : '2D';
};
$('recenter').onclick = () => {
  scan.reset();
  $('orthographic').textContent = '2D';
};
const commands = [
  'KeyW',
  'KeyA',
  'KeyS',
  'KeyD',
  'ArrowUp',
  'ArrowLeft',
  'ArrowDown',
  'ArrowRight',
  'Space',
];

function drive(code)
{
  mode(false);
  keys.add(code);
  if (!playing) run(true);
}

for (const b of $('pedals').children) {
  b.onpointerdown = (e) => {
    e.preventDefault();
    b.setPointerCapture(e.pointerId);
    drive(b.dataset.control);
  };
  b.onlostpointercapture = () => keys.delete(b.dataset.control);
}
addEventListener('keydown', (e) => {
  if (!state || e.altKey || e.ctrlKey || e.metaKey || $('helpLap').open || e.target.matches('select,input')) return;
  if (e.code === 'Space' && e.target.closest('button,a') && e.target.matches(':focus-visible')) return;
  if (commands.includes(e.code)) {
    e.preventDefault();
    if (!e.repeat) drive(e.code);
    return;
  }
  if (e.repeat) return;
  switch (e.code) {
    case 'KeyP':
      run(!playing);
      break;
    case 'KeyR':
      reset(start);
      break;
    case 'KeyM':
      mode(true);
      break;
    case 'Digit1':
      camera(true);
      break;
    case 'Digit2':
      camera(false);
      break;
    case 'Escape':
      if (document.querySelector('aside').hidden) $('wide').click();
      break;
  }
});
addEventListener('keyup', (e) => keys.delete(e.code));
addEventListener('blur', () => run(false));
document.addEventListener('visibilitychange', () => {
  if (document.hidden) run(false);
});
document.addEventListener('click', (e) => {
  if (e.detail && e.target.closest('button')) e.target.closest('button').blur();
});
const down = (...codes) => Number(codes.some((k) => keys.has(k)));

function fail(error)
{
  playing = false;
  $('driveLap').disabled = true;
  $('startup').hidden = false;
  $('startup').textContent = error.message || String(error);
}

async function send(cmd)
{
  request = true;
  try {
    const result = await fetch('/lap-step', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({...cmd, cloud: true}),
    });
    const packet = await result.json();
    if (!result.ok) throw Error(packet.error || 'Loop request failed');
    state = packet;
    if (cmd.reset) cloud = [];
    if (packet.cloud) cloud = packet.cloud;
    if (state.contacts.length) run(false);
    redraw = true;
  } catch (e) {
    fail(e);
  } finally
  {
    request = false;
  }
}

function show()
{
  const s = state;
  const status = s.contacts.length      ? 'Contact' :
    !playing                            ? 'Paused' :
    !auto                               ? 'Manual' :
    s.holding                           ? 'Holding' :
    s.following?.action === 'yielding'  ? 'Yielding' :
    s.following?.action === 'following' ? 'Following' :
    s.next_stop < 18                    ? 'Stopping' :
                                          'Lane tracking';
  $('action').textContent = status;
  icon($('lapState').firstElementChild, playing ? 'Play' : 'Pause');
  $('kind').textContent = view(s, chase, splats, planned);
  $('lapSpeed').textContent = Math.round(3.6 * s.speed);
  $('lapError').textContent = 'Lane offset ' + (Math.round(s.error * 100) / 100).toFixed(2) + ' m';
  $('provenance').textContent = [
    'Map grade',
    'Interpolated',
    'LiDAR height',
    'Tile height',
  ][s.evidence];
  $('provenance').style.color = s.evidence >= 2 ? measured : inferred;
  $('number').textContent = 'Lap ' + (s.completed + 1);
  $('elapsed').textContent = meters(s.progress);
  $('stops').textContent = s.stopped + ' / ' + s.missed;
  $('next').textContent = meters(s.next_stop);
  $('followRow').hidden = !s.following;
  if (s.following) {
    const f = s.following;
    const value = (v) => (v == null ? '—' : meters(v));
    $('lapGap').textContent = value(f.gap) + ' / ' + value(f.minimum);
    $('lapGap').title = f.scans + ' scans · ' + f.limited_s.toFixed(1) + ' s limited · ' + f.resumes + ' resumes';
  }
  const time = Math.floor((s.tick * 10) / road.hz);
  $('clockTime').textContent = String(Math.floor(time / 600)).padStart(2, '0') + ':' +
    String(Math.floor(time / 10) % 60).padStart(2, '0') + '.' + (time % 10);
  $('event').hidden = !s.contacts.length && s.next_stop > 24;
  $('event').textContent = s.contacts.length ? (s.contacts.includes('road_edge')                 ? 'Road edge' :
                                                  s.contacts.some((c) => c.startsWith('actor:')) ? 'Traffic contact' :
                                                                                                   'Static contact') +
      ' · Reset' :
                                               'Stop line · ' + meters(s.next_stop);
  $('hits').textContent = Math.floor(cloud.length / 3).toLocaleString('en-US') + ' points';
  if (!dragging) {
    jump.value = s.station;
    showStation(s.station);
  }
  const caption = s.contacts.length ? 'Reset' : playing ? 'Pause' : s.tick ? 'Resume' : 'Drive';
  $('driveLap').lastElementChild.textContent = caption;
  $('driveLap').setAttribute('aria-label', caption);
  icon($('driveLap').firstElementChild, playing ? 'Pause' : 'Play');
  $('single').disabled = !!s.contacts.length;
  marker?.(s);
  scan.draw({state: s, cloud, planned});
}

function frame(now)
{
  const dt = clamp((now - previous) / 1000, 0, 0.12);
  previous = now;
  if (playing) credit = Math.min(60, credit + dt * road.hz * Number($('paceLap').value));
  if (!request) {
    if (queued) {
      send(queued);
      queued = null;
    } else if (credit >= 1) {
      const ticks = Math.floor(credit);
      credit -= ticks;
      const turn = down('KeyA', 'ArrowLeft') - down('KeyD', 'ArrowRight');
      send({
        ticks,
        mode: auto ? 'auto' : 'manual',
        steer: turn * clamp(2 / (2 + state.speed), 0.15, 0.85),
        throttle: down('KeyW', 'ArrowUp'),
        brake: down('KeyS', 'Space', 'ArrowDown'),
      });
    }
  }
  if (redraw && state) {
    redraw = false;
    show();
  }
  requestAnimationFrame(frame);
}

try {
  const response = await fetch('/lap-map');
  if (!response.ok) throw Error('Full circuit geometry unavailable');
  road = await response.json();
  start = road.start;
  jump.max = road.length;
  $('total').textContent = meters(road.length);
  const pct = ((100 * road.measured) / road.length).toFixed(1);
  $('support').textContent = pct + '% measured';
  $('coverageSummary').textContent = 'A height measurement exists somewhere across the road at ' + pct +
    '% of the divider. The rest uses inferred grade. The badge shows the source at the nearest sample to EVE. Eight dots mark stop lines.';
  view = buildLapView(road, redrawView, {measured, inferred});
  await send({
    reset: true,
    station: start,
    reverse: false,
    conservative: false,
    traffic: false,
  });
  if (state) {
    $('startup').hidden = true;
    $('driveLap').disabled = jump.disabled = false;
    layout();
    const resize = new ResizeObserver(() => {
      layout();
      redraw = true;
    });
    for (const element of [$('driveView'), map, strip]) resize.observe(element);
    requestAnimationFrame(frame);
  }
} catch (e) {
  fail(e);
}
