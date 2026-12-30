import {density, gaussian, program} from '/view.js';

const $ = (id) => document.getElementById(id);
const stage = $('road'), seek = $('seek'), go = $('go'), busy = $('busy');
const clamp = (x, a, b) => Math.min(Math.max(x, a), b);
let route, cursor = 0, playing = false, yaw = 0, pitch = 0, lens = 0.8, drag = null, previous = 0, redraw = true,
           stalled = true, failed = false, loop = false;

function stamp(seconds)
{
  const t = Math.round(seconds * 1000);
  const minutes = String(Math.floor(t / 60000)).padStart(2, '0');
  return minutes + ':' + ((t % 60000) / 1000).toFixed(3).padStart(6, '0');
}

const layers = new Map();
const repaint = () => (redraw = true);
const mix = (a, b, theta) => a.map((v, i) => v * Math.cos(theta) + b[i] * Math.sin(theta));

function camera(layer, aspect)
{
  const [r, d, f, eye] = layer.basis;
  const along = mix(f, r, yaw);
  return {
    eye,
    forward: mix(along, d, pitch),
    right: mix(r, f, -yaw),
    down: mix(d, along, -pitch),
    lens: (lens * (16 / 9)) / aspect,
  };
}

function error(e)
{
  busy.textContent = e.message || String(e);
  busy.hidden = false;
  failed = true;
  run(false);
  seek.disabled = go.disabled = $('back').disabled = $('forward').disabled = true;
  for (const node of $('bands').children) node.disabled = true;
}

async function create(layer)
{
  const node = document.createElement('canvas');
  node.style.opacity = '0';
  const gl = node.getContext('webgl2', {
    alpha: false,
    antialias: false,
    preserveDrawingBuffer: true,
  });
  if (!gl) throw Error('The Gaussian observer needs WebGL 2.');
  const p = program(gl, gaussian, density);
  const at = (name) => gl.getUniformLocation(p, name);
  const {signal} = layer.controller;
  signal.addEventListener('abort', () => {
    node.remove();
    gl.getExtension('WEBGL_lose_context')?.loseContext();
  });
  const response = await fetch('/survey-bin/' + layer.tile, {signal});
  if (!response.ok) throw Error('The selected reconstruction could not be loaded.');
  const data = await response.arrayBuffer();
  if (signal.aborted) return;
  const count = data.byteLength / 48;
  const tex = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, tex);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
  gl.texImage2D(
    gl.TEXTURE_2D,
    0,
    gl.RGBA32F,
    3072,
    count / 1024,
    0,
    gl.RGBA,
    gl.FLOAT,
    new Float32Array(data),
  );
  gl.uniform1i(at('packedData'), 0);
  const worker = new Worker('/sort.js');
  signal.addEventListener('abort', () => worker.terminate());
  worker.postMessage({scene: data, count}, [data]);
  gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
  gl.enableVertexAttribArray(0);
  gl.vertexAttribIPointer(0, 1, gl.UNSIGNED_INT, 4, 0);
  gl.vertexAttribDivisor(0, 1);
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.clearColor(0.49, 0.69, 0.91, 1);
  let previousCam = null, pending = false, n = 0, origin = null;
  worker.onmessage = ({data}) => {
    n = data.length;
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
    pending = false;
    repaint();
  };
  worker.onerror = () => error(Error('The scene sorting worker could not start.'));
  $('windows').append(node);
  layer.node = node;
  layer.draw = (row) => {
    const aspect = stage.clientWidth / Math.max(1, stage.clientHeight), w = clamp(Math.round(aspect * 720), 500, 2304),
          h = Math.round(w / aspect);
    if (node.width !== w || node.height !== h) {
      node.width = w;
      node.height = h;
      gl.viewport(0, 0, w, h);
      previousCam = null;
    }
    const cam = camera(row, aspect);
    if (
      !pending &&
      (!previousCam || Math.abs(cam.lens - previousCam.lens) > 0.005 ||
       cam.eye.some((v, i) => Math.abs(v - previousCam.eye[i]) > 0.2) ||
       cam.forward.some(
         (v, i) => Math.abs(v - previousCam.forward[i]) > 0.012,
         )))
    {
      pending = true;
      previousCam = cam;
      worker.postMessage({...cam, aspect});
    }
    if (!n) return false;
    if (pending && origin && cam.eye.some((v, i) => Math.abs(v - origin[i]) > 1.5)) return false;
    origin = cam.eye;
    gl.clear(gl.COLOR_BUFFER_BIT);
    gl.uniform3fv(at('eye'), cam.eye);
    gl.uniform3fv(at('forward'), cam.forward);
    gl.uniform3fv(at('rightDir'), cam.right);
    gl.uniform3fv(at('downDir'), cam.down);
    gl.uniform2f(at('size'), w, h);
    gl.uniform1f(at('focal'), w * cam.lens);
    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, n);
    return true;
  };
  repaint();
}

function ensure(i)
{
  let layer = layers.get(i);
  if (layer)
    layers.delete(i);
  else {
    layer = {tile: i, controller: new AbortController()};
    create(layer).catch((e) => {
      if (!layer.controller.signal.aborted) error(e);
    });
  }
  layers.set(i, layer);
  return layer;
}

function index(i)
{
  return route.order.indexOf(i) + 1;
}

function show()
{
  if (!stage.clientWidth || !stage.clientHeight) return;
  const frame = route.frames[Math.floor(cursor)];
  const wanted = frame.layers.map((r) => ensure(r.tile));
  const lookahead = route.frames[Math.min(route.frames.length - 1, Math.floor(cursor) + route.fps * 2)].layers;
  const pinned = new Set(frame.layers.map((r) => r.tile));
  for (const row of lookahead) {
    pinned.add(row.tile);
    ensure(row.tile);
  }
  // A cloud occupies both a worker and a GPU texture. Retain only the active
  // blend and its lookahead. Evict old clouds beyond a three-layer cache.
  for (const [id, layer] of layers) {
    if (layers.size <= 3) break;
    if (pinned.has(id)) continue;
    layer.controller.abort();
    layers.delete(id);
  }
  const all = frame.layers.map((row, j) => wanted[j].draw?.(row)).every(Boolean);
  stalled = !all;
  busy.hidden = all;
  if (!all) return;
  for (const layer of layers.values())
    if (layer.node) layer.node.style.opacity = '0';
  let sum = 0;
  for (const [j, row] of frame.layers.entries()) {
    sum += row.weight;
    const node = wanted[j].node;
    node.style.zIndex = j;
    node.style.opacity = row.weight / sum;
  }
  $('meta').hidden = false;
  $('pos').textContent = frame.m.toFixed(1) + ' m';
  $('region').textContent =
    frame.layers
      .map(
        (r) => 'Scene ' + index(r.tile) + (wanted.length > 1 ? ' · ' + Math.round(r.weight * 100) + '%' : ''),
        )
      .join('   /   ');
  const current = Math.floor(cursor);
  const time = stamp(current / route.fps);
  $('time').textContent = time;
  seek.value = current;
  seek.setAttribute('aria-valuetext', time + ' · ' + $('pos').textContent);
  seek.style.setProperty('--progress', (100 * current) / +seek.max + '%');
  $('back').disabled = current === 0;
  $('forward').disabled = current === +seek.max;
  for (const button of $('bands').children) {
    const active = frame.layers.some((r) => r.tile === +button.dataset.tile);
    button.classList.toggle('current', active);
    button.setAttribute('aria-current', String(active));
  }
}

function run(on)
{
  playing = on;
  if (on && cursor >= +seek.max) cursor = 0;
  const label = on ? 'Pause' : 'Play';
  go.classList.toggle('playing', on);
  go.setAttribute('aria-label', label);
  go.title = label + ' (Space)';
  repaint();
}

function frame(now)
{
  if (failed) return;
  const dt = Math.min(0.12, (now - previous) / 1000);
  previous = now;
  if (playing && !stalled) {
    cursor = Math.min(+seek.max, cursor + dt * route.fps * +$('rate').value);
    if (cursor >= +seek.max) {
      if (loop)
        cursor = 0;
      else
        run(false);
    }
    redraw = true;
  }
  if (redraw) {
    redraw = false;
    show();
  }
  requestAnimationFrame(frame);
}

function jump(i)
{
  run(false);
  cursor = clamp(i, 0, +seek.max);
  repaint();
}

go.onclick = () => run(!playing);
seek.oninput = () => jump(+seek.value);
seek.onpointermove = (e) => {
  if (seek.disabled) return;
  const rect = seek.getBoundingClientRect();
  const x = e.clientX - rect.left;
  const ratio = clamp((x - 5.5) / Math.max(1, rect.width - 11), 0, 1);
  const i = Math.round(+seek.max * ratio);
  const tip = $('seekPreview');
  tip.textContent = stamp(i / route.fps) + ' · ' + route.frames[i].m.toFixed(1) + ' m';
  tip.hidden = false;
  const half = tip.offsetWidth / 2;
  tip.style.left = clamp(x, half, rect.width - half) + 'px';
};
seek.onpointerleave = () => ($('seekPreview').hidden = true);
$('reset').onclick = () => {
  yaw = pitch = 0;
  lens = 0.8;
  zoom(1);
};
$('back').onclick = () => jump(Math.floor(cursor) - 1);
$('forward').onclick = () => jump(Math.floor(cursor) + 1);
$('loop').onclick = () => {
  loop = !loop;
  $('loop').setAttribute('aria-pressed', String(loop));
};

function zoom(scale)
{
  lens = clamp(lens * scale, 0.67, 1.4);
  $('out').disabled = lens <= 0.67;
  $('in').disabled = lens >= 1.4;
  repaint();
}

$('in').onclick = () => zoom(1.1);
$('out').onclick = () => zoom(1 / 1.1);
if (document.fullscreenEnabled) {
  $('expand').hidden = false;
  $('expand').onclick = async () => {
    try {
      if (document.fullscreenElement)
        await document.exitFullscreen();
      else
        await $('viewer').requestFullscreen();
    } catch {
      $('expand').hidden = true;
    }
  };
  document.onfullscreenchange = () => {
    const title = document.fullscreenElement ? 'Exit full screen' : 'Full screen';
    $('expand').setAttribute('aria-label', title);
    $('expand').title = title;
  };
}
document.addEventListener('keydown', (e) => {
  if (e.altKey || e.ctrlKey || e.metaKey || go.disabled || e.target.matches('select')) return;
  if (e.code === 'KeyP' || (e.code === 'Space' && !e.target.matches('button,a'))) {
    if (!e.repeat) run(!playing);
  } else if (e.key === 'ArrowLeft')
    jump(Math.floor(cursor) - 1);
  else if (e.key === 'ArrowRight')
    jump(Math.floor(cursor) + 1);
  else if (e.key === 'Home')
    jump(0);
  else if (e.key === 'End')
    jump(+seek.max);
  else if (e.code === 'KeyR')
    $('reset').click();
  else
    return;
  e.preventDefault();
});
stage.onpointerdown = (e) => {
  drag = [e.clientX, e.clientY];
  stage.setPointerCapture(e.pointerId);
};
stage.onpointermove = (e) => {
  if (!drag) return;
  yaw = clamp(yaw - (e.clientX - drag[0]) * 0.002, -0.31, 0.31);
  pitch = clamp(pitch - (e.clientY - drag[1]) * 0.002, -0.16, 0.16);
  drag = [e.clientX, e.clientY];
  repaint();
};
stage.onlostpointercapture = () => (drag = null);
stage.onwheel = (e) => {
  e.preventDefault();
  zoom(Math.exp(-0.001 * e.deltaY));
};
new ResizeObserver(repaint).observe(stage);
document.onvisibilitychange = () => {
  if (document.hidden) run(false);
};
try {
  const response = await fetch('/survey-track');
  if (!response.ok) throw Error('No registered scene windows were found.');
  const main = await response.json();
  const tracks = [main, ...(main.strips || [])];
  route = tracks.find(
            (s) => s.key === new URLSearchParams(location.search).get('strip'),
            ) ||
    main;
  if (tracks.length > 1) {
    const picker = document.createElement('select');
    picker.setAttribute('aria-label', 'Recorded section');
    picker.title = 'Jump between fitted sections. Distances mark circuit stations.';
    for (const item of tracks) {
      const option = new Option(
        (item.direction === -1 ? 'Reverse · ' : '') + item.label,
        item.key,
      );
      option.selected = item === route;
      picker.add(option);
    }
    picker.onchange = () => {
      const url = new URL(location.href);
      if (picker.value === main.key)
        url.searchParams.delete('strip');
      else
        url.searchParams.set('strip', picker.value);
      location.assign(url.href);
    };
    document.querySelector('.surveyTools h1').replaceChildren(picker);
  }
  $('duration').textContent = '/ ' + stamp(route.seconds);
  $('extent').textContent = (route.direction === -1 ? 'Reverse pass · ' : 'Observer only · ') +
    route.frames.at(-1).m.toFixed(1) + ' m · ' + route.order.length + (route.order.length === 1 ? ' scene' : ' scenes');
  for (const tile of route.order) {
    const b = document.createElement('button');
    const label = document.createElement('span');
    label.textContent = 'Scene';
    b.append(label, String(index(tile)));
    b.setAttribute('aria-label', 'Scene ' + index(tile));
    b.dataset.tile = tile;
    const active = (r) => r.layers.some((x) => x.tile === tile && x.weight >= 0.5);
    b.style.flex = route.frames.filter(active).length;
    const start = Math.max(0, route.frames.findIndex(active));
    b.title = 'Jump to ' + stamp(start / route.fps);
    b.onclick = () => jump(start);
    $('bands').append(b);
  }
  seek.max = route.frames.length - 1;
  seek.disabled = go.disabled = false;
  busy.textContent = 'Loading Gaussian scene';
  requestAnimationFrame(frame);
} catch (e) {
  error(e);
}
