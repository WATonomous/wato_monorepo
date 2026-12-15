import {buildTraffic, optics} from '/vehicle.js';
// Both renderers use the current simulator pose. Gaussian support only changes RGB.
import {density, gaussian, position, program, project} from '/view.js';

const clip = (x, l, h) => Math.max(l, Math.min(h, x));
const smoother = (x) => {
  const v = clip(x, 0, 1);
  return v * v * (3 - 2 * v);
};
const dist2 = (x, y, q) => (x - q[0]) ** 2 + (y - q[1]) ** 2;

function transform(mat, v, point = false)
{
  return mat.map(
    (row) => row[0] * v[0] + row[1] * v[1] + row[2] * v[2] + (point ? row[3] : 0),
  );
}

// Nearest segment on each measured body trajectory. Blend by path support
// and cross-track distance, rejecting reversed or extrapolated viewpoints.
function support(win, cam)
{
  const [x, y, z] = cam.eye, pts = win.track;
  let nearest = 25, idx = -1, t;
  for (let i = 0; i < pts.length; i++) {
    const r = dist2(x, y, pts[i]);
    if (r < nearest) {
      nearest = r;
      idx = i;
    }
  }
  if (idx < 0) return;
  let result = null;
  nearest = 25;
  for (let j = Math.max(0, idx - 1); j <= Math.min(idx, pts.length - 2); j++) {
    const a = pts[j], b = pts[j + 1];
    const dx = b[0] - a[0], dy = b[1] - a[1], len2 = dx * dx + dy * dy;
    if (len2 < 1e-8) continue;
    const u = clip(((x - a[0]) * dx + (y - a[1]) * dy) / len2, 0, 1);
    const gap = (x - a[0] - dx * u) ** 2 + (y - a[1] - dy * u) ** 2;
    const facing = (win.direction * (dx * cam.forward[0] + dy * cam.forward[1])) / Math.sqrt(len2);
    if (gap >= nearest || facing < 0.6) continue;
    nearest = gap;
    t = a[3] + (b[3] - a[3]) * u;
    const edge = Math.min(t - pts[0][3], pts.at(-1)[3] - t);
    if (edge <= 0) continue;
    const dz = a[2] + (b[2] - a[2]) * u, M = win.transform;
    result = {
      id: win.tile,
      weight: smoother(edge / 10) * Math.exp(-0.15 * gap),
      fade: smoother(edge / 4) * smoother((5 - Math.sqrt(gap)) / 1.5),
      eye: transform(M, [x, y, z + dz], true).map((v) => v / win.scale),
      forward: transform(M, cam.forward),
      right: transform(M, cam.right),
      down: transform(M, cam.down),
      lens: cam.lens,
    };
  }
  return result;
}

async function load(id, node, repaint, fail, signal)
{
  const gl = node.getContext('webgl2', {
    alpha: false,
    antialias: false,
    preserveDrawingBuffer: true,
  });
  if (!gl) throw Error('WebGL 2 unavailable');
  const p = program(gl, gaussian, density);
  const at = (k) => gl.getUniformLocation(p, k);
  signal.addEventListener('abort', () => {
    node.remove();
    gl.getExtension('WEBGL_lose_context')?.loseContext();
  });
  const resp = await fetch('/survey-bin/' + id, {signal});
  if (!resp.ok) throw Error('Gaussian scene unavailable');
  const data = await resp.arrayBuffer(), count = data.byteLength / 48;
  if (signal.aborted) return;
  const texture = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, texture);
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
  gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
  gl.enableVertexAttribArray(0);
  gl.vertexAttribIPointer(0, 1, gl.UNSIGNED_INT, 4, 0);
  gl.vertexAttribDivisor(0, 1);
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.clearColor(0.49, 0.69, 0.91, 1);
  let last, pending, n = 0;
  const worker = new Worker('/sort.js');
  signal.addEventListener('abort', () => worker.terminate());
  worker.postMessage({scene: data, count}, [data]);
  worker.onmessage = ({data}) => {
    n = data.length;
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
    last = pending;
    pending = null;
    repaint();
  };
  worker.onerror = fail;
  node.addEventListener('webglcontextlost', fail);
  const stale = (a, b, d, yaw) => !a || Math.abs(a.aspect - b.aspect) > 0.005 ||
    a.eye.some((v, i) => Math.abs(v - b.eye[i]) > d) || a.forward.some((v, i) => Math.abs(v - b.forward[i]) > yaw);
  return (cam, w, h) => {
    const view = {...cam, aspect: w / h};
    if (!pending && stale(last, view, 0.22, 0.012)) {
      pending = view;
      worker.postMessage(view);
    }
    if (!n || stale(last, view, 2.2, 0.2)) return false;
    if (node.width !== w || node.height !== h) {
      node.width = w;
      node.height = h;
      gl.viewport(0, 0, w, h);
    }
    gl.clear(gl.COLOR_BUFFER_BIT);
    for (const [key, val] of Object.entries({
           eye: cam.eye,
           forward: cam.forward,
           rightDir: cam.right,
           downDir: cam.down,
         }))
      gl.uniform3fv(at(key), val);
    gl.uniform2f(at('size'), w, h);
    gl.uniform1f(at('focal'), w * cam.lens);
    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, n);
    return true;
  };
}

function recipes(windows, reverse, cam)
{
  const direction = reverse ? -1 : 1;
  const active = windows.filter((win) => win.direction === direction);
  const wanted = active.map((win) => support(win, cam)).filter(Boolean);
  return {active, wanted};
}

// Run on demand only. The renderer and this diagnostic apply the same heading,
// distance and boundary fades. This assumes all selected layers finish loading.
export function measureLapSupport(road)
{
  const {sections, length, width, windows} = road;
  const count = Math.ceil(length / 0.5);
  const step = length / count;

  // Match the closed divider, lane offset and yaw stencil used by RingNetwork.pose.
  // Input positions here have the same rounding as the map sent to the browser.
  function lane(s, reverse)
  {
    s = (s + length) % length;
    let i = 0, j = sections.length;
    while (i + 1 < j) {
      const k = Math.floor((i + j) / 2);
      if (sections[k][0] <= s)
        i = k;
      else
        j = k;
    }
    const a = sections[i], b = sections[j % sections.length];
    const u = (s - a[0]) / ((j === sections.length ? length : b[0]) - a[0]);
    const d = reverse ? width / 2 : -width / 2;
    const mix = (column) => (1 - u) * a[column] + u * b[column];
    return [mix(1) + mix(3) * d, mix(2) + mix(4) * d, mix(reverse ? 8 : 6)];
  }

  function poses(reverse)
  {
    return Array.from({length: count}, (_, i) => {
      const s = (i + 0.5) * step;
      const [x, y, z] = lane(s, reverse);
      const delta = reverse ? -0.35 : 0.35;
      const a = lane(s - delta, reverse), b = lane(s + delta, reverse);
      return {x, y, z, yaw: Math.atan2(b[1] - a[1], b[0] - a[0])};
    });
  }

  function summarize(values)
  {
    let opaque = 0, partial = 0, sum = 0;
    for (const a of values) {
      if (a === 1)
        opaque++;
      else if (a > 0)
        partial++;
      sum += a;
    }
    return {
      opaque_m: opaque * step,
      transition_m: partial * step,
      mesh_only_m: (count - opaque - partial) * step,
      integrated_fade_m: sum * step,
    };
  }

  const forward = poses(false), reverse = poses(true);
  const result = {circuit_m: length, samples_per_lane: count, step_m: step};
  for (const [name, id] of [['roof', 2], ['chase', 1], ]) {
    const fade = (state, backwards) => {
      const {wanted} = recipes(windows, backwards, position(state, id));
      return Math.max(0, ...wanted.map((v) => v.fade));
    };
    const up = forward.map((s) => fade(s, false));
    const down = reverse.map((s) => fade(s, true));
    result[name] = {
      increasing: summarize(up),
      decreasing: summarize(down),
      either: summarize(up.map((a, i) => Math.max(a, down[i]))),
    };
  }
  return result;
}

function renderer(stage, road, repaint)
{
  const cache = new Map();

  function ensure(id)
  {
    if (cache.has(id)) {
      const recent = cache.get(id);
      cache.delete(id);
      cache.set(id, recent);
    } else {
      const node = document.createElement('canvas');
      node.style.opacity = 0;
      stage.append(node);
      const layer = {node, controller: new AbortController()};
      cache.set(id, layer);
      const fail = () => {
        if (layer.controller.signal.aborted) return;
        layer.failed = true;
        node.style.opacity = 0;
        repaint();
      };
      load(id, node, repaint, fail, layer.controller.signal)
        .then((draw) => {
          layer.draw = draw;
          repaint();
        })
        .catch(fail);
    }
    return cache.get(id);
  }

  return (s, cam, w, h, enabled) => {
    const {active, wanted} = recipes(
      enabled ? road.windows : [],
      s.reverse,
      cam,
    );
    const visible = [];
    for (const layer of cache.values()) layer.node.style.opacity = 0;
    let failure = false;
    for (const recipe of wanted) {
      const layer = ensure(recipe.id);
      if (layer.failed)
        failure = true;
      else if (layer.draw?.(recipe, w, h))
        visible.push({node: layer.node, ...recipe});
    }
    const pinned = new Set(wanted.map((window) => window.id));
    if (wanted.length) {
      const ahead = {
        ...cam,
        eye: cam.eye.map((v, i) => v + cam.forward[i] * 18),
      };
      for (const win of active) {
        if (!support(win, ahead)) continue;
        pinned.add(win.tile);
        ensure(win.tile);
      }
    }
    // Release worker memory and GPU textures as a driver leaves a section.
    for (const [id, layer] of cache) {
      if (cache.size <= 3) break;
      if (pinned.has(id)) continue;
      layer.controller.abort();
      layer.node.remove();
      cache.delete(id);
    }
    stage.style.opacity = Math.max(0, ...visible.map((v) => v.fade));
    let total = 0;
    for (const [i, layer] of visible.entries()) {
      total += layer.weight;
      layer.node.style.zIndex = i;
      layer.node.style.opacity = layer.weight / total;
    }
    if (visible.length) return visible.length > 1 ? 'Gaussian blend' : 'Gaussian scene';
    if (wanted.length) return failure ? 'Road mesh · WebGL unavailable' : 'Loading scene';
    return 'Road mesh';
  };
}

function geometry(ctx, road, s, cam, w, h, coverage)
{
  const f = cam.forward, v = cam.right, b = cam.down, e = cam.eye, L = w * cam.lens;

  function view(x, y, z)
  {
    const u = x - e[0], v0 = y - e[1], k = z - e[2], q = u * f[0] + v0 * f[1] + k * f[2];
    if (q < 0.25 || q > 119) return null;
    const F = L / q;
    return [
      w / 2 + F * (u * v[0] + v0 * v[1]),
      h / 2 + F * (u * b[0] + v0 * b[1] + k * b[2]),
      F,
      q,
    ];
  }

  const grad = ctx.createLinearGradient(0, 0, 0, h);
  grad.addColorStop(0, '#223a50');
  grad.addColorStop(0.13, '#405870');
  grad.addColorStop(0.22, '#1a2a36');
  grad.addColorStop(1, '#10171e');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, w, h);

  function quad(a, b, c, d, color)
  {
    if (!a || !b || !c || !d) return;
    ctx.beginPath();
    for (const p of [a, b, c, d]) ctx.lineTo(p[0], p[1]);
    ctx.closePath();
    ctx.fillStyle = color;
    ctx.fill();
    ctx.strokeStyle = color;
    ctx.lineWidth = 0.6;
    ctx.stroke();
  }

  function line(a, b, color, width)
  {
    if (!a || !b) return;
    ctx.beginPath();
    ctx.moveTo(a[0], a[1]);
    ctx.lineTo(b[0], b[1]);
    ctx.strokeStyle = color;
    ctx.lineWidth = clip(width * a[2], 0.6, 14);
    ctx.stroke();
  }

  const n = road.sections.length, dir = s.reverse ? -1 : 1, d = road.width;
  let prev;
  for (let step = 218; step >= -21; --step) {
    const i = (s.index + step * dir + n) % n;
    const [station, x, y, lx, ly, a, b, z, c, g, code] = road.sections[i];
    const xyz = (off, h) => view(x + lx * off, y + ly * off, h);
    const color = code >= 2 ? coverage.measured : coverage.inferred;
    const row = [
      xyz(-d - 1.65, a + 0.14),
      xyz(-d, a + 0.14),
      xyz(-d, a),
      xyz(-d / 2, b),
      xyz(0, z),
      xyz(d / 2, c),
      xyz(d, g),
      xyz(d, g + 0.14),
      xyz(d + 1.65, g + 0.14),
    ];
    const heights = [a, g];
    if (prev) {
      ctx.globalAlpha = clip((220 - step) / 66, 0, 1);
      const shade = step % 2 !== 0 ? '#35404b' : '#36414c';
      for (let j = 0; j < 8; j++) {
        const paint = j === 0 || j === 7 ? '#475765' : j === 1 || j === 6 ? '#25313a' : shade;
        quad(prev.row[j], prev.row[j + 1], row[j + 1], row[j], paint);
      }
      for (const [j, side] of [[1, -1], [7, 1], ]) {
        line(row[j], prev.row[j], color, 0.055);
        const edge = side === 1 ? 1 : 0;
        if (i % 10 === 0) {
          const end = xyz(side * 32, heights[edge]);
          line(row[j], end, '#273744', 0.014);
        }
        for (let k = 5; k < 32; k += 5) {
          line(
            xyz(side * k, heights[edge]),
            prev.xyz(side * k, prev.heights[edge]),
            '#273744',
            0.016,
          );
        }
      }
      line(row[4], prev.row[4], '#f3d783', 0.08);
      if (road.stops.some((m) => Math.abs(station - m) < 0.25)) line(row[2], row[6], '#eff5ff', 0.23);
    }
    prev = {row, xyz, heights};
  }
  ctx.globalAlpha = 1;
  for (const set of [road.scenery, s.conservative ? road.disputed : []]) {
    const disputed = set === road.disputed;
    for (const point of set) {
      if (Math.abs(point[0] - s.x) > 78 || Math.abs(point[1] - s.y) > 78) continue;
      const p = view(...point);
      if (!p || p[0] < 0 || p[0] > w || p[1] < 0 || p[1] > h) continue;
      const r = clip(p[2] * 0.058, 1, 6);
      ctx.globalAlpha = clip(1 - p[3] / 80, 0, 0.76);
      ctx.fillStyle = disputed ? '#ff6969' : point[2] - s.z > 2.5 ? '#91e6bc' : '#56bbed';
      ctx.fillRect(p[0] - r, p[1] - r, 2 * r, 2 * r);
    }
  }
  ctx.globalAlpha = 1;
}

// Reuse the editor's detailed traffic models. Circuit mode has no dense
// background depth target, so initialize neutral lighting and empty depth.
function vehicles(repaint)
{
  const node = document.getElementById('lapCars');
  const backup = document.getElementById('lapBoxes');
  let gl, draw, started = false;

  async function prepare()
  {
    gl = node.getContext('webgl2', {
      alpha: true,
      antialias: true,
      preserveDrawingBuffer: true,
    });
    if (!gl) return;
    for (const unit of [2, 4, 5]) {
      gl.activeTexture(gl.TEXTURE0 + unit);
      gl.bindTexture(gl.TEXTURE_2D, gl.createTexture());
      gl.texImage2D(
        gl.TEXTURE_2D,
        0,
        gl.RGBA,
        1,
        1,
        0,
        gl.RGBA,
        gl.UNSIGNED_BYTE,
        new Uint8Array(unit === 5 ? [0, 0, 0, 0] : [95, 122, 138, 255]),
      );
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    }
    draw = await buildTraffic(gl, program, 1, 1, repaint, {
      origin: [0, 0],
      res: 1,
    });
    node.addEventListener('webglcontextlost', () => {
      draw = null;
      repaint();
    });
    repaint();
  }

  return (s, cam, w, h) => {
    const near = (s.actors || [])
                   .filter(
                     (a) => Math.hypot(a.x - s.x, a.y - s.y) < 65,
                   );
    if (!near.length) {
      node.hidden = backup.hidden = true;
      return;
    }
    if (!started) {
      started = true;
      prepare().catch((error) => console.warn('Traffic mesh fallback', error));
    }
    node.hidden = !draw;
    backup.hidden = !!draw;
    if (draw) {
      if (node.width !== w || node.height !== h) {
        node.width = w;
        node.height = h;
        gl.viewport(0, 0, w, h);
      }
      gl.clearColor(0, 0, 0, 0);
      gl.clear(gl.COLOR_BUFFER_BIT);
      draw(cam, near, null, optics());
      return;
    }
    if (backup.width !== w || backup.height !== h) {
      backup.width = w;
      backup.height = h;
    }
    const g = backup.getContext('2d');
    g.clearRect(0, 0, w, h);
    for (const a of near) {
      const x = Math.cos(a.yaw), y = Math.sin(a.yaw);
      const points = [];
      for (const z of [0, a.height])
        for (const i of [-1, 1])
          for (const j of [-1, 1]) {
            points.push(
              project(
                cam,
                [
                  a.x + 0.5 * (i * x * a.length - j * y * a.width),
                  a.y + 0.5 * (i * y * a.length + j * x * a.width),
                  a.z + z,
                ],
                w,
                h,
                ),
            );
          }
      if (!points.every(Boolean)) continue;
      g.strokeStyle = '#fdbf69';
      g.lineWidth = 2;
      g.fillStyle = '#fdbf692b';
      for (const f of [[0, 1, 3, 2], [4, 5, 7, 6], [0, 4, 6, 2], [1, 5, 7, 3], ]) {
        g.beginPath();
        for (const i of f) g.lineTo(points[i][0], points[i][1]);
        g.closePath();
        g.fill();
        g.stroke();
      }
    }
  };
}

export function buildLapView(road, repaint, coverage)
{
  const canvas = document.getElementById('lapBackground'), overlay = document.getElementById('lapOverlay');
  const cars = vehicles(repaint);
  const rgb = renderer(document.getElementById('lapSplats'), road, repaint);
  const plates = ['shadow', 'eve'].map((name) => {
    const im = new Image();
    im.onload = repaint;
    im.src = '/' + name + '.png';
    return im;
  });
  let lastKey = '';
  return function draw(s, chase, enabled, planned) {
    const box = canvas.getBoundingClientRect();
    if (!box.width || !box.height) return '';
    const aspect = box.width / box.height,
          h = Math.round(
            Math.min(
              880,
              2048 / aspect,
              Math.max(540, box.height * devicePixelRatio),
              ),
            ),
          w = Math.round(h * aspect);
    const cam = position(s, chase ? 1 : 2, null, w / h);
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = overlay.width = w;
      canvas.height = overlay.height = h;
    }
    cars(s, cam, w, h);
    const kind = rgb(s, cam, w, h, enabled);
    const key = [
      s.x,
      s.y,
      s.yaw,
      s.conservative,
      s.next_stop,
      s.following?.gap,
      w,
      h,
      chase,
      enabled,
      planned,
      plates.every((im) => im.complete),
    ].join(':');
    if (key !== lastKey) {
      geometry(canvas.getContext('2d'), road, s, cam, w, h, coverage);
      lastKey = key;
      const g = overlay.getContext('2d');
      g.clearRect(0, 0, w, h);
      if (planned) {
        const path = s.path.slice(
          0,
          Math.max(
            1,
            Math.floor(
              Math.min(28, s.next_stop - 1, (s.following?.gap ?? Infinity) + 1),
              ),
            ),
        );
        function edge(side)
        {
          return path
            .map(([x, y, z], i) => {
              const a = s.path[i + 1], dx = a[0] - x, dy = a[1] - y,
                    k = (side * 0.71) / Math.max(0.001, Math.hypot(dx, dy));
              return project(cam, [x - dy * k, y + dx * k, z + 0.04], w, h);
            })
            .filter(Boolean);
        }
        g.beginPath();
        for (const p of [...edge(-1), ...edge(1).reverse()]) g.lineTo(...p);
        g.fillStyle = s.next_stop < 16 ? 'rgba(248,175,63,.56)' : 'rgba(45,137,255,.52)';
        g.fill();
      }
      if (chase) {
        const ww = (h * 16) / 9;
        for (const im of plates)
          if (im.complete && im.naturalWidth) g.drawImage(im, (w - ww) / 2, 0, ww, h);
      }
    }
    return kind;
  };
}
