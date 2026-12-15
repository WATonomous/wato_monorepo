// Local scan coordinates in metres, x forward and y left. The stream encodes
// height above the fitted road, so both the grid and the route use z = 0.
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
// Give low returns WATO blues, with high returns graded through white to amber.
const palette = [
  '#4a7eb3',
  '#598ec3',
  '#73a6d4',
  '#93bce1',
  '#adcae7',
  '#bccee0',
  '#d3e3f3',
  '#f6f8fa',
  '#ffe5b0',
  '#ffda79',
  '#ffbd63',
  '#ff9964',
];

// Render a compact proxy matching the 4.12 m by 1.82 m collision envelope.
// Sort its facets in the same view as the point cloud, including during orbit.
const car = [];

function shell(stations, side, top, front, rear)
{
  const ring = stations.map(([x, z, w, base]) => [[x, w, z], [x, -w, z], [x, -w, base], [x, w, base], ]);
  const face = (v, paint) => car.push({v, paint});
  for (let i = 1; i < ring.length; i++) {
    const [a, b, e, f] = ring[i - 1], [c, d, g, j] = ring[i];
    face([a, b, d, c], top[i - 1]);
    face([a, f, j, c], side);
    face([b, e, g, d], side);
  }
  face(ring[0], rear);
  face(ring.at(-1), front);
}

// Bumpers, bonnet, roof, rear pane and windshield.
shell(
  [
    [-2.06, 0.72, 0.71, 0.22],
    [-1.78, 0.94, 0.91, 0.22],
    [1.25, 0.93, 0.91, 0.22],
    [1.5, 0.93, 0.91, 0.22],
    [1.88, 0.85, 0.82, 0.22],
    [2.06, 0.69, 0.68, 0.27],
  ],
  '#afbed0',
  ['#ebf1f7', '#eaf1f9', '#f6fcff', '#f6fcff', '#f5fbff'],
  '#c5d2de',
  '#c3cfda',
);
shell(
  [
    [-1.87, 0.94, 0.78, 0.94],
    [-1.47, 1.55, 0.72, 0.94],
    [0.37, 1.55, 0.7, 0.94],
    [1.18, 0.96, 0.78, 0.94],
  ],
  '#35475a',
  ['#21374a', '#f7fbff', '#405566'],
  '#eaf3ff',
  '#c1cddd',
);
for (const k of [-1, 1]) {
  car.push({
    v: [
      [-1.9, 0.64 * k, 0.91],
      [-1.9, 0.79 * k, 0.91],
      [-1.48, 0.71 * k, 1.56],
      [-1.48, 0.59 * k, 1.56],
    ],
    paint: '#f95347',
    decal: 0.24,
  });
  car.push({
    v: [
      [-2.07, 0.48 * k, 0.31],
      [-2.07, 0.71 * k, 0.31],
      [-2.07, 0.71 * k, 0.57],
      [-2.07, 0.48 * k, 0.57],
    ],
    paint: '#c53a37',
    decal: 0.22,
  });
  car.push({
    v: [
      [-0.63, 0.74 * k, 0.94],
      [-0.55, 0.74 * k, 1.57],
      [-0.48, 0.74 * k, 1.57],
      [-0.55, 0.74 * k, 0.94],
    ],
    paint: '#a2b5c4',
  });
  car.push({
    v: [
      [0.74, 0.72 * k, 1.13],
      [0.62, 1.04 * k, 1.06],
      [0.45, 1.04 * k, 1.16],
      [0.56, 0.72 * k, 1.16],
    ],
    paint: '#e6effa',
  });
  for (const x of [-1.285, 1.285])
    car.push({
      v: [
        [x - 0.3, 0.86 * k, 0],
        [x + 0.3, 0.86 * k, 0],
        [x + 0.3, 0.86 * k, 0.4],
        [x - 0.3, 0.86 * k, 0.4],
      ],
      paint: '#27303d',
    });
  const x = k * 0.34 - 0.24;
  car.push({
    v: [
      [x - 0.055, -0.86, 1.65],
      [x + 0.055, -0.86, 1.65],
      [x + 0.055, 0.86, 1.65],
      [x - 0.055, 0.86, 1.65],
    ],
    paint: '#52647b',
    decal: 0.35,
  });
}

export function createCloud(canvas)
{
  const ctx = canvas.getContext('2d');
  let yaw, tilt, scale, flat, drag, packet;

  function reset()
  {
    yaw = 0.18;
    tilt = 0.64;
    scale = 1;
    flat = false;
    paint();
  }

  function zoom(factor)
  {
    scale = clamp(scale * factor, 0.45, 5.5);
    paint();
  }

  function toggleView()
  {
    flat = !flat;
    paint();
    return flat;
  }

  function paint()
  {
    if (!packet) return;
    const {state, cloud, forecast, planned, review} = packet;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    const dpr = Math.min(2.5, window.devicePixelRatio || 1);
    const width = Math.round(w * dpr), height = Math.round(h * dpr);
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    ctx.setTransform(width / w, 0, 0, height / h, 0, 0);
    ctx.fillStyle = '#10151b';
    ctx.fillRect(0, 0, w, h);
    const cs = Math.cos(yaw), sn = Math.sin(yaw), c = flat ? 0 : Math.cos(tilt), s = flat ? 1 : Math.sin(tilt),
          unit = Math.min(w / 24, h / (flat ? 32 : 21)) * scale, cx = 0.5 * w, cy = (flat ? 0.72 : 0.7) * h;

    function project(x, y, z = 0)
    {
      const d = x * cs + y * sn, depth = d * c - z * s;
      const k = unit / Math.max(0.05, 1 + (flat ? 0 : depth / 30));
      return [cx + (x * sn - y * cs) * k, cy - (d * s + z * c) * k, depth, k];
    }

    function line(v, color, thickness, closed = false)
    {
      ctx.beginPath();
      for (const [u, y] of v) ctx.lineTo(u, y);
      if (closed) ctx.closePath();
      ctx.strokeStyle = color;
      ctx.lineWidth = thickness;
      ctx.stroke();
    }

    function fill(v, color)
    {
      ctx.beginPath();
      for (const [u, y] of v) ctx.lineTo(u, y);
      ctx.closePath();
      ctx.fillStyle = color;
      ctx.fill();
    }

    // Clip each grid line against the near plane before projecting it.
    for (let i = -50; i <= 50; i += 2) {
      const color = i % 10 ? '#1e2a35' : '#2c3b49';
      for (const [a, b] of [
             [
               [i, -50],
               [i, 50],
             ],
             [
               [-50, i],
               [50, i],
             ],
      ])
      {
        const p = project(...a), q = project(...b);
        if (Math.max(p[2], q[2]) < -23) continue;
        if (Math.min(p[2], q[2]) < -23) {
          const t = (-23 - p[2]) / (q[2] - p[2]);
          const cut = project(
            a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
          );
          line([p[2] < -23 ? cut : p, q[2] < -23 ? cut : q], color, 1);
        } else
          line([p, q], color, 1);
      }
    }
    const cos = Math.cos(state.yaw), sin = Math.sin(state.yaw);

    function local(x, y)
    {
      return [
        cos * (x - state.x) + sin * (y - state.y),
        cos * (y - state.y) - sin * (x - state.x),
      ];
    }

    if (planned && state.path?.length) {
      const path = state.path.map(([x, y]) => project(...local(x, y))).filter((p) => p[2] > -23);
      line(path, '#1f5d9680', 5);
      line(path, '#95c6f5', 1.5);
    }
    if (forecast) {
      for (const [x, y, p] of state.forecast?.cells || []) {
        const [u, v] = local(x, y);
        ctx.globalAlpha = clamp(0.18 + p * 0.72, 0, 1);
        fill(
          [
            [u - 0.25, v - 0.25],
            [u + 0.25, v - 0.25],
            [u + 0.25, v + 0.25],
            [u - 0.25, v + 0.25],
          ].map(([a, b]) => project(a, b)),
          '#d493ff',
        );
      }
      ctx.globalAlpha = 1;
    }
    if (!review && cloud?.length) {
      for (let i = 0; i + 2 < cloud.length; i += 3) {
        const z = cloud[i + 2] * 0.1;
        const [u, v, depth, k] = project(cloud[i] * 0.1, cloud[i + 1] * 0.1, z);
        if (depth < -23 || u < -5 || u > w + 5 || v < -5 || v > h + 5) continue;
        ctx.fillStyle = palette[clamp(
          Math.round(Math.sqrt(Math.max(0, z)) * 4.1),
          0,
          palette.length - 1,
          )];
        const r = clamp(k * 0.063, 0.7, 2.6) * (z > 0.2 ? 1.34 : 1);
        ctx.fillRect(u - r, v - r, r * 2, r * 2);
      }
    }
    const faces = car.map(({v, paint, decal = 0}) => {
      const poly = v.map(([x, y, z]) => project(x, y, z));
      const depth = poly.reduce((a, p) => a + p[2], 0) / poly.length;
      return {poly, depth: depth - decal, paint};
    });
    for (const {poly, paint} of faces.sort((a, b) => b.depth - a.depth)) {
      fill(poly, paint);
      line(poly, paint, 0.45, true);
    }
    const [u, v] = project(-0.2, 0, 1.91);
    for (const [size, color] of [[0.27, '#233349'], [0.17, '#d3e3f3'], ]) {
      ctx.beginPath();
      ctx.arc(u, v, Math.max(1, unit * size), 0, Math.PI * 2);
      ctx.fillStyle = color;
      ctx.fill();
    }
  }

  reset();
  canvas.style.touchAction = 'none';
  canvas.style.cursor = 'grab';
  canvas.addEventListener('pointerdown', (e) => {
    if (e.button !== 0 || drag) return;
    drag = {x: e.clientX, y: e.clientY, pointer: e.pointerId};
    canvas.setPointerCapture(e.pointerId);
    canvas.style.cursor = 'grabbing';
  });
  canvas.addEventListener('pointermove', (e) => {
    if (drag?.pointer !== e.pointerId) return;
    yaw += (e.clientX - drag.x) * 0.009;
    if (!flat) tilt = clamp(tilt + (e.clientY - drag.y) * 0.006, 0.17, Math.PI / 2);
    drag.x = e.clientX;
    drag.y = e.clientY;
    paint();
  });
  canvas.addEventListener('lostpointercapture', () => {
    drag = null;
    canvas.style.cursor = 'grab';
  });
  canvas.addEventListener(
    'wheel',
    (e) => {
      e.preventDefault();
      zoom(Math.exp(-0.002 * e.deltaY));
    },
    {passive: false},
  );
  new ResizeObserver(paint).observe(canvas);
  return {
    draw(data) {
      packet = data;
      paint();
    },
    reset,
    toggleView,
    zoom,
  };
}
