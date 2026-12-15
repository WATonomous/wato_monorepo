// The plot reads the same samples as the transport; a scrub never generates new telemetry.
export function createPlot()
{
  const c = document.getElementById('plot'), menu = document.getElementById('channel'),
        value = document.getElementById('plotValue');
  const legend = document.getElementById('legend').children;
  const names = {
    speed: 'Speed',
    steering: 'Steering',
    accel: 'Acceleration',
    error: 'Lane offset',
  };
  let data = [], state = null, hover = null;

  function draw()
  {
    const w = c.clientWidth, h = c.clientHeight;
    if (!w || h < 34 || !state || !data.length) return;
    const dpr = Math.min(2, devicePixelRatio || 1);
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
      c.width = Math.round(w * dpr);
      c.height = Math.round(h * dpr);
    }
    const g = c.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    const key = menu.value, speed = key === 'speed', start = 36, end = w - 12, base = h - 22,
          total = Math.max(60, data.at(-1).tick);
    const val = (s, k) => Number.isFinite(s[k]) ? s[k] * (speed ? 3.6 : k === 'steering' ? 180 / Math.PI : 1) : NaN;
    let limit = {speed: 36, accel: 4, error: 0.2, steering: 5}[key];
    for (const s of data)
      limit = Math.max(
        limit,
        Math.abs(val(s, key)) || 0,
        speed ? Math.abs(val(s, 'target')) || 0 : 0,
      );
    const factor = limit < 1 ? 10 : limit < 8 ? 1 : 0.1;
    limit = Math.ceil(limit * factor) / factor;
    const min = speed ? 0 : -limit;
    const x = (t) => start + (t / total) * (end - start), y = (v) => base - ((base - 9) * (v - min)) / (limit - min);
    g.lineWidth = 1;
    g.fillStyle = '#a2adbc';
    g.font = '10px ui-monospace,monospace';
    for (let i = 0; i <= 4; i++) {
      const v = min + (i * (limit - min)) / 4, Y = Math.round(y(v)), X = Math.round(x((total * i) / 4));
      g.fillStyle = '#2c343f';
      g.fillRect(start, Y, end - start, 1);
      g.fillRect(X, 9, 1, base - 9);
      g.fillStyle = '#a2adbc';
      g.textAlign = 'right';
      g.fillText(String(+v.toFixed(2)), start - 6, Y + 3);
      g.textAlign = i === 4 ? 'right' : i === 0 ? 'left' : 'center';
      g.fillText(+((total * i) / 240).toFixed(2) + 's', X, h - 4);
    }
    const inspect = hover == null ? state.tick :
                                    Math.max(
                                      0,
                                      Math.min(
                                        data.at(-1).tick,
                                        (total * (hover - start)) / (end - start),
                                        ),
                                    );
    let s = state;
    if (hover != null)
      s = data.reduce(
        (a, b) => Math.abs(a.tick - inspect) < Math.abs(b.tick - inspect) ? a : b,
      );
    g.fillStyle = '#8f9fb5';
    g.fillRect(x(s.tick), 6, 1, base - 6);
    for (const k of speed ? ['target', key] : [key]) {
      g.strokeStyle = g.fillStyle = k === key ? '#4a7eb3' : '#efb56b';
      g.setLineDash(k === key ? [] : [5, 3]);
      g.lineWidth = 1.7;
      g.beginPath();
      const stride = Math.max(1, Math.floor(data.length / (2 * w)));
      for (let i = 0; i < data.length; i += stride) {
        const v = val(data[i], k);
        if (Number.isFinite(v)) g.lineTo(x(data[i].tick), y(v));
      }
      g.stroke();
      g.setLineDash([]);
      if (!Number.isFinite(val(s, k))) continue;
      g.beginPath();
      g.arc(x(s.tick), y(val(s, k)), 3.2, 0, Math.PI * 2);
      g.fill();
    }
    value.textContent =
      (s.tick / 60).toFixed(2) + 's · ' + (Number.isFinite(val(s, key)) ? val(s, key).toFixed(2) : '—');
    legend[0].textContent = names[key];
    legend[1].hidden = !speed;
  }

  menu.onchange = draw;
  c.onpointermove = (e) => {
    hover = e.clientX - c.getBoundingClientRect().left;
    draw();
  };
  c.onpointerleave = () => {
    hover = null;
    draw();
  };
  new ResizeObserver(draw).observe(c);
  return (s, samples) => {
    state = s;
    data = samples;
    draw();
  };
}
