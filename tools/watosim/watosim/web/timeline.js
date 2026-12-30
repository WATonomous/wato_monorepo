// Recorded poses are read-only. Park the live state until the user returns to it.
const $ = (id) => document.getElementById(id);

export function stamp(tick)
{
  const ms = Math.round((tick * 1000) / 60);
  return (
    [Math.floor(ms / 60000), Math.floor(ms / 1000) % 60].map((n) => String(n).padStart(2, '0')).join(':') + '.' +
    String(ms % 1000).padStart(3, '0'));
}

export function createTimeline(api)
{
  let imported = false, recording = null, scans = null, parked = null, playing = false, cursor = 0, pending = null,
      version = 0, samples = [], last = -1, dirty = true, recordName = '';
  const seek = $('seek'), replay = $('replay'), live = $('live');
  const end = () => (recording ? recording.length - 1 : Math.max(0, last));

  function bars()
  {
    const c = $('historyLine'), w = c.clientWidth, h = c.clientHeight;
    if (!w || !h) return;
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
      c.width = Math.round(w * dpr);
      c.height = Math.round(h * dpr);
    }
    const g = c.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    const total = end() || 600, duration = total / 60;
    const spacing =
      [
        1 / 60,
        1 / 30,
        0.05,
        0.1,
        0.2,
        0.25,
        0.5,
        1,
        2,
        5,
        10,
        15,
        30,
        60,
        120,
        360,
      ].find((n) => (n * w) / duration > 68) ||
      360;
    g.font = '10px ui-monospace, Menlo, monospace';
    for (let i = 0; i <= (duration * 5) / spacing; i++) {
      const time = (i * spacing) / 5, x = Math.round((w * time) / duration);
      g.fillStyle = i % 5 ? '#343f4c' : '#525e6b';
      g.fillRect(x, 0, 1, i % 5 ? 4 : 9);
      if (i % 5 === 0 && x < w - 43) {
        g.fillStyle = '#9ba9ba';
        g.fillText(
          duration < 1 ? Math.round(time * 1000) + 'ms' : Number(time.toFixed(3)) + 's',
          x + 7,
          14,
        );
      }
    }
    const values = recording || samples;
    if (!values.length || !end()) return;
    g.beginPath();
    const stride = Math.max(1, Math.floor(values.length / w));
    const point = (s) => g.lineTo(
      (s.tick * w) / total,
      h - 2 - Math.max(0, Math.min(h - 17, (s.speed * (h - 17)) / 11)),
    );
    for (let j = 0; j < values.length; j += stride) point(values[j]);
    point(values.at(-1));
    g.strokeStyle = '#4a7eb3';
    g.lineWidth = 1.15;
    g.stroke();
    g.lineTo(w, h);
    g.lineTo(0, h);
    g.closePath();
    g.fillStyle = '#1f5d9690';
    g.fill();
    let prev;
    for (const s of values) {
      if (prev !== s.reason && ['red light', 'yielding'].includes(s.reason)) {
        g.fillStyle = '#ffbc66';
        g.fillRect((s.tick * w) / total, h - 15, 2, 15);
      }
      prev = s.reason;
    }
  }

  function update(s)
  {
    if (!parked && s.tick > last) {
      const {tick, speed, target, steering, error, accel, reason} = s;
      samples.push({tick, speed, target, steering, error, accel, reason});
      last = s.tick;
      dirty = true;
    }
    if (dirty) {
      bars();
      dirty = false;
    }
    seek.max = Math.max(1, end());
    seek.value = s.tick;
    seek.disabled = replay.disabled = !end();
    seek.setAttribute('aria-valuetext', stamp(s.tick));
    $('cursor').style.left = (end() ? (100 * s.tick) / end() : 0) + '%';
    $('previousFrame').disabled = s.tick === 0;
    $('nextFrame').disabled = parked ? s.tick >= end() : !!s.ended;
    live.disabled = !parked;
    live.textContent = parked ? 'Go live' : 'Live';
    $('saveRun').hidden = end() < 2 || imported;
    $('save').hidden = imported || last <= 0;
    $('traffic').hidden = !!parked;
    $('recordName').hidden = !parked;
    $('recordName').textContent = recordName || 'Run review';
    $('modes').hidden = !!parked;
    $('reset').disabled = !!parked;
    $('edit').disabled = !!parked;
    $('import').disabled = !!parked;
    $('export').disabled = !!parked;
    if (parked) {
      $('state').textContent = playing ? 'Replaying' : imported ? 'Saved run' : 'Review';
      $('hint').textContent = '';
      $('alert').textContent = '';
    }
  }

  function exit()
  {
    version++;
    imported = false;
    playing = false;
    recording = null;
    scans = null;
    pending = null;
    recordName = '';
    const p = parked;
    parked = null;
    dirty = true;
    if (p) api.display(p);
  }

  function reset()
  {
    exit();
    samples = [];
    last = -1;
    cursor = 0;
  }

  function display(t)
  {
    cursor = Math.max(0, Math.min(t, end()));
    if (cursor >= end()) playing = false;
    api.display(recording[Math.floor(cursor)]);
  }

  async function review(t, play = false)
  {
    const k = version;
    api.pause();
    if (!recording) {
      pending ??= (async () => {
        await api.idle();
        if (k !== version) return;
        const current = api.state();
        if (!current.tick) return;
        const response = await fetch('/experiment.json');
        const {states} = await response.json();
        if (k !== version) return;
        if (
          states.length !== current.tick + (current.ended ? 1 : 0) ||
          (current.ended && states.at(-1).ended !== current.ended))
          throw Error('Live session changed. Refresh to reconnect.');
        parked = current;
        recording = current.ended ? states : [...states, current];
        dirty = true;
      })();
      try {
        await pending;
      } catch (e) {
        api.notice(e.message);
      }
      if (k !== version) return;
      pending = null;
      if (!recording) return;
    }
    playing = play;
    display(t);
  }

  function toggle()
  {
    if (!recording) return;
    playing = !playing;
    display(playing && cursor >= end() ? 0 : cursor);
  }

  replay.onclick = () => review(0, true);
  $('previousFrame').onclick = () => review(api.state().tick - 1);
  $('nextFrame').onclick = () => parked ? review(api.state().tick + 1) : api.step();
  seek.oninput = () => review(+seek.value);
  seek.onpointermove = (e) => {
    if (seek.disabled) return;
    const rect = seek.getBoundingClientRect(), x = Math.max(0, Math.min(rect.width, e.clientX - rect.left)),
          t = $('hoverTime');
    t.hidden = false;
    t.textContent = stamp((end() * x) / rect.width);
    t.style.left = Math.max(44, Math.min(x, rect.width - 44)) + 'px';
  };
  seek.onpointerleave = () => {
    $('hoverTime').hidden = true;
  };
  live.onclick = exit;
  new ResizeObserver(bars).observe($('ruler'));

  async function load(
    states,
    autoplay = false,
    name = 'Saved run',
    preview = null,
  )
  {
    api.pause();
    exit();
    await api.idle();
    parked = api.state();
    recording = states;
    scans = preview;
    recordName = name;
    imported = true;
    dirty = true;
    playing = autoplay;
    display(0);
  }

  return {
    update,
    reset,
    exit,
    load,
    toggle,
    get samples() {
      return recording || samples;
    },
    get reconstructed() {
      return scans?.[Math.floor(cursor / 6)] ?? null;
    },
    get imported() {
      return imported;
    },
    get playing() {
      return playing;
    },
    get active() {
      return !!(parked || pending);
    },
    pause() {
      playing = false;
    },
    tick(dt) {
      if (playing) display(cursor + dt * 60);
    },
  };
}
