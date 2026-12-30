import {createEditor} from '/editor.js';
import {dockFoxglove} from '/foxglove.js';
import {icon, icons} from '/icons.js';
import {createWorkspace, notice} from '/workspace.js';

icons();
let workspace, reviewFoxglove;
import {createTimeline, stamp} from '/timeline.js';
let editor, timeline, scanHz = 10;
const idle = async () => {
  while (request) await new Promise((r) => setTimeout(r, 10));
};
import {FollowRig} from '/follow.js';
let follow;
import {buildView} from '/view.js';

const $ = (name) => document.getElementById(name);
const keys = new Set();
let meta, renderer, state, view = 1, mode = 'auto', running = false, ready = false, free, drag;
let redraw = true, reset = false, request = false, planned = true, lidar = false, predict = false, lastScan = -1,
    neutral = null;
let steering = 0, previous = performance.now(), credit = 0, cloud = [];
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));

function fail(error)
{
  console.error(error);
  running = false;
  ready = false;
  $('loading').hidden = false;
  $('loading').textContent = String(error.message || error);
}

function setMode(next)
{
  mode = next;
  for (const b of $('modes').children) {
    b.classList.toggle('on', mode === b.dataset.mode);
    b.setAttribute('aria-pressed', mode === b.dataset.mode);
  }
  if (mode === 'auto') {
    keys.clear();
    steering = 0;
  }
  redraw = true;
}

let linked = false, external = false, polling = false;

function run(on)
{
  if (!ready) return;
  if (on && timeline?.active) timeline.exit();
  if (on && (state.ended || (mode === 'auto' && state.reason === 'end of tile' && state.speed < 0.05))) reset = true;
  if (view === 3 && on) select(1);
  running = on;
  credit = 0;
  if (!on) keys.clear();
  redraw = true;
}

function restart()
{
  if (!ready || timeline.active) return;
  run(false);
  timeline.exit();
  reset = true;
  setMode('auto');
  select(1);
  lastScan = -1;
}

function select(index)
{
  if (!state || renderer?.planOnly) return;
  view = index;
  if (view === 3) {
    run(false);
    free = [state.x - 6, state.y, state.z + 3.4, state.yaw, 0.18];
  }
  for (const b of $('cameras').children) {
    b.classList.toggle('on', view === Number(b.dataset.view));
    b.setAttribute('aria-pressed', view === Number(b.dataset.view));
  }
  $('scene').style.cursor = view === 3 ? 'grab' : 'default';
  redraw = true;
}

$('traffic').onchange = () => {
  if (editor?.dirty && !confirm('Discard unapplied changes and switch scenes?')) {
    $('traffic').value = state.traffic;
    return;
  }
  restart();
};
$('run').onclick = () => {
  if (!ready) return;
  if (timeline.active) return timeline.toggle();
  if (external) {
    run(false);
    if (!request) send({ticks: 0, takeover: true, cloud: lidar});
    return;
  }
  if (!running && editor.dirty) {
    editor.reveal();
    notice('Apply the edited scene or undo changes before driving.');
    return;
  }
  run(!running);
};
$('reset').onclick = restart;
for (const b of $('modes').children) b.onclick = () => setMode(b.dataset.mode);
for (const b of $('cameras').children) b.onclick = () => select(Number(b.dataset.view));
$('predict').onclick = () => {
  predict = !predict;
  if (predict) workspace.showCloud();
  $('predict').classList.toggle('active', predict);
  $('predict').setAttribute('aria-pressed', predict);
  redraw = true;
};
$('path').onclick = () => {
  planned = !planned;
  $('path').classList.toggle('active', planned);
  $('path').setAttribute('aria-pressed', planned);
  redraw = true;
};
$('keys').onclick = () => {
  run(false);
  $('controls').showModal();
};
$('phoneKeys').onclick = () => $('keys').click();
$('close').onclick = () => $('controls').close();
$('device').onchange = () => {
  $('axes').hidden = $('device').value !== 'wheel';
  neutral = null;
};
const device = () => Array.from(navigator.getGamepads?.() || []).find(Boolean);
$('center').onclick = () => {
  neutral = device()?.axes.slice() ?? null;
};

function controller()
{
  const kind = $('device').value;
  const pad = kind !== 'keys' && device();
  const blank = [0, 0, 0];
  if ($('controls').open) {
    let help = 'Press a button to connect your controller.';
    if (kind === 'keys') help = 'Arrow keys also work.';
    if (pad && kind === 'pad')
      help = pad.id + ' · Left stick to steer, right trigger for throttle and left trigger to brake.';
    if (pad && kind === 'wheel')
      help = 'Select axis numbers, release both pedals, then set neutral. ' +
        pad.axes.map((x, i) => i + ' = ' + x.toFixed(2)).join('   ') + (neutral ? ' · Calibrated' : '');
    if ($('deviceHelp').textContent !== help) $('deviceHelp').textContent = help;
  }
  if (!pad) return blank;
  if (kind === 'pad')
    return [
      -(pad.axes[0] || 0),
      pad.buttons[7]?.value || 0,
      pad.buttons[6]?.value || 0,
    ];
  if (!neutral) return blank;
  const delta = (id) => {
    const i = Number($(id).value);
    return (((pad.axes[i] || 0) - (neutral[i] || 0)) / (id === 'axis' ? 1 : 1 + Math.abs(neutral[i] || 0)));
  };
  return [-delta('axis'), Math.abs(delta('gas')), Math.abs(delta('brake'))];
}

const driving = [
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
addEventListener('keydown', (event) => {
  if (
    !ready || event.target.matches('select,input,textarea') || $('controls').open || $('foxInfo').open ||
    event.altKey || event.ctrlKey || event.metaKey)
    return;
  const key = event.code;
  if (event.target.closest('.popover')) return;
  if (event.key === '?') {
    $('keys').click();
    return;
  }
  if (event.target.closest('button,a') && ['Space', 'Enter'].includes(key) && event.target.matches(':focus-visible'))
    return;
  if (timeline.active && (['KeyM', 'KeyR'].includes(key) || (driving.includes(key) && view !== 3))) return;
  if (editor.dirty && ((view !== 3 && driving.includes(key)) || key === 'KeyR')) {
    event.preventDefault();
    notice('Apply or undo your scene edits first.');
    return;
  }

  if (driving.includes(key)) event.preventDefault();
  if (event.repeat) return;
  keys.add(key);
  if (view !== 3 && driving.includes(key)) {
    setMode('manual');
    if (!running) run(true);
  }
  if (key === 'KeyP') $('run').click();
  if (key === 'KeyM') setMode('auto');
  if (key === 'KeyR') restart();
  if (key === 'KeyT') $('path').click();
  if (key === 'KeyF' && meta.forecast) $('predict').click();
  if (key === 'KeyL') $('lidar').click();
  if (/^Digit[123]$/.test(key)) select(Number(key.at(-1)));
});
addEventListener('keyup', (e) => keys.delete(e.code));
addEventListener('blur', () => {
  run(false);
  timeline?.pause();
  redraw = true;
  drag = null;
  keys.clear();
});
$('scene').onpointerdown = (e) => {
  if (view === 3) {
    drag = [e.clientX, e.clientY];
    $('scene').setPointerCapture(e.pointerId);
  }
};
$('scene').onpointermove = (e) => {
  if (!drag || view !== 3) return;
  free[3] -= (e.clientX - drag[0]) * 0.004;
  free[4] = clamp(free[4] + (e.clientY - drag[1]) * 0.004, -1.4, 1.45);
  drag = [e.clientX, e.clientY];
  redraw = true;
};
$('scene').onlostpointercapture = () => (drag = null);
const down = (...codes) => Number(codes.some((k) => keys.has(k)));

function fly(dt)
{
  const x = down('KeyW', 'ArrowUp') - down('KeyS', 'ArrowDown');
  const y = down('KeyA', 'ArrowLeft') - down('KeyD', 'ArrowRight');
  const z = down('KeyE') - down('KeyQ');
  if (!(x || y || z)) return;
  const c = Math.cos(free[3]), s = Math.sin(free[3]), speed = dt * 6;
  free[0] = clamp(free[0] + speed * (x * c - y * s), 1, meta.finish + 3);
  free[1] = clamp(
    free[1] + speed * (x * s + y * c),
    state.y - 13,
    state.y + 13,
  );
  free[2] = clamp(free[2] + speed * z, state.z + 0.65, state.z + 14);
  redraw = true;
}

function show()
{
  const loaded = renderer.draw(
    editor.preview(view === 1 ? follow.present : state),
    view,
    free,
    planned,
  );
  if (!ready && loaded !== false) {
    ready = true;
    $('edit').disabled = false;
    $('run').disabled = false;
    $('traffic').disabled = false;
    $('hud').hidden = false;
    $('loading').hidden = true;
  }
  $('time').textContent = stamp(state.tick);
  $('track').value = clamp(
    (state.x - meta.start) / (meta.finish - meta.start),
    0,
    1,
  );
  $('distance').textContent = state.travel.toFixed(1) + ' m';
  $('speed').textContent = Math.round(3.6 * state.speed);
  $('info').textContent = 'Lane offset ' + (Math.abs(state.error) < 0.005 ? 0 : state.error).toFixed(2) + ' m';
  let action = mode === 'manual' ? 'Manual' : 'Lane tracking';
  if (mode === 'auto' && state.reason === 'following') action = 'Following car';
  if (mode === 'auto' && state.reason === 'yielding')
    action = 'Yielding';
  else if (mode === 'auto' && state.reason === 'red light')
    action = 'Waiting for green';
  else if (mode === 'auto' && state.target < 0.05)
    action = state.speed < 0.08 ? 'Stopped' : 'Braking';
  $('state').textContent = state.ended ? {
    contact: 'Contact',
    coverage: 'Outside scan',
    end: 'End of tile',
    timeout: 'Time limit',
  }[state.ended] ||
      state.ended :
    view === 3 ? 'Free camera' :
    running    ? action :
                 'Paused';

  $('alert').textContent = state.obstacle != null && view !== 3 ? state.obstacle.toFixed(1) + ' m ahead' : '';
  $('hint').textContent = state.ended            ? 'Press R to reset' :
    view === 3                                   ? 'Drag to look · WASD to move · Q / E for height' :
    mode === 'manual'                            ? 'M to resume Auto' :
    state.reason === 'red light' && state.signal ? 'Signal changes in ' + Math.ceil(state.signal.remaining) + ' s' :
    state.reason !== 'yielding' && state.target < 0.05 && state.speed < 0.08 ? 'Press R to reset' :
                                                                               '';
  $('path').disabled = view === 2;
  timeline.update(state);
  if (editor.dirty) {
    $('reset').disabled = $('nextFrame').disabled = true;
  }
  if (timeline.active && !$('drawer').hidden) $('dismiss').click();
  if (!ready) $('edit').disabled = true;

  if (linked && !timeline.active) $('state').textContent = external ? 'Foxglove · Running' : 'Foxglove · Paused';
  const active = timeline.active ? timeline.playing : running || external;
  const atEnd = state.ended || (mode === 'auto' && state.reason === 'end of tile' && state.speed < 0.05);
  const label = active ? 'Pause' : timeline.active ? 'Play' : atEnd ? 'Restart' : state.tick ? 'Resume' : 'Drive';
  $('run').lastElementChild.textContent = label;
  $('run').title = label + ' (P)';
  icon($('run').firstElementChild, active ? 'Pause' : 'Play');
  icon($('status').firstElementChild, active ? 'Play' : 'Pause');
  $('status').classList.toggle('live', active);
  workspace.draw({
    state,
    cloud,
    forecast: predict,
    planned,
    scanHz,
    timeline,
  });

  editor.draw();
}

async function send(command)
{
  request = true;
  try {
    const response = await fetch('/step', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({...command, epoch: meta.live?.epoch}),
    });
    if (!response.ok) throw Error((await response.json()).error || 'Simulation request failed');
    const reply = await response.json();
    if (reply.superseded) {
      await receiveLink(reply.link, reply);
      if (command.scene)
        throw Error(
          'Foxglove changed the run. Check the scene before applying.',
        );
      return;
    }
    state = reply;
    if (reply.link) {
      updateLink(reply.link);
    }
    if (command.reset) {
      timeline.reset();
      follow.reset(state);
      cloud = [];
      lastScan = -1;
      $('traffic').value = state.traffic;
      if (!command.scene) await editor.sync();
      scanHz = command.sensors?.lidar_hz ?? editor.hz;
    } else
      follow.push(state);
    if (state.cloud) {
      cloud = state.cloud;
      lastScan = Math.floor((state.tick * scanHz) / 60);
    }
    if (state.ended || (mode === 'auto' && state.reason === 'end of tile' && state.speed < 0.05)) run(false);
    redraw = true;
  } catch (e) {
    if (command.scene) throw e;
    fail(e);
  } finally
  {
    request = false;
  }
}

function updateLink(link)
{
  Object.assign(meta.live, link);
  linked = link.owner === 'foxglove';
  external = linked && link.running;
  $('connection').classList.toggle('linked', linked);
  $('foxSummary').textContent = link.clock_error || link.camera_error ||
    'Controller · ' + (linked ? 'Foxglove' : 'WATOSim') + ' / Tick ' + link.tick + ' / ' + link.camera_frames +
      ' camera frames sent';
}

async function receiveLink(link, s)
{
  const changed = meta.live.generation !== link.generation;
  run(false);
  reset = false;
  updateLink(link);
  if (!s) return;
  if (changed) {
    timeline.reset();
    if (!editor.dirty)
      await editor.sync();
    else
      notice(
        'Foxglove changed scenes. Your unapplied draft is still in the editor.',
      );
  }
  state = s;
  if (changed || s.tick < follow.present.tick)
    follow.reset(s);
  else
    follow.push(s);
  $('traffic').value = s.traffic;
  setMode('auto');
  if (s.cloud) {
    cloud = s.cloud;
    lastScan = Math.floor((s.tick * scanHz) / 60);
  }
  redraw = true;
}

function setupFoxglove()
{
  const port = meta.live.port, ws = 'ws://127.0.0.1:' + port;
  $('ws').textContent = ws;
  $('connection').hidden = false;
  $('connection').onclick = () => $('foxInfo').showModal();
  $('openFox').href = 'foxglove://open?ds=foxglove-websocket&ds.url=' + encodeURIComponent(ws);
  $('closeFox').onclick = () => $('foxInfo').close();
  $('copyToken').onclick = async () => {
    try {
      const {token} = await (await fetch('/control-token')).json();
      await navigator.clipboard.writeText(token);
      $('copyToken').textContent = 'Token copied';
    } catch {
      $('copyToken').textContent = 'Copy failed. Check clipboard access.';
    }
  };
  $('copyWs').onclick = async () => {
    try {
      await navigator.clipboard.writeText(ws);
      $('copyWs').textContent = 'Copied';
    } catch {
      $('copyWs').textContent = 'Select address';
    }
  };
  updateLink(meta.live);
  setInterval(async () => {
    if (request || polling || timeline.active || running || reset || !ready || document.hidden) return;
    polling = true;
    const epoch = meta.live.epoch;
    try {
      const {state: sample, ...link} = await (await fetch(lidar ? '/live' : '/live?cloud=0')).json();
      if (!request && !timeline.active && !running && !reset && epoch === meta.live.epoch) {
        if (sample && (link.epoch !== epoch || sample.tick !== state.tick || external !== link.running)) {
          request = true;
          try {
            await receiveLink(link, sample);
          } finally
          {
            request = false;
          }
        } else if (link.epoch === epoch)
          updateLink(link);
      }
    } catch {
      $('foxSummary').textContent = 'Connection interrupted.';
    } finally
    {
      polling = false;
    }
  }, 100);
}

function animate(now)
{
  const dt = clamp((now - previous) / 1000, 0, 0.12);
  previous = now;
  const dtSim = dt * Number($('pace').value);
  timeline.tick(dtSim);
  reviewFoxglove?.(timeline.active);
  const [stick, gas, brake] = controller();
  if (view === 3) fly(dt);
  if (running) {
    credit = Math.min(10, credit + dtSim * 60);
    if (Math.abs(stick) > 0.09 || gas > 0.05 || brake > 0.05) setMode('manual');
    const key = down('KeyA', 'ArrowLeft') - down('KeyD', 'ArrowRight');
    const target = key ? key * clamp(3 / (state.speed + 2), 0.24, 0.9) : Math.abs(stick) > 0.09 ? stick : 0;
    steering += clamp(target - steering, -dt * 2, dt * 2);
  }
  if (!timeline.active && !request && (reset || credit >= 1 || (lidar && lastScan === -1))) {
    const ticks = reset ? 0 : Math.floor(credit);
    credit -= ticks;
    send({
      reset,
      traffic: $('traffic').value,
      ticks,
      mode,
      steer: steering,
      throttle: Math.max(gas, down('KeyW', 'ArrowUp')),
      brake: Math.max(brake, down('KeyS', 'ArrowDown', 'Space')),
      cloud: lidar,
      last: lastScan,
    });
    reset = false;
  }
  if (running || follow.moving || redraw) {
    follow.update(dtSim, running);
    if (view === 1 && (running || follow.moving || follow.present.tick === state.tick)) redraw = true;
  }
  if (redraw) {
    redraw = false;
    show();
  }
  requestAnimationFrame(animate);
}

try {
  meta = await (await fetch('/meta')).json();
  state = meta.state;
  const {links, runs, results} = meta.resources;
  $('mobileRoad').hidden = !links.length;
  $('location').disabled = !links.length;
  $('location').querySelector('i:last-child').hidden = !links.length;
  for (const link of document.querySelectorAll('#mapMenu a, .mobileLinks a'))
    link.hidden = !links.includes(link.getAttribute('href'));
  document.querySelector('#tabs [data-tab="runs"]').hidden = !results;
  const place = meta.resources.procedural ? 'Test crossing' : 'Ring Road';
  document.title = place + ' · WATOSim';
  $('location').querySelector('span').textContent = place;
  if (!links.length) $('location').title = place;
  $('traffic').value = state.traffic;
  $('predict').hidden = !meta.forecast;
  follow = new FollowRig(state);
  cloud = state.cloud;
  renderer = await buildView($('world'), $('overlay'), meta, () => {
    redraw = true;
  });
  if (renderer.planOnly) {
    $('cameras').hidden = true;
    $('viewName').textContent = 'Plan view';
    $('viewName').title = 'WebGL 2 unavailable';
  }

  $('engine').textContent =
    'WATOSim 2.4 alpha   /   ' + (meta.physics === 'chrono' ? 'Chrono' : 'Bicycle') + '   /   ' + renderer.kind;
  const pause = () => {
    run(false);
    timeline?.pause();
    redraw = true;
  };
  const repaint = () => {
    redraw = true;
  };
  timeline = createTimeline({
    notice,
    async step() {
      if (!ready || timeline.active || state.ended || reset || editor.dirty) return;
      pause();
      await idle();
      if (timeline.active || state.ended || request) return;
      if (view === 3) select(1);
      await send({ticks: 1, mode, cloud: lidar, last: lastScan});
    },
    state: () => state,
    idle,
    pause,
    display(s) {
      state = s;
      follow.reset(state);
      cloud = [];
      lastScan = -1;
      redraw = true;
    },
  });
  editor = await createEditor({
    runs,
    pause,
    redraw: repaint,
    loadRun: timeline.load,
    notice,

    unfocus: () => workspace?.focus(),
    isImported: () => timeline.imported,
    get: () => ({
      state: view === 1 && !timeline.active ? follow.present : state,
      free,
      renderer,
      view,
      running,
      review: timeline.active,
    }),
    focus([x, y, z]) {
      pause();
      select(3);
      free = [x - 8, y - 1, z + 3.5, 0.12, 0.3];
      repaint();
    },
    async apply(packet) {
      pause();
      await idle();
      timeline.exit();
      reset = false;
      await send({...packet, reset: true, ticks: 0, cloud: lidar});
      setMode('auto');
      select(1);
    },
  });
  scanHz = editor.hz;
  workspace = createWorkspace({
    repaint,
    editActor: editor.reveal,
    lidar(on) {
      if (lidar !== on) {
        lidar = on;
        lastScan = -1;
        cloud = [];
        if (!on) {
          predict = false;
          $('predict').classList.remove('active');
          $('predict').setAttribute('aria-pressed', 'false');
        }
      }
    },
  });
  setMode('auto');
  select(1);
  if (meta.live) {
    setupFoxglove();
    reviewFoxglove = dockFoxglove(workspace, meta.live.port);
  }
  $('traffic').addEventListener('change', () => $('traffic').blur());
  $('pace').addEventListener('change', () => $('pace').blur());
  document.addEventListener('click', (e) => {
    if (e.detail > 0 && e.target.closest('button') && document.activeElement?.matches('button'))
      document.activeElement.blur();
  });

  new ResizeObserver(repaint).observe($('scene'));
  requestAnimationFrame(animate);
} catch (e) {
  fail(e);
}
