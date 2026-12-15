import {placement} from '/placement.js';
import {readRecording} from '/recording.js';

const $ = (id) => document.getElementById(id);
const el = (tag, parent, text, cls) => {
  const n = document.createElement(tag);
  if (text != null) n.textContent = text;
  if (cls) n.className = cls;
  parent.append(n);
  return n;
};
const capital = (s) => (s === 'suv' ? 'SUV' : s[0].toUpperCase() + s.slice(1));
const button = (p, title, fn, id) => {
  const b = el('button', p, title);
  b.type = 'button';
  b.onclick = fn;
  if (id) b.id = id;
  return b;
};
const copy = structuredClone;

async function json(path, body)
{
  const response = await fetch(
    path,
    body ? {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(body),
    } :
           {},
  );
  const data = await response.json();
  if (!response.ok) throw Error(data.error || 'Could not load scene');
  return data;
}

export async function createEditor(api)
{
  const info = await json('/editor'), models = info.models, geom = placement(api, info.lane);
  const drawer = $('drawer'), handles = $('handles'), newModel = $('newModel');
  let draft, selected, placing = false, tab = 'actors', stack = [], dirty = false, grabbing = null;
  const choose = () => draft.scene.actors.find((a) => a.id === selected);
  const say = (msg = '', bad = false) => {
    if (msg && drawer.hidden) api.notice(msg);
    $('edMsg').textContent = msg;
    $('edMsg').classList.toggle('bad', bad);
  };

  function changed()
  {
    dirty = true;
    $('edit').classList.add('pending');

    $('undo').disabled = !stack.length;
    $('apply').disabled = false;
    say('Draft · Apply to restart from the edited scene.');
    api.redraw();
  }

  function mark()
  {
    api.pause();
    stack.push([copy(draft), selected]);
    if (stack.length > 50) stack.splice(1, 1);
    changed();
  }

  function load(config, preferred)
  {
    const {traffic, environment, sensors, mesh_lidar} = config;
    const scene = typeof traffic === 'object' ? traffic : info.presets[traffic] || {
      version: 1,
      seed: config.seed,
      actors: [],
      signal: null,
    };
    draft = copy({scene, sensors, environment, mesh_lidar});
    selected = scene.actors.find((a) => a.id === preferred)?.id ?? scene.actors[0]?.id;
    stack = [];
    dirty = false;
    $('edit').classList.remove('pending');
    $('undo').disabled = $('apply').disabled = true;
    say(
      typeof traffic === 'string' && !info.presets[traffic] && traffic !== 'off' ?
        'Legacy traffic is scripted. Place an actor to build a new scene.' :
        '',
    );
    cancel();
    refresh();
  }

  function field(parent, label, obj, key, kind = 'number', onchange = null)
  {
    const lab = el('label', parent, label);
    const choices = Array.isArray(kind), input = el(choices ? 'select' : 'input', lab);
    if (choices) {
      for (const val of kind) input.add(new Option(capital(String(val)), val));
    } else {
      input.type = kind;
      if (kind === 'number') input.step = 'any';
    }
    input.value = obj[key] ?? (kind === 'number' ? 0 : '');
    input.name = key;
    input.onchange = () => {
      if (kind === 'number' && (input.value === '' || !Number.isFinite(+input.value))) {
        input.value = obj[key] ?? 0;
        return;
      }
      mark();
      obj[key] = kind === 'number' || typeof obj[key] === 'number' ? +input.value : input.value;
      onchange?.();
      roster();
      api.redraw();
    };
    return input;
  }

  function check(parent, label, checked, toggle)
  {
    const l = el('label', parent, null, 'check'), i = el('input', l);
    i.type = 'checkbox';
    i.checked = checked;
    l.append(label);
    i.onchange = () => {
      mark();
      toggle(i.checked);
      world();
    };
  }

  function header(parent, label)
  {
    const h = el('div', parent, null, 'edLabel');
    el('b', h, label);
    return h;
  }

  function roster()
  {
    $('actorCount').textContent = draft.scene.actors.length + ' / 32';
    $('roster').replaceChildren();
    for (const a of draft.scene.actors) {
      const b = button($('roster'), '', () => {
        selected = a.id;
        actors();
        api.redraw();
      });
      b.classList.toggle('sel', selected === a.id);
      el('i', b).style.backgroundColor = a.color;
      el('b', b, a.id);
      el('small', b, capital(a.model) + ' · ' + a.x.toFixed(1) + ' m');
    }
  }

  function actors()
  {
    roster();
    const p = $('props');
    p.replaceChildren();
    const a = choose();
    if (!a) {
      el('p', p, 'Select a model, then click the road to place it.', 'note');
      return;
    }
    const h = header(p, capital(a.model));
    if (!api.get().renderer.planOnly) button(h, 'Focus', () => api.focus(geom.point(a)), 'centerActor');
    button(
      h,
      'Remove',
      () => {
        mark();
        draft.scene.actors = draft.scene.actors.filter((b) => b !== a);
        selected = draft.scene.actors[0]?.id;
        refresh();
      },
      'removeActor',
    );
    const f = el('div', p, null, 'fields'), walk = models[a.model].kind === 'pedestrian';
    const canApproach = a.motion === 'cross' && (walk || models[a.model].kind === 'cyclist');
    const note = el('p', p, null, 'note');

    function crossing()
    {
      if (!canApproach) return;
      const x = a.x + (a.approach || 0);
      const invalid = x < 8 || x > 134 || (!!a.approach && Math.abs(a.approach) < 2);
      note.classList.toggle('bad', invalid);
      note.textContent = invalid ?
        'Use 0 or at least 2 m in either direction. Cross between x 8 and 134 m.' :
        'Cross at x ' + x.toFixed(1) + ' m. Use 0 to cross here, or travel at least 2 m forward (+) or back (−) first.';
    }

    field(f, 'Name', a, 'id', 'text', () => {
      selected = a.id;
      handles.replaceChildren();
    });
    field(f, 'Colour', a, 'color', 'color');
    field(f, 'Road x (m)', a, 'x', 'number', crossing);
    field(f, 'Offset left (m)', a, 'offset', 'number', () => {
      if (a.motion === 'lane') a.target_offset = a.offset;
    });
    field(
      f,
      'Behaviour',
      a,
      'motion',
      walk ? ['cross'] : ['lane', 'merge', 'cross'],
      () => {
        if (a.motion !== 'cross') delete a.approach;
        a.target_offset = a.motion === 'lane' ? a.offset :
          a.motion === 'merge'                ? Math.abs(a.offset) < 1 ? 3.7 : 0 :
          a.offset < 0                        ? 6.8 :
                                                -4;
        actors();
      },
    );
    field(f, 'Spawn (s)', a, 'spawn');
    if (a.motion !== 'cross') field(f, 'Start (m/s)', a, 'speed');
    field(f, 'Desired (m/s)', a, 'desired');
    if (canApproach) field(f, 'Approach (m)', a, 'approach', 'number', crossing);
    if (a.motion !== 'lane') {
      field(f, 'End offset (m)', a, 'target_offset');
      field(f, canApproach ? 'Cross after (s)' : 'Wait (s)', a, 'delay');
      if (a.motion === 'merge') field(f, 'Merge time (s)', a, 'duration');
    }
    if (canApproach)
      crossing();
    else
      note.textContent = 'Drag a name on the road to move the actor. Use a negative start speed to reverse direction.';
  }

  function atmosphere(p)
  {
    const env = draft.environment, target = env.transition;
    const heading = header(p, 'Atmosphere');
    check(heading, 'Transition', !!target, (on) => {
      if (on) {
        const {rain, visibility, exposure, twilight = 0} = env;
        env.transition = {rain, visibility, exposure, twilight, start_s: 2, duration_s: 8};
      } else
        delete env.transition;
    });

    const fields = [
      ['rain', 'Rain (0–1)', 0, 1],
      ['visibility', 'Visibility (m)', 20, 2000],
      ['twilight', 'Twilight (0–1)', 0, 1],
      ['exposure', 'Exposure (EV)', -2, 2],
    ];
    const presets = el('div', p, null, 'weatherPresets');
    const same = (a, b) => fields.every(([k]) => (a[k] ?? 0) === (b[k] ?? 0));
    const buttons = [];
    for (const [key, name] of Object.entries({clear: 'Clear', dusk: 'Rain at dusk', shower: 'Shower', fog: 'Fog'})) {
      const profile = info.weather_presets?.[key];
      if (!profile) continue;
      const b = button(presets, name, () => {
        if (b.getAttribute('aria-pressed') === 'true') return;
        mark();
        draft.environment = copy(profile);
        world();
      }, 'weather-' + key);
      buttons.push([b, profile]);
    }

    function highlight()
    {
      for (const [button, profile] of buttons) {
        const end = profile.transition;
        const active = same(env, profile) && !!target === !!end &&
          (!target || (same(target, end) && target.start_s === end.start_s && target.duration_s === end.duration_s));
        button.setAttribute('aria-pressed', String(active));
      }
    }

    highlight();

    function input(container, object, key, label, min, max)
    {
      const timing = key === 'start_s' || key === 'duration_s';
      const i = field(container, timing ? label : null, object, key, 'number', () => {
        highlight();
        if (i.validity.rangeOverflow || i.validity.rangeUnderflow)
          say(label + ' must be between ' + min + ' and ' + max + '.', true);
        else if (target && target.start_s + target.duration_s > 360)
          say('The transition must finish by 360 s.', true);
      });
      i.min = min;
      i.max = max;
      if (!timing) {
        if (object === target) i.name = 'target_' + key;
        i.setAttribute('aria-label', (target ? object === target ? 'Target ' : 'Initial ' : '') + label);
      }
    }

    if (target) {
      const timing = el('div', p, null, 'fields');
      input(timing, target, 'start_s', 'Start (s)', 0, 359);
      input(timing, target, 'duration_s', 'Duration (s)', 0.1, 360);
    }
    const grid = el('div', p, null, target ? 'weatherGrid timed' : 'weatherGrid');
    if (target) {
      el('span', grid);
      el('small', grid, 'Initial');
      el('small', grid, 'Target');
    }
    for (const [key, label, min, max] of fields) {
      el('span', grid, label);
      input(grid, env, key, label, min, max);
      if (target) input(grid, target, key, label, min, max);
    }
  }

  function world()
  {
    const p = $('worldTab');
    p.replaceChildren();
    atmosphere(p);
    header(p, 'Sensors');
    let f = el('div', p, null, 'fields');
    field(f, 'LiDAR (Hz)', draft.sensors, 'lidar_hz', [5, 10, 15, 20]);
    field(f, 'Camera (Hz)', draft.sensors, 'camera_hz', [5, 10, 15, 20]);
    field(f, 'Range (m)', draft.sensors, 'range_m');
    field(f, 'Dropout (0–1)', draft.sensors, 'dropout');
    check(
      p,
      'Trace traffic meshes',
      draft.mesh_lidar,
      (b) => (draft.mesh_lidar = b),
    );
    el(
      'p',
      p,
      'Camera rate applies to recorded sensor frames. Rain and visibility also affect laser returns.',
      'note',
    );
    header(p, 'Traffic light');
    check(
      p,
      'Use a signal',
      !!draft.scene.signal,
      (b) => (draft.scene.signal = b ? {x: 70, red: 11, green: 14, yellow: 3, offset: 0} : null),
    );
    if (draft.scene.signal) {
      f = el('div', p, null, 'fields');
      for (const [k, l] of [
             ['x', 'Road x (m)'],
             ['red', 'Red (s)'],
             ['green', 'Green (s)'],
             ['yellow', 'Yellow (s)'],
             ['offset', 'Phase (s)'],
      ])
        field(f, l, draft.scene.signal, k);
    }
  }

  async function results()
  {
    const p = $('runsTab');
    try {
      const [r, b, a, m, net, tile, ros] = await Promise.all(
        [
          '/results',
          '/results-before',
          '/results-after',
          '/model-scores',
          '/network',
          '/tile-scores',
          '/wato-scores',
        ].map((url) => json(url)),
      );
      p.replaceChildren();

      function metric(k, v)
      {
        const row = el('div', p, k, 'metric');
        el('b', row, String(v));
      }

      if (info.survey) {
        header(p, 'Reconstruction');
        const l = el('a', p, 'Explore the extended route ↗');
        l.href = '/survey';
        l.target = '_blank';
        l.rel = 'noopener';
      }
      header(p, 'Saved runs');
      if (ros.wato) {
        button(p, 'Play WATO junction', async () => {
          try {
            await inspect(
              await json('/stack-run'),
              true,
              'WATO junction',
              true,
            );
          } catch (e) {
            say(e.message, true);
          }
        });
        metric('Travel', ros.travel_m.toFixed(2) + ' m');
        metric(
          'Stopped / restarted',
          ros.first_zero_speed_s.toFixed(2) + ' / ' + ros.first_restart_s.toFixed(2) + ' s',
        );
        metric(
          'Trajectory updates',
          ros.wato.stack.counts.trajectory_core_calls,
        );
        el(
          'p',
          p,
          'Recorded ROS 2 run with Eidos, Patchwork++, TrajectoryCore and MPC. Driving live uses the local controller.',
          'note',
        );
      }
      button(p, 'Play example merge', async () => {
        try {
          await inspect(await json('/example-run'), true, 'Example merge');
        } catch (e) {
          say(e.message, true);
        }
      });
      el(
        'p',
        p,
        'Choose File → Import for a run or a scene. Go live restores your session.',
        'note',
      );
      if (r.metrics) {
        header(p, 'Regression screen');
        metric(
          'Passed',
          r.passed.toLocaleString() + ' / ' + r.count.toLocaleString(),
        );
        metric('Stops', r.metrics.stops);
        metric('Contacts', r.metrics.contacts);
        metric('Wall time', r.elapsed_s.toFixed(1) + ' s');
        if (a.metrics && b.metrics)
          metric(
            'Contacts · paired ' + a.count,
            b.metrics.contacts + ' → ' + a.metrics.contacts,
          );
        el(
          'p',
          p,
          'Reduced ray tests with selected full-resolution replays. These results cover the bundled scenarios.',
          'note',
        );
        const link = el('a', p, 'Inspect runs and failures ↗');
        link.href = '/dashboard';
        link.target = '_blank';
        link.rel = 'noopener';
      }
      if (m.model) {
        header(p, 'Action-conditioned occupancy');
        m.horizons_s.forEach(
          (h, i) => metric('F1 at +' + h + ' s', m.model.f1[i].toFixed(3)),
        );
        el(
          'p',
          p,
          m.test_episodes +
            ' held-out synthetic scenes. This model runs in offline experiments. Forecast shows a separate LiDAR estimate.',
          'note',
        );
      }
      if (tile.model) {
        header(p, 'Ring Road transfer');
        el('p', p, 'F1 · model / motion-compensated last scan', 'note');
        tile.horizons_s.forEach(
          (h, i) => metric(
            '+' + h + ' s',
            tile.model.f1[i].toFixed(3) + ' / ' + tile.rigid_persistence.f1[i].toFixed(3),
            ),
        );
        el(
          'p',
          p,
          'One simulated drive, ' + tile.target_scans +
            ' future scans. The last scan scored higher at all three horizons.',
          'note',
        );
        const link = el('a', p, 'Inspect the four actions ↗');
        link.href = '/futures';
        link.target = '_blank';
        link.rel = 'noopener';
      }
      if (net.coverage_m) {
        header(p, 'Road coverage');
        for (const [k, v] of Object.entries(net.coverage_m))
          metric(capital(k.replaceAll('_', ' ')), v.toFixed(1) + ' m');
        const link = el('a', p, 'Explore the full circuit ↗');
        link.href = '/circuit';
        link.target = '_blank';
        link.rel = 'noopener';
      }
    } catch {
      el('p', p, 'Could not load the bundled reports.', 'note');
    }
  }

  function cancel()
  {
    placing = false;
    $('placement').hidden = true;
    $('scene').classList.remove('placing');
    $('addActor').textContent = '+ Place';
  }

  function refresh()
  {
    actors();
    world();
    handles.replaceChildren();
    api.redraw();
  }

  function open(on)
  {
    drawer.hidden = !on;
    $('edit').setAttribute('aria-expanded', String(on));
    document.body.classList.toggle('editing', on);
    if (on) {
      api.pause();
      api.unfocus();
    } else
      cancel();
    api.redraw();
  }

  for (const name of Object.keys(models)) newModel.add(new Option(capital(name), name));
  $('edit').onclick = () => open(drawer.hidden);
  $('dismiss').onclick = () => open(false);
  for (const b of $('tabs').children)
    b.onclick = () => {
      cancel();
      tab = b.dataset.tab;
      for (const t of $('tabs').children) {
        t.classList.toggle('chosen', t === b);
        $(t.dataset.tab + 'Tab').hidden = t !== b;
      }
      $('inspector').scrollTop = 0;
      if (tab === 'runs') {
        $('runsTab').replaceChildren();
        results();
      }
      api.redraw();
    };
  $('props').onsubmit = (e) => e.preventDefault();
  $('addActor').onclick = () => {
    if (placing) return cancel();
    if (draft.scene.actors.length >= 32) return say('The scene already has 32 actors.', true);
    api.pause();
    placing = true;
    $('placement').hidden = false;
    $('placement').textContent = 'Click the road to place · Esc cancels';
    $('scene').classList.add('placing');
    $('addActor').textContent = 'Cancel';
  };
  addEventListener('keydown', (e) => {
    if (e.key === 'Escape' && !drawer.hidden && !$('controls').open) placing ? cancel() : open(false);
  });
  $('scene').addEventListener(
    'pointerdown',
    (e) => {
      if (!placing) return;
      e.preventDefault();
      e.stopImmediatePropagation();
      const loc = geom.pick(e);
      if (!loc)
        return say(
          'Choose a road position between x 8 and 134 m, with offset −5 to 8.5 m.',
          true,
        );
      mark();
      const model = newModel.value, m = models[model], walk = m.kind === 'pedestrian';
      let j = 1;
      while (draft.scene.actors.some((a) => a.id === model + '-' + j)) j++;
      selected = model + '-' + j;
      const speed = walk ? 1.4 : m.kind === 'cyclist' ? 3.2 : 5;
      draft.scene.actors.push({
        id: selected,
        model,
        ...loc,
        speed,
        desired: speed,
        spawn: 0,
        color: m.color,
        motion: walk ? 'cross' : 'lane',
        delay: 0,
        duration: 4,
        target_offset: walk ? (loc.offset < 0 ? 6.8 : -4) : loc.offset,
      });
      cancel();
      refresh();
      $('props').scrollIntoView({block: 'nearest'});
    },
    true,
  );

  function preview(state)
  {
    // Draft geometry only. Sensor data, physical poses and replay stay untouched.
    if (drawer.hidden || tab !== 'actors' || api.isImported() || api.get().running || api.get().review || !dirty)
      return state;
    const actors = draft.scene.actors.map((a) => {
      const [x, y, z] = geom.point(a);
      const spec = models[a.model], [length, width, height] = spec.size;
      const heading = Math.atan(
        info.lane[Math.max(0, Math.min(info.lane.length - 1, Math.round((a.x - 8) * 5)))][2],
      );
      const yaw = heading +
        (a.motion === 'cross' && !a.approach ? (Math.sign(a.target_offset - a.offset) * Math.PI) / 2 :
           (a.approach || a.speed) < 0       ? Math.PI :
                                               0);
      return {
        id: a.id,
        model: a.model,
        kind: spec.kind,
        color: a.color,
        x,
        y,
        z,
        yaw,
        length,
        width,
        height,
        phase: 0,
      };
    });
    return {...state, actors};
  }

  function draw()
  {
    handles.hidden = drawer.hidden || tab !== 'actors' || api.isImported() || api.get().running || api.get().review;
    if (handles.hidden) return;
    const {state} = api.get(), list = draft.scene.actors;
    if (handles.children.length !== list.length) {
      handles.replaceChildren();
      list.forEach((a) => {
        const b = button(handles, a.id, null);
        b.onpointerdown = (e) => {
          e.stopPropagation();
          api.pause();
          selected = a.id;
          actors();
          api.redraw();
          grabbing = {x: e.clientX, y: e.clientY};
          b.setPointerCapture(e.pointerId);
        };
        b.onpointermove = (e) => {
          if (!b.hasPointerCapture(e.pointerId) || !grabbing) return;
          if (!grabbing.active && Math.hypot(e.clientX - grabbing.x, e.clientY - grabbing.y) < 4) return;
          const pt = geom.pick(e);
          if (!pt) return;
          if (!grabbing.active) {
            mark();
            grabbing.active = true;
          }
          Object.assign(a, pt);
          if (a.motion === 'lane') a.target_offset = a.offset;
          actors();
          api.redraw();
        };
        b.onlostpointercapture = () => (grabbing = null);
      });
    }
    const placed = [];
    const ordered = list.map((a, i) => ({a, i})).sort((u, v) => v.a.x - u.a.x);
    ordered.forEach(({a, i}) => {
      const b = handles.children[i], live = !dirty && state.actors.find((x) => x.id === a.id);
      const [x, y, z] = live ? [live.x, live.y, live.z] : geom.point(a);
      const p = geom.pixel([x, y, z + models[a.model].size[2] + 0.12]);
      b.hidden = !p || (!dirty && state.tick > 0 && !live);
      if (b.hidden) return;
      b.classList.toggle('selected', selected === a.id);
      let top = Math.max(27, p[1]);
      if (p[1] < -12) {
        b.hidden = true;
        return;
      }
      while (placed.some(
        ([u, v]) => Math.abs(u - p[0]) < 88 && Math.abs(v - top) < 24,
        ))
        top += 25;
      placed.push([p[0], top]);
      b.style.left = p[0] + 'px';
      b.style.top = top + 'px';
    });
  }

  $('undo').onclick = () => {
    if (!stack.length) return;
    [draft, selected] = stack.pop();
    if (!stack.length) {
      dirty = false;
      $('edit').classList.remove('pending');
      $('undo').disabled = $('apply').disabled = true;
      say();
    } else
      changed();
    refresh();
  };
  $('apply').onclick = async () => {
    cancel();
    $('apply').disabled = true;
    try {
      await api.apply(draft);
      load((await json('/editor')).config, selected);
      say('Applied · Drive to record a new run.');
    } catch (e) {
      $('apply').disabled = false;
      say(e.message, true);
    }
  };
  $('export').onclick = async () => {
    try {
      const data = await json('/validate', {
        version: 2,
        traffic: draft.scene,
        environment: draft.environment,
      });
      const url = URL.createObjectURL(
        new Blob([JSON.stringify(data, null, 2)], {type: 'application/json'}),
      );
      const a = document.createElement('a');
      a.href = url;
      a.download = 'watosim-scene.json';
      a.click();
      setTimeout(() => URL.revokeObjectURL(url), 2000);
      say('Saved actors, signal and weather. Save run also includes sensors and commands.');
    } catch (e) {
      say(e.message, true);
    }
  };

  async function inspect(
    data,
    autoplay = false,
    name = 'Imported run',
    bundled = false,
  )
  {
    const frames = readRecording(data, models);
    open(false);
    // This flag is supplied only by the fixed server routes. An imported
    // JSON document cannot opt in, even if it embeds a lidarPreview field.
    const preview = bundled ? data.lidarPreview : null;
    const scans = preview?.period === 6 && Array.isArray(preview.scans) &&
        preview.scans.length === Math.ceil(frames.length / 6) &&
        preview.scans.every(
          (row) => Array.isArray(row) && row.length > 0 && row.length <= 15000 && row.length % 3 === 0 &&
            row.every((n) => Number.isInteger(n) && Math.abs(n) < 32768),
          ) ?
      preview.scans :
      null;
    await api.loadRun(frames, autoplay, name, scans);
    say();
  }

  for (const [id, path, name] of [
         ['eveJunction', '/eve-junction', 'EVE · Junction'],
         ['eveMerge', '/eve-merge', 'EVE · Merge'],
         ['eveCycle', '/eve-cycle', 'EVE · Cyclist'],
         ['watoRun', '/stack-run', 'WATO junction'],
         ['watoMerge', '/stack-merge', 'WATO merge'],
         ['watoCycle', '/stack-cycle', 'WATO cyclist'],
         ['mergeRun', '/example-run', 'Example merge'],
  ])
  {
    $(id).hidden = !api.runs.includes(path);
    $(id).disabled = $(id).hidden;
    $(id).onclick = async () => {
      api.pause();
      try {
        await inspect(
          await json(path),
          true,
          name,
          path.startsWith('/stack-') || path.startsWith('/eve-'),
        );
      } catch (e) {
        api.notice(e.message);
      }
    };
  }
  for (const group of [$('eveExamples'), $('otherExamples')])
    group.hidden = !group.querySelector('button:not([hidden])');
  $('import').onclick = () => {
    api.pause();
    $('loadJson').click();
  };
  $('loadJson').onchange = async (e) => {
    const f = e.target.files[0];
    if (!f) return;
    e.target.value = '';
    try {
      if (f.size > 192 * 1024 ** 2) throw Error('Use replay-drive for recordings over 192 MB.');
      const doc = JSON.parse(await f.text());
      if (doc?.states) return await inspect(doc);
      if (f.size > 32768) throw Error('Choose a scene file under 32 KB.');
      const file = await json('/validate', doc);
      open(true);
      $('tabs').children[0].click();
      mark();
      if (file.version === 2) {
        draft.scene = file.traffic;
        draft.environment = file.environment;
      } else
        draft.scene = file;
      selected = draft.scene.actors[0]?.id;
      refresh();
      say(
        file.version === 2 ? 'Imported traffic and weather. Apply to restart.' :
                             'Imported traffic. Current weather kept. Apply to restart.');
    } catch (e) {
      say(e.message, true);
    }
  };
  load(info.config);
  return {
    draw,
    preview,
    reveal(id) {
      open(true);
      if (id !== undefined) {
        $('tabs').children[0].click();
        if (id && draft.scene.actors.some((a) => a.id === id)) {
          selected = id;
          actors();
          api.redraw();
          $('roster').querySelector('.sel')?.scrollIntoView({block: 'nearest'});
        } else if (id === null) {
          $('newModel').focus();
          $('newModel').scrollIntoView({block: 'nearest'});
        }
      }
    },
    get dirty() {
      return dirty;
    },
    async sync() {
      load((await json('/editor')).config);
    },
    get hz() {
      return draft.sensors.lidar_hz;
    },
  };
}
