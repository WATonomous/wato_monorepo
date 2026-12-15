import {createCloud} from '/cloud.js';
import {icon, icons} from '/icons.js';
import {createPlot} from '/plot.js';

const $ = (id) => document.getElementById(id);
let messageTimer;

export function notice(text)
{
  const msg = $('notice');
  msg.textContent = text;
  msg.hidden = false;
  clearTimeout(messageTimer);
  messageTimer = setTimeout(() => (msg.hidden = true), 4400);
}

export function createWorkspace(api)
{
  const main = $('workspace'), canvas = createCloud($('map')), graph = createPlot(), storage = 'watosim.layout.v1';
  const narrow = matchMedia('(max-width:665px)');
  const defaults = () => ({
    lidar: true,
    data: !narrow.matches,
    side: 28,
    foxSide: 42,
    split: 55,
    page: 'values',
  });
  let prefs = defaults(), docked = false;
  try {
    const d = JSON.parse(localStorage.getItem(storage));
    if (
      d && typeof d.lidar === 'boolean' && typeof d.data === 'boolean' && d.side >= 20 && d.side <= 54 &&
      d.split >= 28 && d.split <= 72 && ['values', 'graph', 'objects'].includes(d.page))
      prefs = {
        ...d,
        foxSide: Number.isFinite(d.foxSide) && d.foxSide >= 20 && d.foxSide <= 54 ? d.foxSide : prefs.foxSide
      };
  } catch {
  }
  let menu = null, opener = null;

  function close(restore = false)
  {
    if (menu) {
      menu.hidden = true;
      opener.setAttribute('aria-expanded', 'false');
      if (restore) opener.focus();
      menu = opener = null;
    }
  }

  for (const b of document.querySelectorAll('.menuTrigger')) {
    b.onclick = () => {
      const again = opener === b;
      close();
      if (again) return;
      opener = b;
      menu = $(b.getAttribute('aria-controls'));
      menu.hidden = false;
      b.setAttribute('aria-expanded', 'true');
      const r = b.getBoundingClientRect();
      menu.style.left = Math.max(5, Math.min(innerWidth - menu.offsetWidth - 5, r.left)) + 'px';
      menu.style.top = r.bottom + 6 + 'px';
    };
    b.onkeydown = (e) => {
      if (e.key === 'ArrowDown') {
        e.preventDefault();
        if (opener !== b) b.click();
        menu.querySelector('button:enabled:not([hidden]),a:not([hidden])')?.focus();
      }
    };
  }
  addEventListener('pointerdown', (e) => {
    if (menu && !opener.contains(e.target) && !menu.contains(e.target)) close();
  });
  addEventListener('focusin', (e) => {
    if (menu && !opener.contains(e.target) && !menu.contains(e.target)) close();
  });
  addEventListener('resize', () => close());
  for (const p of document.querySelectorAll('.popover'))
    p.addEventListener('click', (e) => {
      if (e.target.closest('a,button')) close();
    });
  const root = main.dataset;

  function focus(name = '')
  {
    if (!name)
      delete root.focus;
    else
      root.focus = name;
    for (const b of main.querySelectorAll('[data-expand]')) {
      const on = b.dataset.expand === name;
      icon(b.firstElementChild, on ? 'Minimize2' : 'Maximize2');
      b.title = on ? 'Restore layout (Esc)' :
                     'Maximize ' +
          {points: 'LiDAR', reality: 'Reality View', data: 'vehicle data', fox: 'Foxglove'}[b.dataset.expand];
      b.setAttribute('aria-label', b.title);
    }
    api.repaint();
  }

  function layout(store = true)
  {
    if (!docked && narrow.matches && prefs.data && prefs.lidar) prefs.data = false;
    const side = docked ? prefs.foxSide : prefs.side;
    $('foxDock').hidden = !docked;
    $('points').hidden = docked || !prefs.lidar;
    $('data').hidden = docked || !prefs.data;
    $('right').hidden = $('vSplit').hidden = !docked && !prefs.lidar && !prefs.data;
    $('hSplit').hidden = docked || !prefs.lidar || !prefs.data;
    for (const [id, key] of [['lidar', 'lidar'], ['showData', 'data'], ])
      $(id).setAttribute('aria-pressed', prefs[key]);
    main.style.setProperty('--side', side + '%');
    main.style.setProperty('--split', prefs.split + '%');
    $('vSplit').setAttribute('aria-valuenow', Math.round(side));
    $('hSplit').setAttribute('aria-valuenow', Math.round(prefs.split));
    for (const b of $('dataTabs').children) {
      const active = b.dataset.page === prefs.page;
      b.classList.toggle('chosen', active);
      b.setAttribute('aria-pressed', active);
      $(b.dataset.page).hidden = !active;
    }
    if (store) try
      {
        localStorage.setItem(storage, JSON.stringify(prefs));
      } catch {
      }
    api.lidar(!docked && prefs.lidar);
    api.repaint();
  }

  narrow.addEventListener('change', () => layout(false));

  function panel(key, on = !prefs[key])
  {
    if (on && matchMedia('(max-width:950px)').matches && !$('drawer').hidden) $('dismiss').click();
    if (on && narrow.matches) prefs[key === 'lidar' ? 'data' : 'lidar'] = false;
    prefs[key] = on;
    focus(
      on && matchMedia('(max-height:560px)').matches ? key === 'lidar' ? 'points' : 'data' : '',
    );
    layout();
  }

  $('lidar').onclick = $('closePoints').onclick = () => panel('lidar');
  $('showData').onclick = $('closeData').onclick = () => panel('data');
  $('restore').onclick = () => {
    if (docked)
      prefs.foxSide = defaults().foxSide;
    else
      prefs = defaults();
    focus();
    layout();
  };
  $('solo').onclick = () => {
    if (docked) return focus('reality');
    prefs.data = prefs.lidar = false;
    focus();
    layout();
  };
  for (const b of main.querySelectorAll('[data-expand]'))
    b.onclick = () => focus(root.focus === b.dataset.expand ? '' : b.dataset.expand);
  for (const b of $('dataTabs').children)
    b.onclick = () => {
      prefs.page = b.dataset.page;
      layout();
    };
  $('homeRoad').onclick = () => focus();
  $('edit').addEventListener('click', () => {
    if (root.focus && root.focus !== 'reality') focus();
  });
  addEventListener(
    'keydown',
    (e) => {
      if (e.key === 'Escape' && (menu || root.focus) && !$('controls').open) {
        if (menu)
          close(true);
        else
          focus();
        e.stopImmediatePropagation();
        return;
      }
      if (menu && ['ArrowDown', 'ArrowUp'].includes(e.key)) {
        const choices = Array.from(
          menu.querySelectorAll('button:enabled:not([hidden]),a:not([hidden])'),
        );
        e.preventDefault();
        e.stopImmediatePropagation();
        choices[(choices.indexOf(document.activeElement) + (e.key === 'ArrowDown' ? 1 : -1) + choices.length) % choices.length]
          ?.focus();
      }
    },
    true,
  );
  for (const [id, axis, min, max] of [['vSplit', 'side', 20, 54], ['hSplit', 'split', 28, 72], ]) {
    const b = $(id);
    const key = () => docked && axis === 'side' ? 'foxSide' : axis;
    const change = (v, store) => {
      prefs[key()] = Math.min(max, Math.max(min, v));
      layout(store);
    };
    b.setAttribute('aria-valuemin', min);
    b.setAttribute('aria-valuemax', max);
    b.onpointerdown = (e) => {
      b.setPointerCapture(e.pointerId);
      b.classList.add('drag');
      document.body.classList.add('resizing');
    };
    b.onpointermove = (e) => {
      if (!b.hasPointerCapture(e.pointerId)) return;
      const r = main.getBoundingClientRect();
      change(
        (axis === 'side' ? (r.right - e.clientX) / r.width : (e.clientY - r.top) / r.height) * 100,
        false,
      );
    };
    b.onlostpointercapture = () => {
      b.classList.remove('drag');
      document.body.classList.remove('resizing');
      layout();
    };
    b.ondblclick = () => change(defaults()[key()], true);
    b.onkeydown = (e) => {
      const delta = {ArrowLeft: 2, ArrowRight: -2, ArrowUp: -2, ArrowDown: 2}[e.key];
      if (delta) {
        e.preventDefault();
        e.stopPropagation();
        change(prefs[key()] + delta, true);
      }
    };
  }

  function projection(flat)
  {
    $('ortho').textContent = flat ? '3D' : '2D';
    $('ortho').title = flat ? 'Switch to perspective view' : 'Switch to overhead view';
    $('ortho').setAttribute('aria-label', $('ortho').title);
  }

  $('ortho').onclick = () => projection(canvas.toggleView());
  $('homeScan').onclick = () => {
    canvas.reset();
    projection(false);
  };
  $('inScan').onclick = () => canvas.zoom(1.25);
  $('outScan').onclick = () => canvas.zoom(0.8);
  const rows = [
    ['Gauge', 'Speed', 'km/h', (s) => 3.6 * s.speed, 50, 1],
    ['Target', 'Target speed', 'km/h', (s) => 3.6 * s.target, 50, 1],
    ['Activity', 'Acceleration', 'm/s²', (s) => s.accel, -6, 2],
    ['Compass', 'Steering', '°', (s) => (s.steering * 180) / Math.PI, -35, 1],
    ['MoveHorizontal', 'Lane offset', 'm', (s) => s.error, -2, 2],
    ['CircleDot', 'Traffic light'],
    ['Navigation', 'Position'],
    [
      'CloudRain',
      'Weather',
      null,
      ({rain, visibility}) => Math.round(rain * 100) + '% rain · ' + Math.round(visibility) + ' m visibility',
    ],
    [
      'SunMedium',
      'Lighting',
      null,
      ({twilight = 0, exposure}) => Math.round(twilight * 100) + '% twilight · ' + exposure.toFixed(2) + ' EV',
    ],
  ].map(([glyph, name, unit, get, max, decimals], i) => {
    const row = document.createElement('div');
    row.className = 'datum';
    row.innerHTML = '<i data-icon="' + glyph + '"></i>' + name +
      (unit ? '<div class="scale' + (max < 0 ? ' signed' : '') + '"></div><output></output><em>' + unit + '</em>' :
              '<strong></strong>');
    $('values').append(row);
    if (!unit)
      return (s) => {
        const out = row.lastElementChild;
        if (get) {
          out.textContent = s.environment ? get(s.environment) : '—';
          return;
        }
        if (glyph === 'Navigation') {
          out.textContent = Array.isArray(s.fix) && s.fix.length >= 2 && s.fix.slice(0, 2).every(Number.isFinite) ?
            s.fix.slice(0, 2).map((x) => x.toFixed(5)).join(', ') :
            '—';
          out.title = 'Approximate simulated GPS';
          return;
        }
        out.className = s.signal ? 'light' : '';
        if (!s.signal) {
          out.textContent = 'None';
          return;
        }
        const phase = s.signal.phase;
        out.style.setProperty(
          '--color',
          {green: '#66dd98', red: '#ff6e75', yellow: '#ffcf63'}[phase],
        );
        out.textContent = phase[0].toUpperCase() + phase.slice(1) + ' · ' + Math.ceil(s.signal.remaining) + ' s';
      };
    const bar = row.querySelector('.scale');
    bar.style.setProperty(
      '--color',
      ['#66ddc8', '#79acff', '#66ddc8', '#8db8fa', '#9faaf5'][i],
    );
    return (s) => {
      const v = get(s), n = Number.isFinite(v);
      row.querySelector('output').textContent = n ?
        String(
          +v.toFixed(decimals) == 0 ? (0).toFixed(decimals) : v.toFixed(decimals),
          ) :
        '—';
      const span = n ? Math.min(1, Math.abs(v / max)) * (max < 0 ? 50 : 100) : 0;
      bar.style.setProperty(
        '--from',
        (max < 0 ? 50 - (v < 0 ? span : 0) : 0) + '%',
      );
      bar.style.setProperty('--size', span + '%');
    };
  });
  let lastKeys = '';

  function actors(s, review)
  {
    const container = $('objects');
    const all = [{model: 'ego', id: 'EVE', x: s.x, y: s.y}, ...s.actors];
    const names = JSON.stringify([review, ...all.map((a) => [a.model, a.id])]);
    if (lastKeys !== names) {
      lastKeys = names;
      container.replaceChildren();
      for (const a of all) {
        const b = document.createElement(
          a.model === 'ego' || review ? 'div' : 'button',
        );
        b.className = 'actorRow';
        b.innerHTML = '<i></i><span></span><strong></strong><small></small>';
        icon(
          b.firstChild,
          {
            bus: 'BusFront',
            truck: 'Truck',
            pedestrian: 'PersonStanding',
            commuter: 'PersonStanding',
            cyclist: 'Bike',
          }[a.model] ||
            'CarFront',
        );
        b.children[1].textContent = a.id;
        if (b.tagName === 'BUTTON') {
          b.title = 'Edit ' + a.id;
          b.onclick = () => {
            focus();
            api.editActor(a.id);
          };
        }
        container.append(b);
      }
      if (!review) {
        const b = document.createElement('button');
        b.className = 'editActors';
        b.innerHTML = '<i data-icon="Plus"></i>Place an actor';
        b.onclick = () => {
          focus();
          api.editActor(null);
        };
        container.append(b);
        icons(b);
      }
    }
    all.forEach((a, i) => {
      const row = container.children[i];
      row.children[2].textContent = i ? Math.hypot(a.x - s.x, a.y - s.y).toFixed(1) + ' m' : 'Ego';
      row.children[3].textContent = i ? a.model || a.kind : 'car';
    });
  }

  icons($('values'));
  layout(false);
  return {
    focus,
    foxglove(enabled) {
      docked = enabled;
      $('foxEnable').hidden = docked;
      $('predict').disabled = docked;
      for (const id of ['lidar', 'showData']) $(id).hidden = $(id).disabled = docked;
      if (docked && matchMedia('(max-width:950px)').matches && !$('drawer').hidden) $('dismiss').click();
      focus();
      layout(false);
    },
    showCloud() {
      if (docked) return;
      if (!prefs.lidar || (root.focus && root.focus !== 'points')) panel('lidar', true);
    },
    draw({state, cloud, forecast, planned, scanHz, timeline}) {
      if (docked) return;
      const review = timeline.active;
      if (prefs.lidar) {
        const reconstructed = review && timeline.reconstructed;
        const points = review ? reconstructed : cloud;
        $('rate').textContent = reconstructed ? '10 Hz' : review ? 'Replay' : scanHz + ' Hz';
        $('scanCount').textContent = review && !reconstructed ?
          'No LiDAR preview for this recording' :
          (reconstructed ? 'Reconstructed · ' : '') + Math.floor(points.length / 3).toLocaleString('en-US') + ' points';
        $('range').hidden = !forecast;
        if (forecast)
          $('range').textContent = state.forecast ? 'Forecast +0.4 s · ' +
              (state.predicted_range == null ? 'No in-lane prediction' :
                                               state.predicted_range.toFixed(1) + ' m ahead') :
            review ? 'No forecast at this frame' :
                     'Collecting scans…';
        canvas.draw({
          state,
          cloud: points,
          forecast,
          review: review && !reconstructed,
          planned,
        });
      }
      if (prefs.data) {
        if (prefs.page === 'values')
          for (const update of rows) update(state);
        if (prefs.page === 'graph') graph(state, timeline.samples);
        if (prefs.page === 'objects') actors(state, review);
      }
    },
  };
}
