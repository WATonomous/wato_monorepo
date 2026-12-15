import {position, project} from '/view.js';

// Invert the exact view projection, intersect with measured road elevation,
// then express the result in the scenario's lane-coordinate convention.
export function placement(api, lane)
{
  const canvas = document.getElementById('world');

  function point(actor)
  {
    const i = Math.min(
      lane.length - 1,
      Math.max(0, Math.round((actor.x - 8) * 5)),
    );
    const [x, y, k] = lane[i], cy = y + k * (actor.x - x), d = Math.hypot(1, k);
    const px = actor.x - (actor.offset * k) / d, py = cy + actor.offset / d;
    return [px, py, api.get().renderer.ground(px, py)];
  }

  function frame()
  {
    const {renderer, state, view, free} = api.get();
    const rect = canvas.getBoundingClientRect();
    return {
      state,
      rect,
      w: rect.width,
      h: rect.height,
      ground: renderer.ground,
      cam: renderer.planOnly ? null : position(state, view, free, canvas.width / canvas.height),
    };
  }

  function pixel(p)
  {
    const {cam, w, h, state: s, rect} = frame();
    let out;
    if (cam)
      out = project(cam, p, w, h);
    else {
      const a = s.yaw - Math.PI / 2, x = ((p[0] - s.x) * h) / 36, y = ((p[1] - s.y) * h) / 36;
      out = [
        w / 2 + Math.cos(a) * x + Math.sin(a) * y,
        h * 0.72 + Math.sin(a) * x - Math.cos(a) * y,
      ];
    }
    if (!out) return null;
    const box = canvas.parentElement.getBoundingClientRect();
    return [out[0] + rect.left - box.left, out[1] + rect.top - box.top];
  }

  function pick(e)
  {
    const {state: s, cam, w, h, ground, rect} = frame();
    const u = e.clientX - rect.left - w / 2, v = e.clientY - rect.top - h / 2;
    let x, y;
    if (cam) {
      const ray = cam.forward.map(
        (f, i) => f + (cam.right[i] * u + cam.down[i] * v) / (w * cam.lens),
      );
      if (ray[2] > -0.015) return;
      let z = s.z;
      for (let j = 0; j < 6; j++) {
        const t = (z - cam.eye[2]) / ray[2];
        if (t < 0 || t > 155) return;
        x = cam.eye[0] + t * ray[0];
        y = cam.eye[1] + t * ray[1];
        z = ground(x, y);
      }
    } else {
      const a = s.yaw - Math.PI / 2, dx = (u * 36) / h, dy = ((v - 0.22 * h) * 36) / h;
      x = s.x + dx * Math.cos(a) + dy * Math.sin(a);
      y = s.y + dx * Math.sin(a) - dy * Math.cos(a);
    }
    let near, dist = Infinity;
    for (const l of lane) {
      const d = (x - l[0]) ** 2 + (y - l[1]) ** 2;
      if (d < dist) {
        dist = d;
        near = l;
      }
    }
    const [cx, cy, k] = near, along = cx + (x - cx + k * (y - cy)) / (1 + k * k);
    const offset = (y - cy - k * (x - cx)) / Math.hypot(1, k);
    if (along < 8 || along > 134 || offset < -5 || offset > 8.5) return;
    return {
      x: +along.toFixed(2),
      offset: Math.abs(offset) < 0.35 ? 0 :
        Math.abs(offset - 3.7) < 0.35 ? 3.7 :
                                        +offset.toFixed(2),
    };
  }

  return {point, pixel, pick};
}
