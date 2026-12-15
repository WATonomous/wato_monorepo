// Presentation time is deliberately independent of request completion time.
// Never feed a resampled pose into the simulator, its camera sensors or logs.
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const mix = (a, b, u) => a + (b - a) * u;
const angle = (a) => Math.atan2(Math.sin(a), Math.cos(a));

function between(a, b, u)
{
  if (u <= 0) return a;
  if (u >= 1) return b;
  const s = {...a};
  for (const k of ['x', 'y', 'z', 'speed', 'travel', 'tick']) s[k] = mix(a[k], b[k], u);
  s.yaw = a.yaw + angle(b.yaw - a.yaw) * u;
  if (a.environment && b.environment) {
    s.environment = {...a.environment};
    for (const k of ['exposure', 'twilight', 'rain', 'visibility'])
      if (k in a.environment && k in b.environment) s.environment[k] = mix(a.environment[k], b.environment[k], u);
  }
  // Use the same instant for the painted plan, moving objects and the camera.
  if (a.path && b.path)
    s.path = a.path.slice(0, b.path.length).map(([x, y], i) => [mix(x, b.path[i][0], u), mix(y, b.path[i][1], u)]);
  if (a.actors?.length)
    s.actors = a.actors.map((actor) => {
      const next = b.actors?.find((v) => v.id === actor.id);
      if (!next) return actor;
      const v = {...actor};
      for (const k of ['x', 'y', 'z', 'pitch', 'roll', 'heave', 'steer'])
        if (k in actor && k in next) v[k] = mix(actor[k], next[k], u);
      for (const k of ['yaw', 'phase', 'cadence'])
        if (k in actor && k in next) v[k] = actor[k] + angle(next[k] - actor[k]) * u;
      return v;
    });
  return s;
}

export class FollowRig
{
  constructor(state)
  {
    this.reset(state);
  }

  reset(s)
  {
    this.history = [s];
    this.playhead = s.tick;
    this.z = this.z1 = s.z;
    this.heading = this.h1 = s.yaw;
    this.primed = false;
    this.present = {...s, pitch: 0};
  }

  push(s)
  {
    const prev = this.history.at(-1);
    if (s.tick < prev.tick || s.tick - prev.tick > 16 || Math.hypot(s.x - prev.x, s.y - prev.y) > 4) {
      this.reset(s);
      return;
    }
    if (s.tick === prev.tick) this.history.pop();
    this.history.push(s);
    if (this.history.length > 24) this.history.shift();
  }

  update(dt, running)
  {
    const q = this.history;
    const tail = q.at(-1);
    // At 60 Hz keep four ticks in reserve for uneven local IPC / LiDAR timing.
    const available = tail.tick - this.playhead;
    if (!running && available < 1e-5) {
      this.primed = false;
      return this.present;
    }
    if (available >= 4 || !running) this.primed = true;
    if (!this.primed) return this.present;
    dt = clamp(dt, 0, 0.1);
    const rate = running ? clamp(1 + 0.019 * (available - 5), 0.91, 1.13) : 1;
    this.playhead = clamp(
      this.playhead + dt * 60 * rate,
      Math.max(q[0].tick, tail.tick - 10),
      tail.tick,
    );
    while (q.length >= 2 && q[1].tick <= this.playhead) q.shift();
    const s = q.length === 1 ? q[0] :
                               between(
                                 q[0],
                                 q[1],
                                 (this.playhead - q[0].tick) / (q[1].tick - q[0].tick),
                               );
    // Two real poles, no overshoot. Retain actual XY and suppress road-normal
    // chatter completely. The horizon lock is specific to this low-grade tile.
    const dz = -Math.expm1(-dt / 0.115), dy = -Math.expm1(-dt / 0.071);
    this.z1 += dz * (s.z - this.z1);
    this.z += dz * (this.z1 - this.z);
    this.h1 += dy * angle(s.yaw - this.h1);
    this.heading += dy * angle(this.h1 - this.heading);
    this.heading = s.yaw + clamp(angle(this.heading - s.yaw), -0.065, 0.065);
    this.present = {...s, yaw: this.heading, z: this.z, pitch: 0};
    return this.present;
  }

  get moving()
  {
    return this.playhead < this.history.at(-1).tick - 1e-5;
  }
}
