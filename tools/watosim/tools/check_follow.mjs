// Run with Node.js 22.12+ on an unmodified states.jsonl.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';

import {FollowRig} from '../watosim/web/follow.js';

const rows = readFileSync(process.argv[2], 'utf8').trim().split('\n').map((line) => JSON.parse(line));
assert.ok(rows.length > 60);
const original = JSON.stringify(rows);
const rig = new FollowRig(rows[0]);
const reference = rows.map((s) => s.z + 4.15 - 8.1 * Math.tan(s.pitch));
const filtered = [];
for (const s of rows) {
  rig.push(s);
  const v = rig.update(1 / 60, true);
  assert.equal(v.pitch, 0);
  assert.ok(Math.abs(v.yaw - s.yaw) < 0.15);
  assert.ok(v.tick <= s.tick && s.tick - v.tick < 7);
  filtered.push(v.z + 4.15);
}
assert.equal(original, JSON.stringify(rows), 'camera modified simulator trace');
const maxStep = (a) => Math.max(...a.slice(1).map((v, i) => Math.abs(v - a[i])));
// Emulate irregular batches every 1 to 4 ticks, still drawing at 60 Hz.
const batching = [1, 3, 2, 4, 1, 2, 3];
const stepper = new FollowRig(rows[0]);
let next = 1, batch = 0, last = rows[0];
const raw = [], smooth = [];
for (let i = 0; i < rows.length; i++) {
  if (i === next) {
    last = rows[i];
    stepper.push(last);
    next += batching[batch++ % batching.length];
  }
  const v = stepper.update(1 / 60, true);
  raw.push(last.x);
  smooth.push(v.x);
  assert.ok(v.tick <= i + 1e-9);
}
for (let i = 0; i < 15; i++) stepper.update(1 / 60, false);
assert.equal(stepper.present.tick, last.tick);
stepper.push(rows[0]);
assert.equal(stepper.present.x, rows[0].x);
assert.equal(stepper.present.tick, 0);
assert.equal(stepper.present.yaw, rows[0].yaw);
assert.equal(stepper.present.z, rows[0].z);
const result = {
  ticks: rows.length,
  old_peak_vertical_step_cm: 100 * maxStep(reference),
  new_peak_vertical_step_cm: 100 * maxStep(filtered),
  old_peak_pitch_step_deg: (180 / Math.PI) * maxStep(rows.map((s) => s.pitch)),
  new_peak_pitch_step_deg: 0,
  uneven_batches_old_max_x_step_m: maxStep(raw),
  uneven_batches_new_max_x_step_m: maxStep(smooth),
};
console.log(JSON.stringify(result, null, 2));
assert.ok(maxStep(filtered) < 0.01);
assert.ok(maxStep(smooth) < 0.28);
