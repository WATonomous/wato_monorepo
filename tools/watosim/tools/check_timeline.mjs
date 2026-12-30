// Run with Node.js 22.12+ to check live review with and without a saved terminal state.
import assert from 'node:assert/strict';

import {createTimeline} from '../watosim/web/timeline.js';

const controls = {};
globalThis.document = {
  getElementById: (id) => (controls[id] ??= {})
};

globalThis.ResizeObserver = class
{
  observe()
  {}
};

for (const ended of ['', 'contact', 'timeout']) {
  const current = {tick: 2, ended};
  const states = [{tick: 0, ended: ''}, {tick: 1, ended: ''}];
  if (ended) states.push({...current});
  const notices = [];
  let displayed;
  globalThis.fetch = async () => ({json: async () => ({states})});
  const timeline = createTimeline({
    pause() {},
    idle() {},
    state: () => current,
    notice: (message) => notices.push(message),
    display: (state) => (displayed = state),
  });
  await controls.replay.onclick();
  assert.deepEqual(notices, []);
  assert.deepEqual(timeline.samples.map((s) => s.tick), [0, 1, 2]);
  timeline.tick(1);
  assert.deepEqual(displayed, current);
  assert.equal(timeline.playing, false);
  timeline.exit();

  // A concurrent reset must not silently combine two runs.
  states.length = 0;
  await controls.replay.onclick();
  assert.match(notices[0], /Live session changed/);
  assert.equal(timeline.active, false);
}
