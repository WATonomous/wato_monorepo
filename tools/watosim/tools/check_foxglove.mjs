// Run with Node.js 22.12+ without a Foxglove login or network access.
import assert from 'node:assert/strict';

import {sensorTransport} from '../watosim/web/foxglove.js';

let socket;

globalThis.WebSocket = class
{
  static OPEN = 1;
  readyState = 1;
  sent = [];

  constructor(url, protocol)
  {
    socket = this;
    this.url = url;
    this.protocol = protocol;
  }

  send(data)
  {
    this.sent.push(data);
  }

  close()
  {
    this.readyState = 3;
  }
};

const messages = [], statuses = [];
const connect = sensorTransport(8811, (s) => statuses.push(s));
const bridge = connect({
  url: 'ws://example.invalid',
  protocols: ['another-protocol'],
  onOpen: (p) => assert.equal(p, 'foxglove.sdk.v1'),
  onMessage: (data) => messages.push(data),
  onError: assert.fail,
  onClose: assert.fail,
});
assert.equal(socket.url, 'ws://127.0.0.1:8811');
assert.equal(socket.binaryType, 'arraybuffer');
socket.onopen();
assert.equal(statuses.length, 1);
for (const packet of
       [{op: 'serverInfo', capabilities: ['services', 'time']},
        {op: 'advertiseServices', services: []},
        {op: 'unadvertiseServices'},
        {op: 'advertise', channels: []},
])
  socket.onmessage({data: JSON.stringify(packet)});
const bytes = new ArrayBuffer(8);
socket.onmessage({data: bytes});
assert.equal(messages.length, 3);
assert.deepEqual(JSON.parse(messages[0]).capabilities, ['time']);
assert.equal(JSON.parse(messages[1]).op, 'advertise');
assert.equal(messages[2], bytes);
bridge.send(bytes);
bridge.send('{');
for (const op of ['subscribe', 'callService', 'publish', 'unsubscribe', 'advertise']) bridge.send(JSON.stringify({op}));
assert.deepEqual(socket.sent.map((item) => JSON.parse(item).op), ['subscribe', 'unsubscribe']);
bridge.close();
socket.onclose({code: 1000});
bridge.send('{"op":"subscribe"}');
assert.equal(socket.sent.length, 2);
assert.equal(socket.readyState, 3);
assert.throws(() => sensorTransport('8811', assert.fail));
