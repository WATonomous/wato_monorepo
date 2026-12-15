// Keep the connection in WATOSim. The hosted viewer can subscribe to sensors,
// but it cannot choose a different server, publish or call /watosim/control.
export function sensorTransport(port, status)
{
  if (!Number.isInteger(port) || port < 1 || port > 65535) throw Error('Invalid Foxglove port');
  const url = 'ws://127.0.0.1:' + port;
  return ({onOpen, onMessage, onError, onClose}) => {
    const socket = new WebSocket(url, 'foxglove.sdk.v1');
    socket.binaryType = 'arraybuffer';
    let closed = false;
    socket.onopen = () => {
      if (closed) return;
      status('Live · ROS 2');
      onOpen(socket.protocol);
    };
    socket.onmessage = ({data}) => {
      if (closed) return;
      if (typeof data === 'string') {
        const message = JSON.parse(data);
        if (message.op === 'advertiseServices' || message.op === 'unadvertiseServices') return;
        if (message.op === 'serverInfo') {
          message.capabilities = message.capabilities.filter((c) => c === 'time');
          data = JSON.stringify(message);
        }
      }
      onMessage(data);
    };
    socket.onerror = () => {
      if (!closed) onError(Error('Could not connect to the WATOSim bridge'));
    };
    socket.onclose = ({code, reason, wasClean}) => {
      if (closed) return;
      status('Disconnected · Reconnect to retry');
      onClose({code, reason, wasClean});
    };
    return {
      send(data) {
        if (closed || socket.readyState !== WebSocket.OPEN || typeof data !== 'string') return;
        let packet;
        try {
          packet = JSON.parse(data);
        } catch {
          return;
        }
        if (packet?.op === 'subscribe' || packet?.op === 'unsubscribe') socket.send(JSON.stringify(packet));
      },
      close() {
        closed = true;
        socket.close();
      },
    };
  };
}

export function dockFoxglove(workspace, port)
{
  const $ = (id) => document.getElementById(id);
  const host = $('foxViewer');
  const note = $('foxStatus');
  const key = 'watosim.sensorPanels';
  const hint = document.createElement('div');
  hint.className = 'foxHint';
  host.append(hint);
  let generation = 0, viewer, timer, enabled = false, reviewing = false;
  const status = (text) => {
    note.textContent = text;
    note.title = text;
  };

  async function connect()
  {
    const id = ++generation;
    clearTimeout(timer);
    viewer?.destroy();
    viewer = null;
    if (!enabled) return;
    hint.hidden = false;
    if (reviewing) {
      status('Run review');
      hint.textContent = 'Foxglove shows live topics. Choose Go live to reconnect.';
      return;
    }
    status('Connecting…');
    hint.textContent = 'Loading Foxglove…';
    const update = (text) => {
      if (id !== generation) return;
      clearTimeout(timer);
      status(text);
    };
    try {
      const [{FoxgloveViewer}, layout] = await Promise.all([
        import('/foxglove-sdk.mjs'),
        fetch('/foxglove-layout.json').then((r) => {
          if (!r.ok) throw Error('Foxglove layout unavailable');
          return r.json();
        }),
      ]);
      if (id !== generation) return;
      hint.hidden = true;
      viewer = new FoxgloveViewer({
        parent: host,
        orgSlug: undefined,
        colorScheme: 'dark',
        initialSidebars: {left: 'closed', right: 'closed'},
        initialLayoutParams: {storageKey: 'watosim-sensors-v1', layout},
        initialDataSource: {
          type: 'live',
          protocol: 'foxglove-websocket',
          url: 'ws://127.0.0.1:' + port,
          transport: sensorTransport(port, update),
        },
      });
      viewer.addEventListener('error', (event) => update(event.detail || 'Viewer error'));
      timer = setTimeout(() => update('Check sign-in or close for local panels'), 12000);
    } catch (error) {
      if (id !== generation) return;
      update('Viewer unavailable');
      hint.hidden = false;
      hint.textContent = error.message + '. Reconnect or close Foxglove for local panels.';
    }
  }

  function select(on)
  {
    enabled = on;
    workspace.foxglove(on);
    connect();
  }

  function choose(on)
  {
    try {
      localStorage.setItem(key, on ? 'foxglove' : 'local');
    } catch {
      // Private windows may block storage. Selection still works in memory.
    }
    select(on);
  }

  $('foxEnable').onclick = () => choose(true);
  $('foxDisable').onclick = () => choose(false);
  $('foxConnect').onclick = connect;
  let saved;
  try {
    saved = localStorage.getItem(key);
  } catch {
    // Use the live default.
  }
  select((new URLSearchParams(location.search).get('panels') || saved) !== 'local');
  return (active) => {
    if (active === reviewing) return;
    reviewing = active;
    $('foxConnect').disabled = active;
    if (enabled) connect();
  };
}
