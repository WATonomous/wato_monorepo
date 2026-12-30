// Share the walk cycle and the shadow geometry with the ray-traced camera.
// The shader adds the jacket tint. Only the posed coordinates change each frame.
function unpack(str)
{
  return new Int16Array(
    Uint8Array.from(atob(str), (c) => c.charCodeAt(0)).buffer,
  );
}

export async function buildArticulated(gl)
{
  const response = await fetch('/actor_meshes.json');
  if (!response.ok) throw Error('Could not load the pedestrian');
  const models = {};
  for (const [name, model] of Object.entries(await response.json())) {
    if (name === 'car') continue;
    if (model.rest) {
      const rest = Float32Array.from(unpack(model.rest), (v) => v / 5000);
      const delta = unpack(model.motion), ids = unpack(model.changed);
      model.frames = [rest];
      model.faces = unpack(model.indices);
      for (let j = 1; j < model.frameCount; j++) {
        const frame = rest.slice();
        for (let k = 0; k < ids.length; k++) {
          for (let q = 0; q < 3; q++) frame[3 * ids[k] + q] = delta[3 * ((j - 1) * ids.length + k) + q] / 5000;
        }
        model.frames.push(frame);
      }
    }
    models[name] = allocate(gl, model);
  }
  return models;
}

function allocate(gl, model)
{
  const frames = model.frames.map((frame) => new Float32Array(frame));
  const faces = model.faces;
  const corners = (faces.length / 8) * 3;
  const indices = new Uint32Array(corners);
  const surface = new Float32Array(corners * 5);
  const vertices = new Float32Array(corners * 3);
  let count = 0, shadowCount = 0;
  for (const shadow of [true, false]) {
    for (let i = 0; i < faces.length; i += 8) {
      if (faces[i + 7] < 255 !== shadow) continue;
      for (let j = 0; j < 3; j++) {
        indices[count] = faces[i + j] * 3;
        surface[5 * count] = faces[i + 3] / 256;
        surface[5 * count + 1] = faces[i + 7] / 255;
        for (let k = 0; k < 3; k++) surface[5 * count + 2 + k] = faces[i + 4 + k] / 255;
        count++;
      }
    }
    if (shadow) shadowCount = count;
  }
  const vao = gl.createVertexArray();
  gl.bindVertexArray(vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
  gl.bufferData(gl.ARRAY_BUFFER, surface, gl.STATIC_DRAW);
  gl.enableVertexAttribArray(2);
  gl.vertexAttribPointer(2, 2, gl.FLOAT, false, 20, 0);
  gl.enableVertexAttribArray(3);
  gl.vertexAttribPointer(3, 3, gl.FLOAT, false, 20, 8);
  const stream = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, stream);
  gl.bufferData(gl.ARRAY_BUFFER, vertices.byteLength, gl.DYNAMIC_DRAW);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 12, 0);
  gl.bindVertexArray(null);
  let lastPhase, lastSpeed, lastSpin, lastSteer;
  const points = frames[0].slice();
  return {
    vao,
    size: model.size,
    draw(actor, shadow) {
      const n = frames.length - 1;
      const speed = n ? Math.min(1, Math.hypot(actor.vx, actor.vy) / 0.8) : 0;
      const spin = model.wheels ? actor.phase : 0;
      const steer = actor.steer || 0;
      const angle = model.wheels ? (actor.cadence ?? actor.phase * 0.45) : actor.phase;
      const phase = (angle * n) / (Math.PI * 2);
      if (phase !== lastPhase || speed !== lastSpeed || spin !== lastSpin || steer !== lastSteer) {
        if (n) {
          const i = ((Math.floor(phase) % n) + n) % n;
          const t = phase - Math.floor(phase);
          const start = frames[i + 1], end = frames[((i + 1) % n) + 1], rest = frames[0];
          for (let j = 0; j < points.length; j++)
            points[j] = rest[j] + speed * (start[j] * (1 - t) + end[j] * t - rest[j]);
        }
        if (model.wheels) {
          const [split, end] = model.wheels;
          const a = Math.cos(spin), b = Math.sin(spin), c = Math.cos(steer), d = Math.sin(steer);
          for (let j = 0; j < end; j++) {
            const front = j < split, hub = front ? model.axle : -model.axle;
            const x = points[3 * j] - hub, y = points[3 * j + 1], z = points[3 * j + 2] - model.radius;
            const u = x * a + z * b;
            points[3 * j] = hub + (front ? u * c - y * d : u);
            points[3 * j + 1] = front ? u * d + y * c : y;
            points[3 * j + 2] = model.radius + z * a - x * b;
          }
        }
        for (let j = 0; j < corners; j++) {
          const idx = indices[j];
          vertices[3 * j] = points[idx];
          vertices[3 * j + 1] = points[idx + 1];
          vertices[3 * j + 2] = points[idx + 2];
        }
        lastSpin = spin;
        lastSteer = steer;
        gl.bindBuffer(gl.ARRAY_BUFFER, stream);
        gl.bufferSubData(gl.ARRAY_BUFFER, 0, vertices);
        lastPhase = phase;
        lastSpeed = speed;
      }
      gl.drawArrays(
        gl.TRIANGLES,
        shadow ? 0 : shadowCount,
        shadow ? shadowCount : corners - shadowCount,
      );
    },
  };
}
