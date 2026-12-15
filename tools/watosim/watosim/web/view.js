import {atmosphere, buildTraffic, optics} from '/vehicle.js';

// Rasterize each 3D covariance in the current camera frame. The second
// attachment accumulates optical depth with the same transmittance as colour.
const header = `#version 300 es
precision highp float;
precision highp int;
uniform vec3 eye, forward, rightDir, downDir;
uniform vec2 size;
uniform float focal;
`;
const gaussian = header + `
uniform highp sampler2D packedData;
layout(location=0) in uint id;
out vec2 uv;
flat out vec4 color;
flat out float zNormalized;
void main(){
  ivec2 p=ivec2((id%1024u)*3u,id/1024u);
  vec4 m=texelFetch(packedData,p,0);
  vec3 relative=m.xyz-eye;
  float z=dot(relative,forward);
  vec2 xy=vec2(dot(relative,rightDir),dot(relative,downDir))/max(z,.01);
  if(z<.44||m.w<.003||abs(xy.x)>2.8||abs(xy.y)>2.8) {
    gl_Position=vec4(2.,2.,0.,1.);return;
  }
  vec4 b=texelFetch(packedData,p+ivec2(1,0),0);
  vec4 c=texelFetch(packedData,p+ivec2(2,0),0);
  mat3 covariance=mat3(b.xyz,b.y,b.w,c.x,b.z,c.x,c.y);
  vec3 u=focal/z*(rightDir-xy.x*forward);
  vec3 v=focal/z*(downDir-xy.y*forward);
  float sx=sqrt(max(.3,dot(u,covariance*u)+.3));
  float sy=dot(u,covariance*v)/sx;
  float dy=sqrt(max(.001,dot(v,covariance*v)+.3-sy*sy));
  uv=vec2((gl_VertexID&1)==0?-1.:1.,gl_VertexID<2?-1.:1.)*min(3.2,sqrt(2.*log(max(1.,m.w*255.))));
  vec2 displacement=mat2(sx,sy,0.,dy)*uv;
  gl_Position=vec4((xy*focal+displacement)*vec2(2.,-2.)/size,0.,1.);
  uint rgb=uint(c.z);
  color=vec4(vec3(rgb&255u,(rgb>>8)&255u,rgb>>16)/255.,m.w);
  // Blend distant, poorly constrained sky colours toward a daylight gradient.
  // This affects the local viewer only, never the calibrated ROS image.
  float sky=smoothstep(26.,65.,m.z)*.76;
  vec3 horizon=mix(vec3(.85,.9,.95),vec3(.33,.62,.94),clamp(relative.z/z*1.8,0.,1.));
  color.rgb=mix(color.rgb,horizon,sky);
  zNormalized=z/50.;
}`;
const density = header + `
in vec2 uv;flat in vec4 color; flat in float zNormalized;
layout(location=0) out vec4 pixel;
layout(location=1) out vec4 depth;
void main(){
  float alpha=min(.995,color.a*exp(-.5*dot(uv,uv)));
  if(alpha<1./255.)discard;
  pixel=vec4(color.rgb,alpha);
  depth=vec4(min(1.,zNormalized),min(1.,zNormalized*(50./180.)),0.,alpha);
}`;
const quad = header + `
void main(){gl_Position=vec4(gl_VertexID==1?3.:-1.,gl_VertexID==2?3.:-1.,0.,1.);}
`;
const finish = header + `
${atmosphere}
uniform sampler2D rgb,depth,surface,confidence;
uniform highp sampler2D terrain;
uniform vec3 originT,originS;
uniform float centerY,seconds;
// Each lamp pair is a world-space centre and a forward half-length vector.
uniform vec4 lamps[4];
uniform vec4 brake;
uniform int roof;
out vec4 outputColor;
vec3 roadLight(vec2 ground){
  vec2 energy=vec2(0.);
  for(int i=0;i<4;i++){
    vec2 d=ground-lamps[i].xy;
    float halfLength=length(lamps[i].zw);
    if(halfLength<.1)break;
    vec2 axis=lamps[i].zw/halfLength;
    float along=dot(d,axis);
    float across=abs(dot(d,vec2(-axis.y,axis.x)))-.68;
    float front=max(0.,along-halfLength);
    float rear=max(0.,-along-halfLength);
    float beam=across/(.42+.19*front);
    float streak=rear/(.88+2.3*optics.x);
    energy.x+=clamp(front*.4,0.,1.)*exp(-beam*beam-.006*front*front);
    energy.y+=clamp(rear*3.,0.,1.)*exp(-7.*across*across-streak*streak)*(1.+brake[i]);
  }
  return optics.w*optics.w*(energy.x*vec3(.27,.24,.19)+energy.y*vec3(.255,.017,.006));
}
float heightAt(vec2 xy){
  vec2 grid=(xy-originT.xy)/originT.z;
  ivec2 p=clamp(ivec2(floor(grid)),ivec2(0),textureSize(terrain,0)-2);
  vec2 d=fract(grid);
  return mix(mix(texelFetch(terrain,p,0).r,texelFetch(terrain,p+ivec2(1,0),0).r,d.x),
             mix(texelFetch(terrain,p+ivec2(0,1),0).r,texelFetch(terrain,p+ivec2(1,1),0).r,d.x),d.y);
}
void main(){
  vec2 coord=gl_FragCoord.xy/size;
  vec3 color=texture(rgb,coord).rgb;
  vec3 illumination=vec3(0.);
  vec2 xy=(coord-.5)*size*vec2(1.,-1.)/focal;
  vec3 ray=forward+rightDir*xy.x+downDir*xy.y;
  vec4 range=texture(depth,coord);
  float depthZ=range.a<.08?180.:(range.r>.97*range.a?180.*range.g:50.*range.r)/range.a;
  if(ray.z<-.032 && (roof==0||optics.x>0.||optics.w>0.)){
    float dist=(heightAt(eye.xy)-eye.z)/ray.z;
    for(int i=0;i<3;i++)dist=(heightAt(eye.xy+ray.xy*dist)-eye.z)/ray.z;
    vec2 ground=eye.xy+dist*ray.xy;
    vec2 st=((ground-originS.xy)/originS.z+.5)/vec2(textureSize(surface,0));

    float visible=clamp((range.r*50./max(range.a*dist,.01)-.79)*8.,0.,1.);
    float w=visible*clamp((12.85-abs(ground.y-centerY))*.34,0.,1.)*clamp((36.-dist)*.077,0.,1.);
    if(dist>0. && all(greaterThan(st,vec2(0.))) && all(lessThan(st,vec2(1.)))){
        if(roof==0)color=mix(color,texture(surface,st).rgb,w*texture(confidence,st).r);
        if(optics.w>0. && w>0.)illumination=w*roadLight(ground)*(.45+color);
        if(optics.x>0. && abs(downDir.z)>.01){
          float neutral=clamp((.27-(max(color.r,max(color.g,color.b))-min(color.r,min(color.g,color.b))))*6.,0.,1.);
          float wet=optics.x*neutral*w*clamp((6.8-abs(ground.y-centerY))*.4,0.,1.);
          float horizon=.5+focal*forward.z/(downDir.z*size.y);
          float delta=horizon-coord.y;
          // Anchor the ripple pattern to the pavement and animate on the simulation clock.
          float ripple=.003*sin(ground.x*17.+ground.y*31.+seconds*5.)
                      +.002*sin(ground.x*39.-ground.y*7.-seconds*9.);
          vec2 uv=vec2(coord.x,clamp(horizon+delta*.86+ripple,0.,1.));
          vec2 blur=vec2(.002,.006);
          vec3 shine=.25*(texture(rgb,uv-blur).rgb+texture(rgb,uv+blur).rgb+
                          texture(rgb,uv+vec2(-blur.x,blur.y)).rgb+texture(rgb,uv+vec2(blur.x,-blur.y)).rgb);
          float gloss=clamp(.30-.49*delta,.045,.245);
          color+=wet*(shine*gloss-color*(gloss+.23));
          illumination*=1.+wet*(.22+34.*ripple);
        }
    }
  }
  outputColor=vec4(atmos(color,depthZ,illumination),1.);
}`;

function braking(state)
{
  return state.accel < -0.4 || (state.speed < 0.12 && state.target === 0);
}

function setLamps(gl, program, state)
{
  const distance = (a) => Math.hypot(a.x - state.x, a.y - state.y);
  const cars = (state.actors || [])
                 .filter((a) => a.kind === 'car' && Number.isFinite(a.yaw) && distance(a) < 55)
                 .sort((a, b) => distance(a) - distance(b));
  const pairs = new Float32Array(16), brake = new Float32Array(4);
  [state, ...cars.slice(0, 3)].forEach((a, i) => {
    const half = i === 0 ? 2.06 : a.length / 2;
    pairs.set([a.x, a.y, half * Math.cos(a.yaw), half * Math.sin(a.yaw)], i * 4);
    brake[i] = Number(i === 0 ? braking(state) : Boolean(a.brake));
  });
  gl.uniform4fv(gl.getUniformLocation(program, 'lamps[0]'), pairs);
  gl.uniform4fv(gl.getUniformLocation(program, 'brake'), brake);
}

const getImage = async (path) => {
  const im = new Image();
  im.src = path;
  await im.decode();
  return im;
};
const binary = async (path) => (await fetch(path)).arrayBuffer();

function program(gl, vs, fs)
{
  const id = gl.createProgram();
  for (const [type, source] of [[gl.VERTEX_SHADER, vs], [gl.FRAGMENT_SHADER, fs], ]) {
    const shader = gl.createShader(type);
    gl.shaderSource(shader, source);
    gl.compileShader(shader);
    if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(shader));
    gl.attachShader(id, shader);
  }
  gl.linkProgram(id);
  if (!gl.getProgramParameter(id, gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(id));
  gl.useProgram(id);
  return id;
}

function camera(x, y, z, yaw, tilt, lens)
{
  const c = Math.cos(yaw), s = Math.sin(yaw), a = Math.cos(tilt), b = Math.sin(tilt);
  return {
    eye: [x, y, z],
    forward: [c * a, s * a, -b],
    right: [s, -c, 0],
    down: [-c * b, -s * b, -a],
    lens,
    yaw,
    tilt,
  };
}

// Fixed vertical field of view. Wide windows reveal more road on either side.
export function position(state, view, free, aspect = 16 / 9)
{
  const cam = basePosition(state, view, free);
  cam.lens *= 16 / 9 / aspect;
  return cam;
}

function basePosition(state, view, free)
{
  const {x, y, z, yaw} = state;
  if (view === 2)
    return camera(
      x + 0.241 * Math.cos(yaw),
      y + 0.241 * Math.sin(yaw),
      z + 1.977,
      yaw,
      0,
      0.7982,
    );
  if (view === 3) return camera(...free, 0.68);
  return camera(
    x - 8.1 * Math.cos(yaw),
    y - 8.1 * Math.sin(yaw),
    z + 4.15,
    yaw,
    Math.PI / 10,
    0.7125,
  );
}

export function project(cam, point, w, h)
{
  const r = point.map((x, i) => x - cam.eye[i]);
  const dot = (v) => r[0] * v[0] + r[1] * v[1] + r[2] * v[2];
  const d = dot(cam.forward);
  if (d < 0.4) return null;
  const s = (w * cam.lens) / d;
  return [w / 2 + s * dot(cam.right), h / 2 + s * dot(cam.down)];
}

// Match the offline renderer's drop IDs and velocities at a given 60 Hz tick.
function hashDrop(i)
{
  let v = Math.imul(i ^ (i >>> 16), 0x7feb352d);
  v = Math.imul(v ^ (v >>> 15), 0x846ca68b);
  return ((v ^ (v >>> 16)) >>> 0) / 4294967296;
}

function streaks(ctx, tick, rain, exposure)
{
  if (!rain) return;
  const {width: w, height: h} = ctx.canvas;
  const count = Math.round((w * h * rain) / 780), seconds = tick / 60;
  const tint = [0.82, 0.89, 0.96].map(
    (x) => Math.min(255, Math.round(x * 255 * exposure)),
  );
  ctx.save();
  ctx.strokeStyle = 'rgb(' + tint.join(',') + ')';
  for (let layer = 0; layer < 3; layer++) {
    ctx.globalAlpha = (0.063 + 0.038 * layer) * (0.6 + 0.4 * rain);
    ctx.lineWidth = 0.74 + 0.17 * layer;
    ctx.beginPath();
    for (let i = layer; i < count; i += 3) {
      const length = (0.008 + 0.006 * layer) * h * (0.66 + 0.68 * hashDrop(i + 2807));
      const speed = h * (0.65 + 0.585 * layer + 0.28 * hashDrop(i + 983));
      const drift = 0.08 + 0.045 * hashDrop(i + 1137);
      const x = (hashDrop(i + 11077) * w + seconds * drift * speed) % w;
      const y = ((hashDrop(i + 3217) * (h + length) + seconds * speed) % (h + length)) - length;
      ctx.moveTo(x, y);
      ctx.lineTo(x + length * drift, y + length);
    }
    ctx.stroke();
  }
  ctx.restore();
}

const plateCache = new WeakMap();

function drawEve(ctx, plates, lens, w, h, braking)
{
  const [rain, beta, gain, t] = lens;
  if (!rain && !beta && gain === 1 && !t) {
    for (const plate of plates) ctx.drawImage(plate, 0, 0, w, h);
    return;
  }
  const transmission = Math.exp(-beta * 8);
  const key = [w, h, ...lens].join('/');
  let cached = plateCache.get(plates[1]);
  if (cached?.key !== key) {
    // Exposure and haze affect the observer's foreground vehicle too.
    const canvas = cached?.canvas || document.createElement('canvas');
    canvas.width = w;
    canvas.height = h;
    const c = canvas.getContext('2d');
    const amber = t * (1 - t) * (1 - rain);
    const light = [
      1 - t * 0.78 + amber * 1.6,
      1 - t * 0.695 + amber * 0.55,
      1 - t * 0.5 - amber * 0.32,
    ];
    const peak = Math.max(...light);
    c.filter = 'saturate(' + (1 - rain * 0.23) + ') brightness(' + gain * peak * (1 - rain * 0.213) + ')';
    c.drawImage(plates[1], 0, 0, w, h);
    c.filter = 'none';
    if (t) {
      c.globalCompositeOperation = 'multiply';
      c.fillStyle = 'rgb(' + light.map((x) => Math.round((255 * x) / peak)).join(',') + ')';
      c.fillRect(0, 0, w, h);
      c.globalCompositeOperation = 'destination-in';
      c.drawImage(plates[1], 0, 0, w, h);
    }
    c.globalCompositeOperation = 'source-atop';
    c.globalAlpha = 1 - transmission;
    const tint = [
      0.777 - rain * 0.136,
      0.811 - rain * 0.127,
      0.846 - rain * 0.109,
    ].map((x, i) => Math.min(255, Math.round(255 * x * gain * light[i])));
    c.fillStyle = 'rgb(' + tint.join(',') + ')';
    c.fillRect(0, 0, w, h);
    cached = {key, canvas};
    plateCache.set(plates[1], cached);
  }
  ctx.globalAlpha = transmission * (1 - rain * 0.32);
  ctx.drawImage(plates[0], 0, 0, w, h);
  ctx.globalAlpha = 1;
  ctx.drawImage(cached.canvas, 0, 0, w, h);
  if (!t) return;
  // Trace the two rear LED guides on the fixed 1600 x 900 EVE chase plate.
  ctx.scale(w / 1600, h / 900);
  ctx.globalAlpha = Math.min(1, gain * t * transmission * (braking ? 1.7 : 0.85));
  ctx.globalCompositeOperation = 'lighter';
  ctx.strokeStyle = braking ? '#ff4727' : '#f21c07';
  ctx.lineWidth = braking ? 9 : 6;
  ctx.lineCap = 'round';
  ctx.shadowBlur = (braking ? 24 : 14) * h / 900;
  ctx.shadowColor = '#ff2706';
  ctx.beginPath();
  for (const side of [-1, 1]) {
    ctx.moveTo(800 + side * 95, 551);
    ctx.bezierCurveTo(800 + side * 111, 567, 800 + side * 124, 618, 800 + side * 101, 630);
  }
  if (braking) {
    ctx.moveTo(776, 534);
    ctx.lineTo(824, 534);
  }
  ctx.stroke();
}

function paintOverlay(ctx, cam, state, view, plates, ground, planned)
{
  const w = ctx.canvas.width, h = ctx.canvas.height;
  ctx.clearRect(0, 0, w, h);
  const polygon = (points, fill) => {
    const p = points.map((x) => project(cam, x, w, h));
    if (!p.every(Boolean)) return;
    ctx.beginPath();
    for (const xy of p) ctx.lineTo(...xy);
    ctx.closePath();
    ctx.fillStyle = fill;
    ctx.fill();
  };
  if (planned && view !== 2) {
    const stop = state.signal && state.signal.phase !== 'green' && state.signal.stop_x >= state.x + 2.06 ?
      state.signal.stop_x - 0.26 :
      Infinity;
    const line = state.path.filter(
      ([x]) => x < stop && (!state.barrier || x < state.barrier[0] - 0.4) &&
        (state.obstacle == null || x < state.x + state.obstacle - 0.4),
    );
    const edge = (side) => line.map(([x, y]) => [x, y + 0.82 * side, ground(x, y) + 0.08]);
    if (line.length > 1)
      polygon(
        [...edge(-1), ...edge(1).reverse()],
        state.reason === 'yielding' || (Number.isFinite(stop) && state.target === 0) ? 'rgba(255,143,43,.56)' :
                                                                                       'rgba(21,102,255,.54)',
      );
  }
  if (state.barrier) {
    const [x, y, z, dx, dy, dz] = state.barrier;
    const l = y - dy / 2, r = y + dy / 2, b = x - dx / 2, t = x + dx / 2;
    polygon(
      [
        [b - 0.14, l - 0.16, z],
        [t + 0.14, l - 0.16, z],
        [t + 0.14, r + 0.16, z],
        [b - 0.14, r + 0.16, z],
      ],
      '#20191266',
    );
    for (const Y of [l, r])
      polygon(
        [
          [b, Y, z],
          [t, Y, z],
          [t, Y, z + dz],
          [b, Y, z + dz],
        ],
        '#ac490c',
      );
    polygon(
      [
        [b, l, z + dz],
        [t, l, z + dz],
        [t, r, z + dz],
        [b, r, z + dz],
      ],
      '#ffa335',
    );
    const X = cam.eye[0] > x ? t : b;
    const rect = (x0, x1, z0, z1, c) => polygon(
      [
        [X, x0, z + z0],
        [X, x1, z + z0],
        [X, x1, z + z1],
        [X, x0, z + z1],
      ],
      c,
    );
    rect(l, r, 0, dz, '#f77116');
    rect(l, r, 0.11, 0.19, '#cb500f');
    for (let i = 0; i < 6; i++) {
      const y0 = l + 0.05 + i * 0.383;
      polygon(
        [
          [X, y0 + 0.17, z + 0.29],
          [X, y0 + 0.36, z + 0.29],
          [X, y0 + 0.19, z + 0.86],
          [X, y0, z + 0.86],
        ],
        '#fff9f0',
      );
    }
    for (const off of [-0.61, 0.61]) rect(y + off - 0.12, y + off + 0.12, 0.035, 0.14, '#3b3330');
  }
  const lens = optics(state.environment);
  if (view === 1) {
    ctx.save();
    const original = (h * 16) / 9;
    ctx.translate((w - original) / 2, 0);
    drawEve(ctx, plates, lens, original, h, braking(state));
    ctx.restore();
  }
  streaks(ctx, state.tick, lens[0], lens[2] * (1 - 0.48 * lens[3]));
}

export async function buildView(canvas, overlay, meta, repaint)
{
  const gl = canvas.getContext('webgl2', {
    antialias: false,
    alpha: false,
    preserveDrawingBuffer: true,
  });
  const ctx = overlay.getContext('2d');
  const t = meta.terrain, s = meta.surface, h = canvas.height;
  let w = canvas.width;

  function resize()
  {
    const box = canvas.getBoundingClientRect();
    const next = 2 *
      Math.round(
        (Math.min(3.6, Math.max(16 / 9, box.width / Math.max(1, box.height))) * h) / 2,
      );
    if (next === w) return false;
    canvas.width = overlay.width = w = next;
    return true;
  }

  resize();
  const [surface, terrain, confidence, shadow, eve] = await Promise.all([
    getImage('/surface.jpg'),
    binary('/terrain'),
    getImage('/confidence'),
    getImage('/shadow.png'),
    getImage('/eve.png'),
  ]);
  const grid = new Float32Array(terrain);

  function ground(x, y)
  {
    const u = Math.min(
      t.width - 1.0001,
      Math.max(0, (x - t.origin[0]) / t.res),
    );
    const v = Math.min(
      t.height - 1.0001,
      Math.max(0, (y - t.origin[1]) / t.res),
    );
    const i = Math.floor(u), j = Math.floor(v), dx = u - i, dy = v - j;
    const base = j * t.width + i;
    const row = (k) => grid[k] * (1 - dx) + grid[k + 1] * dx;
    return row(base) * (1 - dy) + row(base + t.width) * dy;
  }

  if (!gl || gl.getParameter(gl.MAX_TEXTURE_SIZE) < Math.max(s.width, s.height)) {
    return {
      ground,
      kind: 'Plan view · WebGL 2 unavailable',
      planOnly: true,
      draw(state, view, free, planned) {
        resize();
        const scale = h / 36;
        ctx.fillStyle = '#293631';
        ctx.fillRect(0, 0, w, h);
        ctx.save();
        ctx.translate(w * 0.5, h * 0.72);
        ctx.rotate(state.yaw - Math.PI * 0.5);
        ctx.scale(scale, -scale);
        ctx.translate(-state.x, -state.y);
        ctx.drawImage(surface, ...s.origin, s.width * s.res, s.height * s.res);
        ctx.strokeStyle = '#517bff';
        ctx.lineWidth = 0.16;
        ctx.beginPath();
        for (const p of state.path) ctx.lineTo(...p);
        if (planned) ctx.stroke();
        if (state.barrier) {
          const [x, y] = state.barrier;
          ctx.fillStyle = '#ff9030';
          ctx.fillRect(x - 0.25, y - 1.22, 0.5, 2.44);
        }
        if (state.signal) {
          const {x, y, phase} = state.signal;
          ctx.fillStyle = phase;
          ctx.beginPath();
          ctx.arc(x, y, 0.47, 0, 2 * Math.PI);
          ctx.fill();
        }
        for (const v of state.actors || []) {
          ctx.save();
          ctx.translate(v.x, v.y);
          ctx.rotate(v.yaw);
          ctx.fillStyle = v.color;
          ctx.strokeStyle = '#eee';
          ctx.lineWidth = 0.06;
          ctx.fillRect(-v.length * 0.5, -v.width * 0.5, v.length, v.width);
          ctx.strokeRect(-v.length * 0.5, -v.width * 0.5, v.length, v.width);
          ctx.restore();
        }
        ctx.translate(state.x, state.y);
        ctx.rotate(state.yaw);
        ctx.fillStyle = '#fff';
        ctx.fillRect(-1, -0.91, 4.4, 1.82);
        ctx.fillStyle = '#293631';
        ctx.fillRect(-0.4, -0.8, 2.5, 1.6);
        ctx.restore();
      },
    };
  }
  const cloud = program(gl, gaussian, density), final = program(gl, quad, finish);
  const traffic = await buildTraffic(gl, program, w, h, repaint, s, meta.resources.procedural);
  const scene = await binary('/scene');
  const loc = (p, n) => gl.getUniformLocation(p, n);

  function texture(unit, name, p, linear, ...params)
  {
    gl.activeTexture(gl.TEXTURE0 + unit);
    const obj = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, obj);
    gl.texImage2D(gl.TEXTURE_2D, 0, ...params);
    for (const filter of [gl.TEXTURE_MIN_FILTER, gl.TEXTURE_MAG_FILTER])
      gl.texParameteri(gl.TEXTURE_2D, filter, linear ? gl.LINEAR : gl.NEAREST);
    for (const wrap of [gl.TEXTURE_WRAP_S, gl.TEXTURE_WRAP_T]) gl.texParameteri(gl.TEXTURE_2D, wrap, gl.CLAMP_TO_EDGE);
    gl.useProgram(p);
    gl.uniform1i(loc(p, name), unit);
    return obj;
  }

  texture(
    0,
    'packedData',
    cloud,
    false,
    gl.RGBA32F,
    3072,
    Math.ceil(meta.count / 1024),
    0,
    gl.RGBA,
    gl.FLOAT,
    new Float32Array(scene),
  );
  texture(
    1,
    'terrain',
    final,
    false,
    gl.R32F,
    t.width,
    t.height,
    0,
    gl.RED,
    gl.FLOAT,
    grid,
  );
  texture(2, 'surface', final, true, gl.RGB, gl.RGB, gl.UNSIGNED_BYTE, surface);
  texture(
    3,
    'confidence',
    final,
    true,
    gl.RGBA,
    gl.RGBA,
    gl.UNSIGNED_BYTE,
    confidence,
  );
  gl.uniform3f(loc(final, 'originT'), ...t.origin, t.res);
  gl.uniform3f(loc(final, 'originS'), ...s.origin, s.res);
  const targets = [];
  const fb = gl.createFramebuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER, fb);
  for (const [i, name] of ['rgb', 'depth'].entries()) {
    const tile = texture(
      4 + i,
      name,
      final,
      false,
      gl.RGBA8,
      w,
      h,
      0,
      gl.RGBA,
      gl.UNSIGNED_BYTE,
      null,
    );
    targets.push(tile);
    gl.framebufferTexture2D(
      gl.FRAMEBUFFER,
      gl.COLOR_ATTACHMENT0 + i,
      gl.TEXTURE_2D,
      tile,
      0,
    );
  }
  gl.drawBuffers([gl.COLOR_ATTACHMENT0, gl.COLOR_ATTACHMENT1]);
  if (gl.checkFramebufferStatus(gl.FRAMEBUFFER) !== gl.FRAMEBUFFER_COMPLETE)
    throw Error('Could not initialize depth buffer');
  const sort = new Worker('/sort.js');
  sort.postMessage({scene, count: meta.count}, [scene]);
  const vao = gl.createVertexArray(), buffer = gl.createBuffer();
  gl.bindVertexArray(vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribIPointer(0, 1, gl.UNSIGNED_INT, 4, 0);
  gl.vertexAttribDivisor(0, 1);
  gl.bindVertexArray(null);
  let busy = false, n = 0, last = null;
  sort.onmessage = ({data}) => {
    n = data.length;
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
    busy = false;
    repaint();
  };

  function use(p, cam)
  {
    gl.useProgram(p);
    gl.uniform3fv(loc(p, 'eye'), cam.eye);
    gl.uniform3fv(loc(p, 'forward'), cam.forward);
    gl.uniform3fv(loc(p, 'downDir'), cam.down);
    gl.uniform3fv(loc(p, 'rightDir'), cam.right);
    gl.uniform1f(loc(p, 'focal'), w * cam.lens);
    gl.uniform2f(loc(p, 'size'), w, h);
  }

  return {
    ground,
    kind: '3D Gaussian splats',
    draw(state, view, free, planned) {
      if (resize()) {
        for (const [i, obj] of targets.entries()) {
          gl.activeTexture(gl.TEXTURE0 + 4 + i);
          gl.bindTexture(gl.TEXTURE_2D, obj);
          gl.texImage2D(
            gl.TEXTURE_2D,
            0,
            gl.RGBA8,
            w,
            h,
            0,
            gl.RGBA,
            gl.UNSIGNED_BYTE,
            null,
          );
        }
        last = null;
      }
      gl.viewport(0, 0, w, h);
      const cam = position(state, view, free, w / h);
      if (
        !busy &&
        (!last || Math.abs(last.yaw - cam.yaw) + Math.abs(last.tilt - cam.tilt) > 0.012 ||
         cam.eye.some((v, i) => Math.abs(v - last.eye[i]) > 0.37)))
      {
        busy = true;
        last = cam;
        sort.postMessage(cam);
      }
      gl.bindFramebuffer(gl.FRAMEBUFFER, fb);
      gl.clearBufferfv(gl.COLOR, 0, [0.49, 0.69, 0.91, 0]);
      gl.clearBufferfv(gl.COLOR, 1, [0, 0, 0, 0]);
      gl.enable(gl.BLEND);
      gl.blendFuncSeparate(
        gl.SRC_ALPHA,
        gl.ONE_MINUS_SRC_ALPHA,
        gl.ONE,
        gl.ONE_MINUS_SRC_ALPHA,
      );
      use(cloud, cam);
      gl.bindVertexArray(vao);
      if (n) gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, n);
      gl.bindVertexArray(null);
      gl.disable(gl.BLEND);
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      use(final, cam);
      const lens = optics(state.environment);
      gl.uniform4fv(loc(final, 'optics'), lens);
      if (lens[3]) setLamps(gl, final, state);
      gl.uniform1f(loc(final, 'seconds'), state.tick / 60);
      gl.uniform1f(loc(final, 'centerY'), state.path[0][1]);
      gl.uniform1i(loc(final, 'roof'), view === 2 && !meta.resources.procedural ? 1 : 0);
      gl.drawArrays(gl.TRIANGLES, 0, 3);
      traffic(cam, state.actors, state.signal, lens);
      paintOverlay(ctx, cam, state, view, [shadow, eve], ground, planned);
      return n > 0;
    },
  };
}

export {gaussian, density, program};
