import {buildArticulated} from '/actors.js';

// Keep the browser and weather.py in lockstep, even for older replay files.
export function optics(environment = {})
{
  const bounded = (x, lo, hi, fallback) => Number.isFinite(x) ? Math.max(lo, Math.min(hi, x)) : fallback;
  const rain = bounded(environment?.rain, 0, 1, 0);
  const visibility = bounded(environment?.visibility, 20, 2000, 2000);
  const exposure = bounded(environment?.exposure, -2, 2, 0);
  return [
    rain,
    3.912023 * (1 / visibility - 1 / 2000) + 0.0035 * rain,
    2 ** (exposure / 2.2),
    bounded(environment?.twilight, 0, 1, 0),
  ];
}

export const atmosphere = `
uniform vec4 optics;
vec3 atmos(vec3 color,float z,vec3 emission) {
  if(optics.x>0.){
    float rain=optics.x;
    float gray=dot(color,vec3(.2126,.7152,.0722));
    color=mix(color,vec3(gray),.23*rain)*(1.-vec3(.26,.215,.14)*rain);
  }
  // Grade the captured ambient light and haze. Lamps are emitted separately.
  float t=optics.w;
  vec3 tint=1.-t*vec3(.78,.695,.50)+t*(1.-t)*(1.-optics.x)*vec3(1.6,.55,-.32);
  color=color*tint+emission;
  if(optics.y>0.){
    vec3 air=vec3(.777,.811,.846)-optics.x*vec3(.136,.127,.109);
    color=mix(air*tint,color,exp(-optics.y*clamp(z,0.,180.)));
  }
  return clamp(optics.z*color,0.,1.);
}
`;

// Detail meshes are rendered in the same optical coordinates as the splats.
// Scene colour serves as a low-cost reflection source, depth for occlusion.
const vs = `#version 300 es
precision highp float;
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in vec2 uv;
layout(location=3) in vec3 base;
layout(location=4) in float material;
layout(location=5) in vec3 delta;
layout(location=6) in float rolling;
uniform vec3 eye,forward,rightDir,downDir;
uniform float focal;
uniform vec2 viewport;
uniform vec3 center,scale,extent;
uniform float heading,spin,steer;
uniform vec3 travel;
uniform bool shadow,walker;
out vec3 world,N,color,modelPoint;
out vec2 st;
flat out int kind;
out float z;
void main(){
  float s=sin(heading),c=cos(heading);
  mat3 rot=mat3(c,s,0.,-s,c,0.,0.,0.,1.);
  float a=cos(spin), b=sin(spin);
  mat3 turn=mat3(a,0.,-b,0.,1.,0.,b,0.,a);
  // Turn front hubs about Z after applying roll about each axle.
  if(rolling>.5&&position.x-delta.x>0.){
    float cs=cos(steer),sn=sin(steer);
    turn=mat3(cs,sn,0.,-sn,cs,0.,0.,0.,1.)*turn;
  }
  vec3 local=position+turn*delta-delta;
  vec3 bodyNormal=mix(normal,turn*normal,rolling);
  if(!walker&&rolling<.5&&!shadow){
    float cr=cos(travel.x),sr=sin(travel.x),cp=cos(travel.y),sp=sin(travel.y);
    mat3 suspension=mat3(cp,0.,sp,0.,1.,0.,-sp,0.,cp)*mat3(1.,0.,0.,0.,cr,sr,0.,-sr,cr);
    local=suspension*local+vec3(0.,0.,travel.z);
    bodyNormal=suspension*bodyNormal;
  }
  world=center+rot*(scale*local);
  modelPoint=position;
  N=rot*(bodyNormal/scale);
  color=base;
  kind=int(material+.5);
  st=uv;
  if(shadow && !walker){
    st=vec2((gl_VertexID&1)==0?-1.:1.,gl_VertexID<2?-1.:1.);
    world=center+rot*vec3(st*extent.xy*vec2(.68,.82),.022)+vec3(.04,.088,0.)*extent.z;
    N=vec3(0.,0.,1.);color=vec3(0.);kind=0;
  }
  vec3 ray=world-eye;
  z=dot(ray,forward);
  vec2 lateral=vec2(dot(ray,rightDir),dot(ray,downDir));
  gl_Position=vec4(lateral*focal*vec2(2.,-2.)/viewport,z*1.0008-.19,z);
}`;
const fs = `#version 300 es
precision highp float;
${atmosphere}
in vec3 world,N,color,modelPoint;
in vec2 st;
in float z;
flat in int kind;
uniform vec3 eye,center,paint;
uniform vec4 bulb,lensMask;
uniform bool shadow,suv,walker,textured,braking,lit,procedural;
uniform sampler2D pavement;
uniform vec3 surfaceOrigin;
uniform sampler2D background,linearDepth,atlas;
uniform vec2 viewport;
out vec4 pixel;
vec3 reflection(vec3 r){
  float u=fract(.5+atan(r.y,r.x)/6.2831853);
  vec2 p=vec2(1.-abs(2.*u-1.),clamp(.62+.65*r.z,.02,.98));
  vec2 o=vec2(.007,.005);
  vec3 scenery=.25*(texture(background,p-o).rgb+texture(background,p+o).rgb+
      texture(background,p+vec2(o.x,-o.y)).rgb+texture(background,p+vec2(-o.x,o.y)).rgb);
  vec3 haze=mix(vec3(.16,.215,.19),vec3(.66,.78,.91),smoothstep(.02,.42,r.z));
  return mix(haze,scenery,.49);
}
void main(){
  vec4 obstacle=texture(linearDepth,gl_FragCoord.xy/viewport);
  float depth=50.*obstacle.r/max(.001,obstacle.a);
  // On the flat test road only the actors cross the lanes. The ground
  // splats sit at their feet and cannot be occluders.
  if(!procedural && obstacle.a>.65 && depth<.72*z-.4 && depth<43.)discard;
  vec2 road=((center.xy-surfaceOrigin.xy)/surfaceOrigin.z+.5)/vec2(textureSize(pavement,0));
  vec2 dx=vec2(.21,0.)/(surfaceOrigin.z*vec2(textureSize(pavement,0)));
  float lightLevel=.25*(texture(pavement,road-dx).g+texture(pavement,road+dx).g+
                        texture(pavement,road+dx.yx).g+texture(pavement,road-dx.yx).g);
  float envLight=lit?mix(.73,1.,smoothstep(.153,.553,lightLevel)):1.;
  if(walker){
    // Only the active signal aperture emits. The visor still occludes it.
    vec3 glow=vec3(0.);
    if(bulb.w>0. && modelPoint.x>.30){
      float d=length(modelPoint.yz-vec2(0.,bulb.w));
      float disc=(1.-smoothstep(.13,.145,d))*float(abs(modelPoint.x-.35)<.001);
      glow=bulb.rgb*optics.w*(1.55*disc+.52*exp(-d*d*36.));
    }
    pixel=vec4(atmos(clamp(color+paint*st.x,0.,1.)*envLight,z,glow),st.y);return;
  }
  if(shadow){
    vec2 d=abs(st)*vec2(1.36,1.64);
    float dist=pow(pow(d.x,4.)+pow(d.y,4.),.25);
    float alpha=(1.-smoothstep(.72,1.22,dist))*.65+.12*(1.-smoothstep(.8,1.4,dist));
    pixel=vec4(.018,.026,.043,alpha*envLight*exp(-optics.y*z));return;
  }
  vec3 n=normalize(N),v=normalize(eye-world);
  if(dot(n,v)<0.)n=-n;
  vec3 r=reflect(-v,n),env=reflection(r);
  vec3 sun=normalize(vec3(-.24,-.56,.793));
  float spec=pow(clamp(dot(sun,r),0.,1.),90.)*(1.-.8*optics.w)*(1.-.65*optics.x);
  float fr=pow(1.-clamp(dot(n,v),0.,1.),4.);
  float ao=mix(.56,1.,smoothstep(.07,.58,world.z-center.z));
  float lambert=clamp(dot(n,sun),0.,1.);
  float light=ao*(.56+.2*n.z+.48*lambert);
  vec3 base=textured?texture(atlas,vec2(st.x,1.-st.y)).rgb:color;
  vec3 rgb=base*light;
  if(kind==0){
    base=suv?base*paint/vec3(.659,.671,.69):paint;
    rgb=base*light*(1.-.25*fr)+env*(.15+.35*fr)+spec*.64;
  }
  if(kind==1)rgb=vec3(.038,.06,.08)+env*(.31+.52*fr+.25*max(n.z,0.))+spec*.45;
  if(kind==3||kind==7)rgb=(rgb*.38+env*.68+.18+spec)*(kind==7?.85:1.);
  if(kind==4)rgb=rgb*.66+vec3(.27,.29,.33)+env*.21+spec;
  if(kind==5)rgb=(braking?vec3(1.,.06,.025):vec3(.36,.004,.007))+base*(braking?.18:.22)+spec*.18;
  if(kind==9)rgb=rgb*.95+env*(.05+.16*fr)+spec*.32;
  if(kind==11)rgb=vec3(.91,.45,.04)+rgb*.12;
  if(kind==6)rgb=mix(rgb,vec3(.073,.078,.084),.7)+.035*env;
  if(kind==8)rgb=base*.92;
  if(kind==12)rgb=color;
  vec3 emission=vec3(0.);
  float head=kind==4?1.:0.;
  if(lensMask.w>0. && modelPoint.x>2.1){
    vec2 p=(vec2(abs(modelPoint.y),modelPoint.z)-lensMask.xy)/lensMask.zw;
    head=1.-smoothstep(.68,1.,dot(p,p));
  }
  emission=vec3(1.48,1.39,1.20)*optics.w*head;
  if(kind==5)emission=(braking?vec3(1.4,.13,.045):vec3(.51,.025,.008))*optics.w;
  if(kind==12)emission=color*optics.w*.78;
  pixel=vec4(atmos(rgb*((kind==5||kind==12)?1.:envLight),z,emission),1.);
}`;

function bindModel(gl, data)
{
  const vao = gl.createVertexArray();
  gl.bindVertexArray(vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
  const indexed = data[3] < 0;
  if (indexed) {
    const count = new Uint32Array(data.buffer, 16, 1)[0];
    const end = 20 + 32 * count;
    if (end - 4 * data[3] !== data.byteLength) throw Error('Incomplete vehicle buffer');
    gl.bufferData(
      gl.ARRAY_BUFFER,
      new Uint8Array(data.buffer, 20, 32 * count),
      gl.STATIC_DRAW,
    );
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer());
    gl.bufferData(
      gl.ELEMENT_ARRAY_BUFFER,
      new Uint32Array(data.buffer, end),
      gl.STATIC_DRAW,
    );
  } else
    gl.bufferData(gl.ARRAY_BUFFER, data.subarray(4), gl.STATIC_DRAW);
  let offset = 0;
  [3, 3, 2, 3, 1, 3, 1].forEach((size, index) => {
    gl.enableVertexAttribArray(index);
    if (indexed)
      gl.vertexAttribPointer(
        index,
        size,
        index === 2 ? gl.UNSIGNED_SHORT : gl.HALF_FLOAT,
        index === 2,
        32,
        offset * 2,
      );
    else
      gl.vertexAttribPointer(index, size, gl.FLOAT, false, 64, offset * 4);
    offset += size;
  });
  gl.bindVertexArray(null);
  return {vao, indexed, n: Math.abs(data[3]), size: data.slice(0, 3)};
}

async function fetchModel(gl, name, withAtlas)
{
  const image = withAtlas ? new Image() : null;
  if (image) image.src = '/' + name + '-atlas.jpg';
  const [res] = await Promise.all([
    fetch('/' + name + '.bin'),
    image?.decode(),
  ]);
  if (!res.ok) throw Error('Missing vehicle ' + name);
  const model = bindModel(gl, new Float32Array(await res.arrayBuffer()));
  if (image) {
    gl.activeTexture(gl.TEXTURE6);
    model.atlas = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, model.atlas);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, image);
    gl.generateMipmap(gl.TEXTURE_2D);
    gl.texParameteri(
      gl.TEXTURE_2D,
      gl.TEXTURE_MIN_FILTER,
      gl.LINEAR_MIPMAP_LINEAR,
    );
  }
  return model;
}

// Local dimensions from actor_render._signal and the two atlas-only meshes.
const bulbs = {
  signal_red: [1, 0.075, 0.035, 3.68],
  signal_yellow: [1, 0.61, 0.015, 3.23],
  signal_green: [0.015, 1, 0.41, 2.78],
};
const lenses = {
  van: [0.65, 0.83, 0.115, 0.115],
  truck: [0.96, 0.65, 0.135, 0.072],
};
const unlit = [0, 0, 0, 0];

function fixtures(signal)
{
  if (!signal) return [];
  const pole = {
    ...signal,
    kind: 'fixture',
    model: 'signal_' + signal.phase,
    color: '#ffffff',
    length: 1,
    width: 1,
    height: 1,
    phase: 0,
  };
  const bar = {
    ...pole,
    model: 'stop_bar',
    x: signal.stop_x,
    y: signal.stop_y,
    z: signal.stop_z,
  };
  return [bar.x, bar.y, bar.z].every(Number.isFinite) ? [pole, bar] : [pole];
}

export async function buildTraffic(
  gl,
  program,
  width,
  height,
  repaint,
  surface,
  procedural,
)
{
  const pipeline = program(gl, vs, fs);
  const [manifest, models] = await Promise.all([
    fetch('/fleet.json'),
    buildArticulated(gl),
  ]);
  if (!manifest.ok) throw Error('Missing fleet manifest');
  const fleet = await manifest.json();
  // Load compact fallback models once. Promote to the textured version only when needed.
  await Promise.all(
    Object.keys(fleet).map(async (key) => {
      models[key + '-far'] = await fetchModel(gl, key + '-far', false);
    }),
  );
  const pending = new Set();
  const uniforms = new Map();
  const loc = (k) => {
    if (!uniforms.has(k)) uniforms.set(k, gl.getUniformLocation(pipeline, k));
    return uniforms.get(k);
  };
  gl.useProgram(pipeline);
  gl.activeTexture(gl.TEXTURE6);
  const blank = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, blank);
  gl.texImage2D(
    gl.TEXTURE_2D,
    0,
    gl.RGBA,
    1,
    1,
    0,
    gl.RGBA,
    gl.UNSIGNED_BYTE,
    new Uint8Array([255, 255, 255, 255]),
  );
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
  gl.uniform1i(loc('procedural'), procedural ? 1 : 0);
  gl.uniform1i(loc('atlas'), 6);
  gl.uniform1i(loc('background'), 4);
  gl.uniform1i(loc('linearDepth'), 5);
  gl.uniform1i(loc('pavement'), 2);
  gl.uniform3f(loc('surfaceOrigin'), ...surface.origin, surface.res);
  gl.uniform2f(loc('viewport'), width, height);
  return (cam, actors, signal, lens) => {
    const active = [];
    for (const a of [...(actors || []), ...fixtures(signal)]) {
      const key = a.model || (a.kind === 'car' ? 'sedan' : a.kind);
      const item = fleet[key];
      const x = a.x - cam.eye[0], y = a.y - cam.eye[1], z = a.z - cam.eye[2];
      if (x * cam.forward[0] + y * cam.forward[1] + z * cam.forward[2] < -Math.max(a.length, 4)) continue;
      const d = Math.hypot(x, y, z);
      if (item && d < item.lod + 15 && !models[key] && !pending.has(key)) {
        pending.add(key);
        fetchModel(gl, key, item.atlas)
          .then((mesh) => {
            models[key] = mesh;
            repaint();
          })
          .catch((err) => console.warn('Using distant mesh for', key, err));
      }
      const model = item && (!models[key] || d >= item.lod) ? models[key + '-far'] : models[key];
      if (model) active.push({a, model});
    }
    if (!active.length) return;
    gl.useProgram(pipeline);
    gl.uniform3fv(loc('eye'), cam.eye);
    gl.uniform4fv(loc('optics'), lens);
    gl.uniform3fv(loc('forward'), cam.forward);
    gl.uniform3fv(loc('rightDir'), cam.right);
    gl.uniform3fv(loc('downDir'), cam.down);
    gl.uniform2f(
      loc('viewport'),
      gl.drawingBufferWidth,
      gl.drawingBufferHeight,
    );
    gl.uniform1f(loc('focal'), cam.lens * gl.drawingBufferWidth);
    gl.clearDepth(1);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LESS);
    gl.activeTexture(gl.TEXTURE6);
    for (const shadow of [true, false]) {
      gl.uniform1i(loc('shadow'), Number(shadow));
      if (shadow) {
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      } else
        gl.disable(gl.BLEND);
      gl.depthMask(!shadow);
      for (const {a, model} of active) {
        const dims = [a.length, a.width, a.height];
        gl.uniform3f(loc('center'), a.x, a.y, a.z);
        gl.uniform3fv(loc('extent'), dims);
        gl.uniform3fv(
          loc('scale'),
          dims.map((d, i) => d / model.size[i]),
        );
        gl.uniform1f(loc('heading'), a.yaw);
        gl.uniform1f(loc('spin'), a.phase || 0);
        gl.uniform1f(loc('steer'), a.steer || 0);
        gl.uniform3f(loc('travel'), a.roll || 0, a.pitch || 0, a.heave || 0);
        gl.uniform1i(loc('braking'), Number(Boolean(a.brake)));
        gl.uniform4fv(loc('bulb'), bulbs[a.model] || unlit);
        gl.uniform4fv(loc('lensMask'), lenses[a.model] || unlit);
        gl.uniform1i(loc('lit'), Number(a.kind !== 'fixture'));
        gl.uniform1i(loc('walker'), Number(Boolean(model.draw)));
        gl.uniform1i(loc('suv'), Number(a.model === 'suv'));
        gl.uniform1i(loc('textured'), Number(Boolean(model.atlas)));
        gl.uniform3fv(
          loc('paint'),
          a.color.slice(1).match(/../g).map((x) => parseInt(x, 16) / 255),
        );
        gl.bindTexture(gl.TEXTURE_2D, model.atlas || blank);
        gl.bindVertexArray(model.vao);
        if (model.draw)
          model.draw(a, shadow);
        else if (!shadow && model.indexed)
          gl.drawElements(gl.TRIANGLES, model.n, gl.UNSIGNED_INT, 0);
        else
          gl.drawArrays(
            shadow ? gl.TRIANGLE_STRIP : gl.TRIANGLES,
            0,
            shadow ? 4 : model.n,
          );
      }
    }
    gl.bindVertexArray(null);
    gl.disable(gl.DEPTH_TEST);
  };
}
