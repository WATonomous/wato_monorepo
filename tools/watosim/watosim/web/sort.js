// Front-to-back culling and a stable far-to-near counting sort off the UI thread.
let centers, bins, indices, count;
const hist = new Uint32Array(32768);
onmessage = ({data: m}) => {
  if (m.scene) {
    const input = new Float32Array(m.scene);
    count = m.count;
    centers = new Float32Array(count * 4);
    bins = new Uint16Array(count);
    indices = new Uint32Array(count);
    for (let i = 0; i < count; ++i) {
      const j = i * 12, k = i * 4;
      for (let n = 0; n < 3; n++) centers[k + n] = input[j + n];
      centers[k + 3] = Math.min(
        15,
        3 * Math.sqrt(Math.max(input[j + 4], input[j + 7], input[j + 9])),
      );
    }
    return;
  }
  const {eye: e, forward: f, right: r, down: v, lens} = m;
  hist.fill(0);
  let n = 0;
  for (let i = 0; i < count; i++) {
    const k = i * 4, x = centers[k] - e[0], y = centers[k + 1] - e[1], z = centers[k + 2] - e[2];
    const d = x * f[0] + y * f[1] + z * f[2];
    if (d < 0.45) continue;
    const size = centers[k + 3] + 0.85;
    if (Math.abs(x * r[0] + y * r[1] + z * r[2]) > size + (d * 0.62) / lens) continue;
    if (Math.abs(x * v[0] + y * v[1] + z * v[2]) > size + (d * (m.aspect ? 0.58 / m.aspect : 0.37)) / lens) continue;
    // Reserve the final 8k bins for far buildings and the sky dome.
    const b = 32767 - Math.min(32767, Math.floor(d < 160 ? d * 150 : 24000 + (d - 160) * 25));
    bins[n] = b;
    indices[n++] = i;
    ++hist[b];
  }
  let offset = 0;
  for (let i = 0; i < hist.length; i++) {
    const a = hist[i];
    hist[i] = offset;
    offset += a;
  }
  const order = new Uint32Array(n);
  for (let i = 0; i < n; i++) order[hist[bins[i]]++] = indices[i];
  postMessage(order, [order.buffer]);
};
