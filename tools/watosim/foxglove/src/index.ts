import type {
  ExtensionContext,
  PanelExtensionContext,
} from "@foxglove/extension";
type State = {
  tick: number;
  scene: string;
  running: boolean;
  speed_mps: number;
  travel_m: number;
  reason: string;
  owner: string;
  end: string;
  epoch: number;
  generation: number;
  clock_error?: string;
  rain?: number;
  visibility_m?: number;
  twilight?: number;
};
const topic = "/watosim/state";
function initPanel(ctx: PanelExtensionContext) {
  ctx.setDefaultPanelTitle("WATOSim");
  const host = ctx.panelElement;
  const root = document.createElement("div");
  root.className = "watosim-controls";
  host.appendChild(root);
  const add = <T extends keyof HTMLElementTagNameMap>(
    tag: T,
    text: string,
    parent: HTMLElement = root,
  ) => {
    const e = document.createElement(tag);
    e.textContent = text;
    parent.appendChild(e);
    return e;
  };
  add(
    "style",
    `
      .watosim-controls {
        font: 13px/1.45 'Styrene A', 'StyreneA', sans-serif;
        color-scheme: dark;
        background: #10161E;
        color: #F6F8FA;
        padding: 14px;
        overflow: auto;
        height: 100%;
        box-sizing: border-box;
      }
      .watosim-controls :is(button, select, input) {
        font: inherit;
        cursor: pointer;
        color: #F6F8FA;
        background: #202D3D;
        border: 1px solid #587697;
        border-radius: 5px;
        padding: 6px 10px;
        max-width: 100%;
      }
      .watosim-controls select { margin: 12px 6px 5px 0; }
      .watosim-controls .drive {
        background: #1F5D96;
        border-color: #4A7EB3;
        font-weight: 600;
      }
      .watosim-controls :is(button, select):enabled:hover {
        background: #4A7EB3;
        color: #060A12;
      }
      .watosim-controls :focus-visible {
        outline: 2px solid #D3E3F3;
        outline-offset: 2px;
      }
      .watosim-controls :disabled {
        color: #BCCEE0;
        background: #1A2430;
        border-color: #35485D;
        cursor: default;
      }
    `,
  );
  const top = add("div", "WATOSim · Ring Road");
  top.style.cssText = "color:#D3E3F3;font-weight:600";
  const clock = add("div", "—");
  clock.style.cssText =
    "font-size:22px;font-variant-numeric:tabular-nums;margin:10px 0 5px";
  const detail = add("div", "Waiting for /watosim/state");
  detail.style.cssText = "color:#D3E3F3;margin-bottom:4px";
  const conditions = add("div", "");
  conditions.style.cssText = "color:#BCCEE0;margin-bottom:14px";
  const token = add("input", "");
  token.type = "password";
  token.autocomplete = "off";
  token.placeholder = "Paste WATOSim control token";
  token.setAttribute("aria-label", "WATOSim control token");
  token.style.cssText = "width:100%;box-sizing:border-box;margin-bottom:8px";
  token.oninput = () => enable();
  const actions = add("div", "");
  actions.style.cssText = "display:flex;gap:6px;flex-wrap:wrap";
  const presets = add("select", "");
  presets.setAttribute("aria-label", "Next scenario");
  for (const [k, v] of Object.entries({
    junction: "Signalized crossing",
    dynamic: "Dynamic crossing",
    reactive: "Reactive traffic",
    merge: "Lane change",
    cycle: "Cyclist crossing",
    fleet: "Fleet",
    lead: "Follow a car",
    mixed: "Mixed traffic",
    crossing: "Pedestrian crossing",
    off: "No traffic",
  }))
    presets.add(new Option(v, k));
  const weather = add("select", "");
  weather.setAttribute("aria-label", "Weather for next scenario");
  for (const [k, v] of Object.entries({
    "": "Keep weather",
    clear: "Clear",
    dusk: "Rain at dusk",
    shower: "Shower",
    fog: "Fog",
  }))
    weather.add(new Option(v, k));
  const buttons: HTMLButtonElement[] = [];
  let current: State | undefined,
    busy = false,
    armed = "",
    timer: number | undefined;
  function enable() {
    const locked = busy || !current || !ctx.callService || !token.value.trim();
    for (const b of buttons) b.disabled = locked;
    presets.disabled = weather.disabled = locked;
  }
  function paint(s: State) {
    if (
      !s ||
      typeof s.speed_mps !== "number" ||
      typeof s.travel_m !== "number" ||
      !Number.isInteger(s.tick)
    )
      return;
    current = s;
    clock.textContent =
      (s.tick / 60).toFixed(2) +
      " s   ·   " +
      (3.6 * s.speed_mps).toFixed(1) +
      " km/h";
    detail.textContent =
      s.scene +
      " · " +
      s.travel_m.toFixed(1) +
      " m · " +
      (s.clock_error || s.end || (s.running ? s.reason : "paused")) +
      " · " +
      s.owner;
    conditions.textContent =
      s.rain != null && s.visibility_m != null && s.twilight != null
        ? `${Math.round(s.rain * 100)}% rain · ${Math.round(s.visibility_m)} m visibility · ${Math.round(s.twilight * 100)}% twilight`
        : "";
    enable();
  }
  function button(action: string, label: string, parent = actions) {
    const b = add("button", label, parent);
    buttons.push(b);
    b.onclick = async () => {
      if (!current || !ctx.callService || busy) return;
      const key = action + (action === "scene" ? presets.value + "/" + weather.value : "");
      if (
        ["reset", "scene"].includes(action) &&
        current.tick > 0 &&
        armed !== key
      ) {
        armed = key;
        msg.textContent =
          "This clears the current trace. Press " +
          label +
          " again within 4 s to confirm.";
        window.clearTimeout(timer);
        timer = window.setTimeout(() => {
          armed = "";
          msg.textContent = "";
        }, 4000);
        return;
      }
      window.clearTimeout(timer);
      armed = "";
      busy = true;
      enable();
      msg.textContent = "";
      try {
        const ans = await ctx.callService(
          "/watosim/control",
          {
            action,
            token: token.value.trim(),
            ...(action === "scene" ? { scene: presets.value, ...(weather.value ? { weather: weather.value } : {}) } : {}),
          },
        );
        paint(ans as State);
      } catch (e) {
        msg.textContent = String(e);
      } finally {
        busy = false;
        enable();
      }
    };
    return b;
  }
  button("play", "Drive").className = "drive";
  button("pause", "Pause");
  button("step", "Step");
  button("reset", "Reset");
  button("scene", "Load scene", root);
  const msg = add("div", "");
  msg.style.cssText = "color:#ffcb88;font-size:12px;margin-top:8px";
  enable();
  ctx.watch("currentFrame");
  ctx.subscribe([{ topic }]);
  ctx.onRender = (render, done) => {
    try {
      for (const m of render.currentFrame ?? [])
        if (m.topic === topic) paint(m.message as State);
    } finally {
      done();
    }
  };
  return () => {
    window.clearTimeout(timer);
    root.remove();
  };
}
export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({ name: "WATOSim controls", initPanel });
}
