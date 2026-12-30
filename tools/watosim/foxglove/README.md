# WATOSim controls for Foxglove

[Launch the simulator](../README.md#drive-ring-road) with `--foxglove-port 8811`. Connect to `ws://127.0.0.1:8811` and import [the layout](WATOSim-Live.json) in a new tab. The standard panels can inspect a live run and call the simulator without an extension.

In WATOSim, open **Foxglove connection** and choose **Copy control token**. Paste it in the extension’s password field or the `token` field in each **Call Service** panel you use. The token changes when the server restarts. Clear tokens before sharing layouts. Sensor topics remain readable without the token.

## Embedded viewer

[Reality View](../README.md#native-panels-inside-reality-view) uses the official `@foxglove/embed` SDK. The local SDK bundle and [starter layout](../watosim/web/foxglove-layout.json) ship with the Python package. The hosted viewer runs in a separate frame and requires Foxglove sign-in. Only the desktop connection can call the simulator service.

To regenerate the SDK module after updating the pinned dependency, run `npm ci --ignore-scripts` and `npm run bundle:embed` here. Check the version in `embed-license.txt` and run `node ../tools/check_foxglove.mjs` with Node 22.12 or newer. The check verifies subscription filtering, loopback addressing and teardown without signing in.

## Build the optional control panel

From `tools/watosim/foxglove`, use Node.js 20 or later and npm.

```bash
npm ci --ignore-scripts
npx --no-install tsc --noEmit
npm run package
```

If your Foxglove installation supports local extensions, install the generated `.foxe` in Foxglove Desktop. Add **WATOSim controls** to a layout. The panel reads `/watosim/state` and sends requests to `/watosim/control` on the simulator connection. It publishes no vehicle commands.

Press **Drive** in the browser to take control back. Reset and scene selection clear the current trace. Save it first using **File → Save run** in the browser.

Choose **Dynamic crossing** and **Rain at dusk**, then **Load scene**. The panel displays the current rain, visibility and twilight. **Keep weather** preserves the existing schedule. For the same action in a desktop service panel, call `/watosim/control` with the following JSON.

```json
{"token": "PASTE_SESSION_TOKEN", "action": "scene", "scene": "dynamic", "weather": "dusk"}
```
