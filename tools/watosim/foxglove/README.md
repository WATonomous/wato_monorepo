# WATOSim controls for Foxglove

[Launch the simulator](../README.md#drive-ring-road) with `--foxglove-port 8811`. Connect to `ws://127.0.0.1:8811` and import [the layout](WATOSim-Live.json) in a new tab. The standard panels can inspect a live run and call the simulator without an extension.

## Build the optional control panel

From `tools/watosim/foxglove`, use Node.js 20 or later and npm.

```bash
npm ci --ignore-scripts
npx --no-install tsc --noEmit
npm run package
```

If your Foxglove installation supports local extensions, install the generated `.foxe` in Foxglove Desktop. Add **WATOSim controls** to a layout. The panel reads `/watosim/state` and sends requests to `/watosim/control` on the simulator connection. It publishes no vehicle commands.

Press **Drive** in the browser to take control back. Reset and scene selection clear the current trace. Save it first using **File → Save run** in the browser.
