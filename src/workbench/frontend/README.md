# Workbench frontend

The React layout and components were adapted from the original `scripts/workbench/frontend`.
See [the upstream license](../UPSTREAM_LICENSE). For the complete build and running the
service, see [Workbench](../README.md).

Build and run the isolated browser tests with Node.js 22 in this directory.

```bash
npm ci
npm run build
npx playwright install chromium
npm test
```

With an existing Chromium installation, set `PLAYWRIGHT_CHROMIUM_EXECUTABLE_PATH` to
the executable path and skip the browser installation. Tests mock Workbench on
`127.0.0.1:18090`. The separate live simulation test is opt-in. Only `npm run dev`
proxies API requests to the running Workbench on port 8090.

The UI reads labels and model links from the status response's `catalog`, and
shows configurations discovered for the selected target and input. Planner and
hybrid choices come from `planner_configs` and `hybrid_planner_configs`. During
execution, `reference_status.supported_modes` limits switching. WBC state names
and roles come from `policy`. The running controller supplies `wbc_control.allowed`
for transitions. Adding a backend or changing its filename does not require a
new set of UI controls.
