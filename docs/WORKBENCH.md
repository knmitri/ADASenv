# ADASenv Workbench

Workbench is a local parking simulation interface. It runs the native C++
stack through the same Python experiment runner and TCP/JSON protocol as the
CLI. The browser renders observed poses and commands; it never simulates physics.

For a five-minute walkthrough and a recorded fallback, see the
[customer demo guide](CUSTOMER_DEMO.md).

## Install and launch on Windows

Prerequisites: Python 3.10+ (3.12 recommended to avoid dependency deprecation
warnings), Node 22.13+ (LTS recommended), and a Release C++ bridge built with
the repository's normal CMake configuration. In VS Code select Release in
CMake Tools and run **CMake: Build**. MinGW users must put the compiler's runtime
DLL directory on PATH before launching the server.

From the repository root in PowerShell:

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e . -r api/requirements.txt
Push-Location workbench
npm.cmd ci
npm.cmd run build
Pop-Location
# For MinGW only; replace this directory with the one for your toolchain.
$env:PATH = 'C:\Tools\mingw64\bin;' + $env:PATH
.\.venv\Scripts\python.exe -m uvicorn api.app:app --host 127.0.0.1 --port 8000
```

Open **http://127.0.0.1:8000/**. If the root responds with 503, build the
frontend and restart the API. If a stack says “not built,” check the release
executable resolution in the stack catalog. If the executable exists but the
bridge fails to connect, check DLL paths and the server terminal. Use only one
Uvicorn worker and bind to loopback; the API is not an authenticated service.
For UI development, run `npm.cmd run dev` in the frontend directory in a
second terminal and open the Vite URL; its proxy forwards API and WebSocket
traffic to port 8000.

Direct frontend versions are pinned: React 19.1.0, Vite 6.4.6, TypeScript
5.8.3, PixiJS 8.9.2, and ECharts 6.1.0. The npm lockfile does not pin a
registry URL; use your approved registry. Python web versions are pinned in
the [optional requirements](../api/requirements.txt). The API and Node-only
model tests do not require installed frontend packages.

## First simulation

1. In **Simulator**, select **empty perpendicular**, **Slot 0**, and
   **Hybrid A* Parking Stack**. Or inspect the same configuration in **Scenario Explorer**.
2. Leave live pace at **4×** or choose **1×** for closer inspection. Click
   **Launch simulation**. Look for an increasing tick counter, changing ego
   pose, signed speed and command latency. Use **Fit scene**, wheel zoom, drag
   pan, and **Layers** to inspect the manoeuvre.
3. Use **Pause view** to inspect an earlier recorded tick while execution and
   disk recording continue. Use **Follow live** to return to the newest tick.
   Use **Pause simulation** / **Resume simulation** to pause execution at a tick
   boundary, or **Cancel run** to end it and retain the recorded ticks.
4. Open **Engineering Telemetry** or expand the charts below the simulator.
   Click a plot against simulation time to seek. Unavailable telemetry is
   shown as a gap or dash, not a zero.
5. After completion, open **Run Explorer** and select the run ID. Use the
   timeline, step buttons and replay speed to replay without launching C++.
   `completed` is an execution state, separate from the parking outcome. The
   known Hybrid A* perpendicular example can complete at its tick limit without
   parking; inspect the last gear change and the settle timer in replay.

## Compare two recorded runs

Run the same scenario and slot with two stacks or configurations. In **Run
Explorer**, pick the recordings under **Run A** and **Run B**, then click
**Compare runs**. Both must be completed and contain a scene and simulation
samples. Workbench checks the recorded layout, obstacles, goal, vehicle
dimensions and starting pose; a matching scenario name alone is not enough.

Pan, zoom or fit either map to move both cameras together. Use the shared
timeline or click the paired telemetry plot to seek by simulated time. Each map
shows its latest recorded sample at or before that time, with its own plan
revisions and driven trail. A shorter recording holds its final pose and shows
**ENDED** after its last sample; the chart does not extend its signals beyond
the recording. Missing values are gaps or dashes, not zeroes. The metrics table
separates parking outcome from execution status. This view explains differences
between runs; it is not a substitute for matched, unpaced benchmarks.

## Architecture and trace contract

- [Catalog service](../api/catalog.py): existing scenarios and stacks; previews
  use the same simulator reset and physical obstacle geometry as the run.
- [Run manager](../api/runs.py): one worker calls the existing
  [experiment runner](../simulator/experiment_runner.py). Hook invocation is
  opt-in; the CLI and benchmark manifests do not enable Workbench pacing or
   recording. Cancellation is cooperative at event/tick boundaries; execution
   pause does not interrupt an in-flight bridge command. A bridge
  blocked in socket I/O is subject to an 8 s timeout and the existing process
  cleanup path. Cancelling does not delete partial traces.
- [Storage](../api/storage.py): one directory per UUID under `artifacts/workbench`
  by default; override with `ADAS_WORKBENCH_RUNS`. Metadata is atomically
  replaced. Telemetry appends and flushes complete lines independently of all
  clients. On startup, previously unfinished runs are marked failed; retained
  lines remain inspectable. This is a local single-server store, not a database
  or a guarantee against power-loss corruption.
- [FastAPI layer](../api/app.py): `/api/scenarios`, `/api/scenarios/{id}?slot=N`,
   `/api/stacks`, `/api/health`, `/api/runs`, per-run status, pause/resume, cancellation,
  recorded trace and WebSocket subscription. A second launch while a worker
  is active returns 409. Stack or scenario selection must exist in the repository
  catalog; the API does not accept executables or arbitrary paths from the UI.
- [Viewer entry point](../workbench/src/main.tsx): one playback timeline for
  both live and recorded samples. [PixiJS](../workbench/src/Simulator.tsx) draws
  on equal X/Y metre scale with rear-axle reference and Y-up world coordinates.
  [ECharts](../workbench/src/Telemetry.tsx) shows requested, limited and achieved
  actuation separately where available. Target speed at the controller is not
  in the bridge response; waypoint speed is not substituted. Yellow map dots
  are planned cusps; chart direction changes are observed signed-speed changes,
  not a measured gearbox signal. Clearance is instantaneous physical footprint
  distance to static scenario obstacles, not to world boundaries or a swept
  safety bound. Scene preview and replay do not change scoring.

`GET /api/runs/{id}/trace` returns `application/x-ndjson` for terminal runs.
Every line of this Workbench format has `schema_version: 1`, `sequence` (zero
based), `run_id`, `scenario_id`, `event`, `tick`, `sim_time_s` and `data`.
The legacy CLI JSONL format is unchanged.

| Event | Payload and timing |
| --- | --- |
| `lifecycle` | Worker start or terminal execution status/reason. Before scene creation, simulated time is null. |
| `scene` | Tick 0: full reset request, physical obstacle polygons, vehicle dimensions, world bounds and slot geometry. |
| `reset` | Tick 0: original planner response, initial trajectory and planner diagnostics. |
| `trajectory_update` | Emitted before the command's resulting tick. Full authoritative path replaces the previous plan, including changes to interior points. |
| `step` | Post-step tick (`data.step + 1`); before/after state, requested and limited command, achieved steering and Δv/Δt, RTT, scoring and collision flags. Geometry and commands use SI units; RTT is in milliseconds. |
| `result` | Final authoritative episode metrics and scoring data, if available. |

`WS /api/runs/{id}/stream?offset=0` sends batches of up to 64 events with a
byte offset. Reconnect using the **last server-provided offset**. The server
streams from disk; a slow reader has no in-memory queue that the simulation must
drain. A final message has the `run` metadata. Replay uses recorded event order,
not interpolation or rerunning the planner, and ignores a trailing incomplete
line. Simulated timestamps are separate from transport latency and the paced
wall-clock episode duration. Do not compare Workbench wall-clock times against
unpaced, uninstrumented benchmarking trials.

## Tests and current limits

Run the complete Python suites from the repository root with `pytest tests/unit`
and `pytest -m integration tests/integration` in the Workbench environment.
Set `ADAS_REQUIRE_BRIDGE=1` to fail integration tests if the bridge is not built.
Run the configured C++ suite with **CMake: Run Tests**. From the frontend
directory run `npm.cmd test` for geometry/replay model tests. With the built
app running, install Playwright's headless Chromium with
`npx.cmd playwright install chromium --only-shell`, then run
`npm.cmd run test:e2e`. To use an installed browser where automation is
permitted, set `ADAS_BROWSER_CHANNEL=chrome` or `ADAS_BROWSER_CHANNEL=msedge`.
Set `ADAS_WORKBENCH_URL` if the API is serving the production build on a
different local port.

Validation on Windows: 9 configured C++ tests passed; 145 Python unit tests
passed; 8 of 9 Python integration tests passed (the known perpendicular parking
success assertion is the only failure). The TypeScript/Vite production build
and all five Node geometry/replay tests passed; npm audit reported no known
vulnerabilities at validation time. The built page and JavaScript were served
successfully over local HTTP. A real Uvicorn/Hybrid A* run recorded 2,000 ticks;
a WebSocket reconnect and trace download reconstructed all 2,005 events.
Playwright passed in installed Chrome against the production bundle: it verified
the Pixi canvas, advancing live ticks and nonzero speed, reopening the saved
run, stepping replay, and displaying the telemetry charts. A second browser
test compared real Hybrid A* and State Lattice recordings from the same
perpendicular slot. Both runs completed at the tick limit without parking.
Managed Edge blocked automation, and the network proxy denied the bundled
Chromium download on this machine.

Next: add optional benchmark trace export and benchmark-to-Workbench links.
Longer recordings should use indexed/segmented
loading and chart decimation. Concurrent simulations, a scenario editor, and
legacy trace import are deferred.