# ADAS Parking Benchmark

## Manifest-driven comparisons

Use the `simulator.benchmark_experiments` module for new experiments. The
existing `simulator.benchmark` and experiment runner commands remain available.
Build the Release bridge first. On Windows with MinGW, make sure the compiler's
runtime DLL directory is on the invoking shell's `PATH`. From the repository
root, example commands are:

```text
python -m simulator.benchmark_experiments run catalogs/benchmarks/connector_smoke.json
python -m simulator.benchmark_experiments run catalogs/benchmarks/connector_native_smoke.json
python -m simulator.benchmark_experiments run catalogs/benchmarks/component_benchmark.json
python -m simulator.benchmark_experiments run catalogs/benchmarks/closed_loop_smoke.json
python -m simulator.benchmark_experiments report <run-directory>
```

These are demonstrations with one measured repetition, not performance studies.
The closed-loop example intentionally caps the episode at 20 steps to exercise
result collection quickly. Raise the cap for parking success comparisons.

- **Connector:** variants select `analytical` or `numerical`, and either
  `shared` validation with `length` or `length_plus_gear_changes`, or `native`
  validation with the `native` objective. Keep native and shared runs separate.
  Shared variants receive equal generation and selection allocations (half the
  wall budget each, rounded down for generation). `clearance_m`,
  `max_footprint_motion_m` (shared only), and `initial_direction` are matched
  across variants. Direction zero is supported only in shared mode. The shared
  endpoint tolerances are 0.015 m and 0.01 rad. A deadline hit is incomplete even
  if a candidate was returned; raw diagnostics and the path are retained.
  Shared reports show total generated candidates (all converged numerical
  seeds), unique scorable geometries, and duplicate counts before validation.
  Both implementations use the same `duplicate_length_tolerance_m` (default
  `0.001`) and `duplicate_zero_length_tolerance_m` (default `1e-10`). These are
  nonnegative and must match across variants. Native mode retains its original
  policy and does not report shared deduplication counts. The trial journal
  keeps partial counts and deadline flags; report statistics exclude partial
  generation pools and omit unique counts if deduplication did not finish.
- **Component:** `path_planner` invokes a C++ planner directly without the
  tracker or TCP. A returned planner deadline is an observed component failure;
  a missing response at the subprocess watchdog is incomplete.
  `tracker` uses stack catalog entries and checks that the
  executable and arguments other than tracker ID match. Additional generators
  and optimizers need a selectable adapter before they can be benchmarked.
- **Closed loop:** variants select stack catalog IDs, retaining each stack's
  native replanning and control. The execution deadline bounds socket exchanges
  and the episode step cap remains independent. Planning time is the C++ initial
  planning compute diagnostic; transport roundtrips are stored separately in
  the episode payload. A failed parking outcome is distinct from an interrupted
  trial. The report separates initial-plan compute time and valid initial-path
  quality from episode success and execution. Episode metrics include actual
  distance, simulated and wall-clock duration, collision ticks, reported
  replans, per-episode command latency mean/p95/max, and tracker cross-track
  error mean/max. Failed episodes with measurements contribute to episode
  metrics. Replans count ticks with a reported replacement, not planner attempts;
  the count is null unless all ticks reported it. Latency includes TCP; the
  episode p95s are summarized across episodes, not pooled across ticks.
  Cross-track error is the tracker-reported distance to a waypoint in its
  active search window before replanning, not continuous lateral deviation.
  Unsupported telemetry stays missing; CSV observation counts show coverage.

`scenarios` optionally selects scenario IDs from `scenario_suite`; by default
all are included. `vehicle` overrides geometry or limits with SI values.
Hybrid A* variants can supply `planner_config` for position/heading bins, node
budget and internal time limit. See [State Lattice](STATE_LATTICE.md) for its
configuration and paired benchmark manifests. `repetitions` and `warmups` are per variant and
scenario. The stack catalog and Release build directory can be overridden on
the command line. In closed loop the catalog determines the executable; check
its fingerprint rather than assuming it came from the supplied build directory.

Each run saves effective settings and provenance in a metadata JSON document
and appends trial records to a JSONL journal. The report command reads only
these saved inputs and regenerates tables and plots (use `--no-plots` for tables
only). Rates count all scheduled measurements; missing, incomplete and failed
runs are visible separately. Path length is exact segment length for connector
returns and waypoint chord length elsewhere. Clearance is an obstacle-only
physical-footprint statistic sampled at waypoints and interpolated at no more
than 0.1 m and 0.05 rad per interval. It is not a continuous clearance guarantee
or the inflated clearance used by a planner. Empty obstacle sets yield no
clearance observation. Path-quality aggregates are conditional on success in
connector and planner-only benchmarks, or on initial path validity in closed loop;
check their observation counts before comparing. Compare timings from the same
host, binary and build settings, and use more repetitions for tail estimates.

## Framework completion check (2026-12-09)

- Windows MinGW Release: all 9 configured C++ tests passed (optional OMPL
  reference target disabled). All 143 Python unit tests and all 4 new
  manifest integration cases passed. The 4 existing cross-language cases
  returned 3 passes and 1 failure, with no skips.
- The existing perpendicular parking test still fails. The previous commit's
  (`f1f5563`) simulator, run from a detached checkout with the same
  pre-change bridge and native Hybrid A* path, reproduced the same 2,000-step
  failure as the current simulator. This comparison did not separately rebuild
  the old bridge. The initial plan was valid and ended within 1 mm of the goal.
  The vehicle oscillated around the last forward-to-reverse cusp: the handoff
  radius was 0.15 m, but the outgoing reverse leg was only about 0.046 m.
  The trace had no collision, safety override, or reported trajectory
  replacement. At timeout the vehicle was still moving at about 0.135 m/s and
  had 0.119 m position error and 8.36° heading error; the settle timer never
  advanced. Tightening the handoff and changing braking did not park reliably
  and regressed the C++ S-curve tracking test. That experiment was reverted;
  neither the tracker control law nor the test's parking criteria changed.
- Shared connector smoke produced 401 raw numerical candidates, 318 unique
  and 83 duplicates for empty perpendicular parking. The capped closed-loop
  smoke produced two complete measurements; both reached the intentional
  20-tick limit. Those trials demonstrate reporting, not parking performance.

## Legacy two-planner benchmark

The benchmark compares `hybrid_astar` and `reeds_shepp_local` using the same
scenario artifacts, vehicle and simulation configuration, and
`pure_pursuit` tracker in closed-loop mode. Planner-only mode directly invokes
the C++ planner with the same serialized planning request. Neither mode changes
planner settings.

## Build and run

Build the simulator bridge in Release mode. For Linux with a
single-configuration generator:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target tcp_json_sim_bridge -j
```

For Windows with Visual Studio (multi-configuration):

```powershell
cmake -S . -B build
cmake --build build --config Release --target tcp_json_sim_bridge
```

`_release_executable()` checks the `Release` subdirectory for multi-config
generators and the build root for single-config builds; it rejects a
single-configuration build whose `CMAKE_BUILD_TYPE` is not `Release`.

Run the seven-artifact benchmark suite with five measured runs per
planner/scenario and one warm-up per planner/scenario:

```powershell
python -m simulator.benchmark --scenario-suite benchmark
```

Run one scenario, for example:

```powershell
python -m simulator.benchmark `
  --scenario-artifact artifacts\scenarios\benchmark\parallel_end_slot.json `
  --repetitions 5 --warmup-count 1
```

The default `--mode accelerated-closed-loop` runs the full stack and simulator,
with rendering disabled. The loop advances discrete simulation steps as fast as
the machine permits. Inspection found no sleep or real-time/frame pacing in the
simulator step or experiment loop, so this mode makes the existing non-rendered
behavior explicit rather than changing the simulation. The configured `dt`,
vehicle dynamics, controller cadence, actuator limits, and termination checks
are unchanged.

For planner-only measurements, bypassing TCP, tracking, and vehicle execution:

```powershell
python -m simulator.benchmark `
  --mode planner-only `
  --scenario-artifact artifacts\scenarios\benchmark\parallel_end_slot.json `
  --repetitions 5 --warmup-count 1
```

Planner-only mode feeds the C++ planner the same serialized reset request
fields used in the closed-loop protocol. `PlanningDiagnostics.planning_time_ms`
is the planner latency; `planner_only_process_wall_seconds` includes process
startup and request/response overhead. Closed-loop results use the separate
`closed_loop_initial_planning_latency_ms` field. Planner-only trials report
path length, waypoints, direction changes, and discrete path validity, but do
not report episode duration or parking execution success.

Change the measured repetition and warm-up counts with `--repetitions` and
`--warmup-count`. Warm-ups are retained in raw results but excluded from CSV
aggregates. Use `--max-steps` to apply the same diagnostic step cap to both
planners, and `--plots` to add comparison plots. Rendering is disabled during
benchmark runs. Every run creates a unique directory beneath
`artifacts\benchmarks` unless `--output-root` is specified; existing runs are
not overwritten.

The bridge executable must exist in the Release configuration under the
selected `--build-dir`. Debug executables are rejected so their timing is not
mistaken for Release performance.

## Outputs

Each run contains:

- `metadata.json`: commit, OS/architecture, compiler, Python, build, scenario
  hashes/IDs, tracker, vehicle/simulation settings, timeouts, repetitions, and
  the comparison-input fingerprint; SHA-256, size and modification time for
  the actual bridge executable; and relevant CMake behavior/build options.
  The executable hash, Git commit and worktree state are reported separately:
  the benchmark cannot establish that an existing build was produced from the
  current source revision.
- `trials\*.json` and `raw_trials.json`: full individual trial results,
  including warm-ups and captured failure reasons.
- `individual_trials.csv`: measured trials only.
- `scenario_aggregates.csv` and `planner_aggregates.csv`: trial-count-weighted
  effectiveness rates and available latency/path/episode statistics.
- `benchmark_report.md`: concise comparison and metric limitations.
- `logs\*.log`: runner output per trial.
- Optional mode-specific `valid_plan_rate.png` (planner-only) or
  `parking_success_rate.png` (closed-loop), plus `planning_latency.png` and
  `path_length.png`.

## Interpreting metrics

- **Initial planning latency** is the C++ planner's
  `PlanningDiagnostics.planning_time_ms` from the initial ready response. It
  excludes subprocess startup, TCP connection, handshake, and Python-side
  simulation. It does not include trajectory generation/optimization unless
  the planner includes those operations in its diagnostic.
- **Simulated duration** is `simulation_steps * dt`. **Episode wall duration**
  is measured independently from reset through simulator termination; it
  includes planning, TCP exchanges, replanning, and simulation. Their ratio is
  the simulation speed factor. Full trial wall time additionally includes
  process startup, connection/handshake, and shutdown. The runner also records
  the average duration of each Python `sim.step()` call.
- **Path length** is the Euclidean sum over actual initial-plan coordinates.
  Waypoint count is reported separately. Direction changes are missing when
  the planner does not expose direction data.
- **Path validity/collision** checks reported waypoints with the simulator's
  vehicle geometry and collision rules and checks the endpoint against the
  goal slot and heading tolerance. It is discrete waypoint validation, not a
  continuous swept-path guarantee. Initial-plan and final-commanded-path
  validity are reported separately.
- **Success, collision, stuck, timeout, and failure rates** use trials with a
  recorded outcome for that metric; aggregate CSVs include corresponding
  observation counts. Failed/timed-out trials remain in outputs. A missing
  measurement is left blank and does not enter that metric's statistic.
  Aggregate success is calculated from counts, not from unweighted scenario
  percentages.
- Latencies are sensitive to host load and thermal state. Compare planners on
  the same machine and build, and use repeated runs; the benchmark does not
  claim an improvement without measured results.

The built-in scenarios are deterministic and disable random spawning. Planner
order alternates across trials to reduce ordering bias. Both planners receive
the same artifact contents and vehicle/simulation settings; closed-loop runs
also use the same configured tracker. Closed-loop planning latency reports the
initial plan only and does not expose per-replan latency.

## Optional C++ planner integration tests

The regular Python suite excludes tests marked `integration`. After building
the Release bridge as above, run the direct planner checks with:

```powershell
python -m pytest -m integration tests\integration\test_planner_only.py
```

```bash
python -m pytest -m integration tests/integration/test_planner_only.py
```

The tests invoke both planner IDs with the deterministic `parallel_end_slot`
request, validate the response schema and planning diagnostics, parse the path,
and validate it against simulator geometry. They skip with a reason if the
expected Release executable is unavailable and fail explicitly if the planner
process exceeds the timeout. The standard unit command remains
`python -m pytest -q`.
