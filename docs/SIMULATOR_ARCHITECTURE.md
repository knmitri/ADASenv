# Simulator Architecture

This document covers only `simulator/`: the Python environment that owns
scenario artifacts, authoritative vehicle dynamics, collision and success
scoring, experiments, traces, and optional rendering. It calls the local
adapter described in the [simulation bridge](SIM_BRIDGE_ARCHITECTURE.md); it
does not own ADAS planning or tracking policy.

## Runtime Responsibilities

```mermaid
flowchart LR
    artifact[Scenario artifact] --> runner[experiment_runner]
    runner --> environment[ParkingEnvironment]
    environment --> vehicle[Vehicle dynamics]
    environment --> scoring[Collision and goal scoring]
    runner --> trace[JSONL trace]
    runner --> render[Optional visualizer]
```

The simulator accepts only longitudinal acceleration and front mid-axle
steering angle. It limits those commands using its actuator model, advances the
authoritative bicycle model, and evaluates outcome from the true vehicle
footprint.

Parking completion requires whole-footprint containment, acceptable heading,
and `abs(velocity) <= goal_speed_tolerance_mps` (default 0.05 m/s), maintained
for `goal_settle_time_seconds` (default 0.5 simulated seconds). An interval
counts only when both endpoint states meet these conditions. A collision or
condition violation clears the hold; reset clears it too. Historical
collision-free success remains required by the experiment runner. Settle
time and speed tolerance must be finite and nonnegative; timestep must be
finite and positive. Old benchmark results used pose-only completion and are
not directly comparable with this scoring revision.

Each vehicle step still performs exactly one actuator-aware Euler update.
Collision scoring checks the swept footprint between its endpoints, using
linear rear-axle translation and shortest-angle heading interpolation.
Endpoint convex hulls plus a rotation-error bound conservatively enclose the
motion. Broad-phase rejection and adaptive refinement keep clear intervals
cheap; unresolved overlaps and resource exhaustion fail closed. This can
over-report near-contact collisions, but does not accept a path merely because
its sampled endpoints are clear. Benchmark path validation uses the same
motion queries between waypoints. Nonfinite commands are rejected before
vehicle or episode state changes.

Experiment results include `command_latency_count`, mean/p95/max command
latency in milliseconds, and `command_deadline_miss_count` / miss rate against
the simulation timestep. These measure the state-send to command-receive
roundtrip, including transport and decoding, not just C++ computation. Reset
planning is timed separately. Per-step traces include the latency and deadline
status. A miss means strictly greater than the timestep. The simulation pauses
while waiting for a command, so these are offline observations, not proof of
real-time performance. Effective planner and simulation configuration are
recorded alongside results.

## Module Map

| File or package | Responsibility |
| --- | --- |
| `experiment_runner.py` | Headless experiment lifecycle: selects a scenario and stack, starts the adapter, exchanges state/command messages, writes traces, and optionally renders. |
| `adas_stack_catalog.py` | Resolves the selected stack command from `catalogs/adas_stacks.json`; this is the future UI dropdown source. |
| `config_loader.py`, `config.json` | Simulator parameters and default runtime configuration. |
| `simulation/environment.py` | Scenario reset, simulation step, collision checks, and whole-car-in-slot success semantics. |
| `simulation/vehicle.py` | Vehicle dimensions, actuator limits, velocity limits, and kinematic bicycle update. |
| `simulation/kinematics.py` | Shared Python footprint and kinematic operations. |
| `simulation/controller.py`, `commands.py` | Input command DTOs and actuator limiting at the simulator boundary. |
| `simulation/parking_lot.py` | Perpendicular, parallel, and angled parking geometry. |
| `simulation/scenarios/` | Scenario model, factories, parked cars, and JSON artifact loading/saving. |
| `simulation/challenge.py` | Catalog-suite and slot-selection helpers. |
| `simulation/visualization/` | Optional inspection views; rendering is not required for fast catalog tests. |

## Scenarios and Artifacts

Scenario JSON files are reusable experiment inputs under `artifacts/scenarios/`.
They describe lot geometry, static obstacles, slots, ego state, and the goal
slot. Use `scripts/generate_parking_scenario.py` to generate an artifact, then
review and version it before using it in a suite.

Keep quick deterministic cases in `artifacts/scenarios/smoke/` and broader or
slower coverage in `artifacts/scenarios/benchmark/`. Generated run output goes
to ignored `artifacts/traces/` JSONL files.

## Run and Diagnose

Run the full catalog headlessly for fast feedback:

```powershell
python -m simulator.experiment_runner --adas-stack hybrid_astar --scenario-suite all --port 0
```

Inspect a single case with visualisation and a trace:

```powershell
python -m simulator.experiment_runner `
  --adas-stack hybrid_astar `
  --scenario-artifact artifacts/scenarios/smoke/empty_perpendicular.json `
  --render `
  --trace-dir artifacts/traces `
  --port 0
```

Read a trace in this order: `reset`, planning diagnostics, trajectory updates,
commands and state transitions, then the final result. That separates planner,
tracking, bridge, and simulator failures without making rendering part of the
debug loop.

## Simulator Change Rules

1. Keep vehicle physics authoritative here and update the C++ parity test when
   the bicycle model changes.
2. Keep success evaluation separate from command limiting and collision
   detection where possible.
3. Make scenario assumptions explicit in the artifact schema, never hidden in
   a planner or runner.
4. Add Python unit tests for simulator contracts and run a headless scenario
   after changes to physics, scoring, or scenarios.
