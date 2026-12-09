# State Lattice parking planner

State Lattice search (see Pivtoraiko, Knepper and Kelly, *Differentially
Constrained Mobile Robot Motion Planning in State Lattices*, 2009) searches a
graph whose vertices are exact discrete vehicle states. Its edges are motions
that satisfy the vehicle model and close on other discrete states. Hybrid A*
instead propagates continuous poses and uses bins for duplicate detection;
two paths reaching the same bin need not end at the same pose.

## Reference implementation

- **Discretization:** a square XY grid anchored at the start rear axle,
  periodic headings spaced at $2\pi/N$ relative to the start yaw, and a
  forward/reverse gear key. A stopped start may choose either gear. A moving
  start uses its current direction and cannot change gear on its first edge.
- **Primitives:** from a heading template at the origin, a nominal bicycle arc
  in each direction and configured steering fraction proposes a nearby grid
  endpoint and discrete heading. The planner checks a 3×3 positional
  neighborhood around the rounded endpoint. Existing analytical Reeds–Shepp
  formulas generate exact closures; only single-gear closures within 0.5–1.75
  times the nominal length are considered. For each proposal, the planner
  selects an available endpoint near the seed with length near the nominal
  length; duplicate destination states keep the shorter template. The steering
  fractions are **proposal controls**, not a restriction on closure segments.
  Closures use straight and vehicle-limited constant-curvature arcs.
- **Generation policy:** lazy and deterministic per heading within a request;
  templates translate to every compatible lattice site. This supports
  changing vehicle and grid configurations without external primitive files.
  An offline library would reduce online setup cost, but must be keyed by
  vehicle curvature, grid, heading phase and primitive settings, validated
  for exact closure, and timed separately from online search in comparisons.
- **Search:** A* with cost equal to travel length plus configurable reverse
  distance, change-of-gear, and absolute heading-travel penalties. The
  rear-axle Euclidean distance to the requested point is a cheap ordering
  heuristic (a lower bound on travel to that point, not necessarily to the
  full slot acceptance region). A reverse 2-D obstacle-distance field or
  obstacle-free Reeds–Shepp distance are candidates for future heuristic
  experiments; neither is needed for the initial baseline. The planner skips
  stale queue entries, bounds expansions and wall time, and reports explicit
  termination and edge/template counters. Nominal heap operations grow as
  $O(E\log E)$ for the queued edges; primitive generation and conservative
  collision queries are additional work. Node counts are not equivalent
  units of work between this and Hybrid A*.
- **Obstacles and goal:** shared `PlanningContext`, scene, swept
  constant-curvature checker/sampler, and slot evaluator. Near the goal the
  first valid analytical connector may finish off-grid; this is bounded and
  avoids requiring the exact requested pose to be on the grid. It does not
  optimize the combined search-plus-handoff cost. Exhaustion returns no
  path, not Hybrid A*'s provisional prefix. The planner emits the existing
  `Waypoint` format with gear stops, so trajectory generation and tracking
  need no changes.

The graph is kinematically feasible for a curvature-limited bicycle, not
actuator-feasible by construction: steering can jump between arcs, and
steering rate, velocity and acceleration are not state dimensions. The
existing tracker, actuator limits and safety rollout still govern actual
execution. Coarse bins or sparse proposals can disconnect valid maneuvers;
there is no completeness or optimality claim in continuous space. The swept
test is conservative and may reject near-contact paths. Hybrid A* retains its
actuator-aware search, native connector and default status.

## Configuration and reproduction

Select `state_lattice` through the stack catalog or `--path-planner`. The
manifest `planner_config` keys below map to CLI `--planner-` options by
replacing underscores with hyphens; the CLI takes comma-separated steering
fractions. Both bridge modes echo the effective config.

| Key | Default |
| --- | ---: |
| `position_resolution_m` | 0.35 |
| `heading_bins` | 24 |
| `primitive_length_m` | 1.5 |
| `steering_fractions` | −1, −0.5, 0, 0.5, 1 |
| `max_expanded_nodes` | 15000 |
| `time_limit_ms` | 3000 |
| `reverse_cost_per_m` | 0 |
| `gear_change_cost` | 4 |
| `steering_cost_per_rad` | 0.08 |

Use the [paired comparison manifest](../catalogs/benchmarks/state_lattice_vs_hybrid.json)
and [offset-bollard manifest](../catalogs/benchmarks/state_lattice_obstacle.json)
with the [manifest benchmark runner](ADAS_PARKING_BENCHMARK.md). The latter
uses the separate `lattice` suite; the existing smoke and benchmark suites do
not change. Both runs compare complete planner implementations under the same
serialized scenario and vehicle conditions, external validator, equivalent
nominal XY/heading resolutions (in the main manifest), and matching node and
wall budgets. Their internal validation, handoffs, costs, and failure policy
still differ. State Lattice time includes scene and per-request template
setup; the native Hybrid A* diagnostic starts after scene setup. Treat these
as component-level results, not an isolated comparison of search algorithms
or evidence about closed-loop parking.

## Measured baseline

Windows / GNU 16.2.0 Release, with a 750 ms planner budget, a 15,000-node cap,
and a 6 s bridge watchdog. Each cell has three measured trials after one
warmup. All paired request hashes matched; all 42 measured trials returned
results. Times below are medians over all attempts, not just successes.

| Scenario | Valid paths, Hybrid / Lattice | Planning ms, Hybrid / Lattice | Path length m on success, Hybrid / Lattice |
| --- | ---: | ---: | ---: |
| Empty perpendicular | 3/3 / 3/3 | 23.7 / 7.9 | 11.39 / 11.26 |
| Empty parallel | 3/3 / 3/3 | 30.3 / 593.1 | 16.25 / 17.71 |
| Parallel end slot | 0/3 / 0/3 | 263.4 / 750.0 | — |
| Tight parallel | 0/3 / 0/3 | 292.6 / 750.0 | — |
| Bollard at perpendicular entrance | 0/3 / 0/3 | 208.9 / 750.0 | — |
| 60° angled between two cars | 3/3 / 3/3 | 84.2 / 168.5 | 22.64 / 22.75 |
| Offset bollard (separate manifest) | 3/3 / 0/3 | 26.0 / 2.3 | 14.69 / — |

The main suite tied at 9/18 valid paths each. Hybrid A* reached its node
budget on the nine unsuccessful trials; State Lattice reached its wall-time
budget. Lattice saved one gear change in empty perpendicular parking; the
other jointly solved scenarios tied on gear changes. The angled case had
0.413 m vs 0.555 m sampled minimum obstacle clearance (Hybrid vs Lattice).
On the offset bollard, Lattice rejected all six checked root edges and
exhausted its frontier. This does not establish that the scene is infeasible;
Hybrid A* found a verified path. The earlier run of the same configurations
also showed that the empty-parallel outcome can change near the time limit.

Report fingerprints: `3b3a754b3e5a273243c3081e415e740f6e473bf7532cde454e8cfbed1b28ba82`
(main) and `fc50b91b636e08e56144d1b5c0ec6c995f34a016f537c36848d8b12f941d5388`
(offset bollard). The next controlled study should fix scenario inputs and
sweep primitive length (including shorter escape edges), grid spacing and
time budgets; separate primitive-generation from collision-check timing and
retain the original baseline. These measurements do not support replacing
Hybrid A* as the default.