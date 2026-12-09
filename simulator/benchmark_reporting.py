"""Pure result aggregation and plotting for manifest-driven benchmarks."""

from collections import Counter
import csv
import json
import math
from pathlib import Path

import numpy as np

from simulator.simulation.kinematics import VehicleGeometry, polygon_intersects_polygon


def _vertex_distance(points, polygon):
    edges = np.roll(polygon, -1, axis=0) - polygon
    offsets = points[:, None] - polygon
    denom = np.sum(edges**2, axis=1)
    fraction = np.clip(np.sum(offsets * edges, axis=2) / np.where(denom > 0, denom, 1), 0, 1)
    return float(np.min(np.linalg.norm(offsets - fraction[..., None] * edges, axis=2)))


def minimum_clearance(path, vehicle, obstacles):
    """Sampled physical footprint-to-obstacle clearance, not a swept lower bound."""
    if not obstacles or not path or any("heading" not in p for p in path):
        return None
    poses = np.array([[p["x"], p["y"], p["heading"]] for p in path], dtype=float)
    if not np.all(np.isfinite(poses)):
        return None
    polygons = [np.asarray(obstacle, dtype=float) for obstacle in obstacles]
    geometry = VehicleGeometry.from_vehicle(vehicle)
    best = math.inf

    def examine(pose):
        ego = geometry.corners(*pose)
        return min(0.0 if polygon_intersects_polygon(ego, polygon) else
                   min(_vertex_distance(ego, polygon), _vertex_distance(polygon, ego))
                   for polygon in polygons)

    best = examine(poses[0])
    for first, last in zip(poses, poses[1:]):
        if best == 0:
            break
        delta = last - first
        delta[2] = math.atan2(math.sin(delta[2]), math.cos(delta[2]))
        intervals = max(1, math.ceil(max(math.hypot(*delta[:2]) / .1, abs(delta[2]) / .05)))
        if intervals > 10000:
            return None
        for i in range(1, intervals + 1):
            best = min(best, examine(first + delta * (i / intervals)))
            if best == 0:
                break
    return best


CONNECTOR_COUNT_METRICS = ("generated_candidates", "unique_candidates", "duplicate_candidates")
EPISODE_METRICS = ("distance_travelled_m", "simulated_duration_seconds", "episode_wall_clock_seconds",
                   "collision_ticks", "replan_events", "command_latency_mean_ms", "command_latency_p95_ms",
                   "command_latency_max_ms", "cross_track_error_mean_m", "cross_track_error_max_m")
COMPUTE_METRICS = ("planning_time_ms", "expanded_nodes", "lattice_edges_checked", *CONNECTOR_COUNT_METRICS)
METRICS = (*COMPUTE_METRICS, "path_length_m", "gear_changes", "minimum_clearance_m")


def _values(rows, metric):
    if metric in CONNECTOR_COUNT_METRICS:
        details = (r.get("connector_diagnostics", {}) for r in rows)
        values = (d.get(metric) for d in details if not d.get("generation_deadline_expired") and
                  (metric == "generated_candidates" or d.get("unique_count_complete")))
    elif metric in EPISODE_METRICS:
        values = (r.get("episode", {}).get(metric) for r in rows)
    else:
        values = (r.get(metric) for r in rows)
    return [v for v in values if type(v) in (int, float) and math.isfinite(v)]


def aggregate(metadata, trials):
    measured = [row for row in trials if not row["is_warmup"]]
    closed_loop = metadata.get("mode") == "closed_loop"
    results = []
    for scenario_id in [None, *metadata["scenario_ids"]]:
        for variant in metadata["variants"]:
            selected = [r for r in measured if r["variant_id"] == variant["id"] and
                        (scenario_id is None or r["scenario_id"] == scenario_id)]
            expected = metadata["repetitions"] * (1 if scenario_id is not None else len(metadata["scenario_ids"]))
            success = sum(r["status"] == "success" for r in selected)
            failed = sum(r["status"] == "failure" for r in selected)
            failures = Counter(r.get("failure_kind") or "unclassified" for r in selected if r["status"] != "success")
            missing = expected - len(selected)
            if missing:
                failures["missing_trial"] = missing
            result = dict(scenario_id=scenario_id, variant_id=variant["id"], expected=expected,
                observed=len(selected), successful=success, failed=failed, incomplete=expected-success-failed,
                success_rate=success/expected, completed_success_rate=success/(success+failed) if success+failed else None,
                failure_breakdown=json.dumps(dict(sorted(failures.items()))))
            path_rows = [r for r in selected if (r.get("episode", {}).get("initial_plan_valid") is True
                         if closed_loop else r["status"] == "success")]
            if closed_loop:
                result["parking_success_rate"] = success / expected
            for metric in (*METRICS, *(EPISODE_METRICS if closed_loop else ())):
                values = _values(selected if metric in COMPUTE_METRICS or metric in EPISODE_METRICS else path_rows,
                                 metric)
                result.update({f"{metric}_{key}": value for key, value in {
                    "count": len(values), "mean": float(np.mean(values)) if values else None,
                    "median": float(np.median(values)) if values else None,
                    "p95": float(np.percentile(values, 95)) if values else None,
                    "p99": float(np.percentile(values, 99)) if values else None,
                    "min": min(values) if values else None, "max": max(values) if values else None,
                }.items()})
            results.append(result)
    return results


def _read_trials(directory, metadata):
    trials = []
    seen = set()
    journal = directory / "trials.jsonl"
    raw = journal.read_text(encoding="utf-8") if journal.exists() else ""
    variants = {variant["id"] for variant in metadata["variants"]}
    for line in raw.splitlines(keepends=True):
        # A killed writer can leave one unfinished record; count it as missing.
        if not line.endswith("\n"):
            break
        row = json.loads(line)
        identity = (row["scenario_id"], row["variant_id"], row["trial_index"])
        scenario, variant, index = identity
        if (row["comparison_fingerprint"] != metadata["comparison_fingerprint"] or identity in seen or
                scenario not in metadata["scenario_ids"] or variant not in variants or
                type(index) is not int or not 1 <= index <= metadata["repetitions"] + metadata["warmups"] or
                row["is_warmup"] is not (index <= metadata["warmups"]) or
                row["status"] not in {"success", "failure", "incomplete"}):
            raise ValueError("mixed, duplicate or invalid trial records")
        seen.add(identity)
        trials.append(row)
    return trials


def report(directory: Path, *, plots=True):
    metadata = json.loads((directory / "metadata.json").read_text(encoding="utf-8"))
    trials = _read_trials(directory, metadata)
    rows = aggregate(metadata, trials)
    with (directory / "summary.csv").open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    def cell(value):
        return "—" if value is None else f"{value:.3f}" if isinstance(value, float) else str(value).replace("|", "\\|").replace("\n", " ")
    names = ["scenario_id", "variant_id", "expected", "incomplete", "success_rate", "planning_time_ms_mean",
             "planning_time_ms_median", "planning_time_ms_p95", "planning_time_ms_p99", "expanded_nodes_median", "path_length_m_median",
             "gear_changes_median", "minimum_clearance_m_median", "failure_breakdown"]
    if metadata["mode"] == "connector":
        names[-1:-1] = [f"{metric}_median" for metric in CONNECTOR_COUNT_METRICS]
    closed_loop = metadata["mode"] == "closed_loop"
    if closed_loop:
        names = [name for name in names if name not in {"incomplete", "success_rate", "failure_breakdown"}]
    content = [f"# {cell(metadata['experiment_id'])}", "", f"Mode: {metadata['mode']}; "
        f"journaled trials (including warmups): {len(trials)}/{metadata['expected_trials']}.", "",
        f"Comparison fingerprint: `{metadata['comparison_fingerprint']}`", "",
        "Success rate uses all scheduled measured trials. Incomplete runs and failures are distinguished. "
        "Planning time is C++ computation, not process or transport latency. Closed-loop planning time and path "
        "quality describe the initial plan; episode results are stored independently. Path statistics use valid initial "
        "plans in closed loop and successful trials in other modes. Clearance is a sampled physical obstacle distance "
        "(no obstacles: unavailable), "
        "not a continuous guarantee. Tail percentiles are descriptive and unstable with small samples. Do not pool "
        "results across system/build fingerprints.", ""]
    def append_table(columns):
        content.extend(["| " + " | ".join(columns) + " |", "|" + "---|" * len(columns)])
        content.extend("| " + " | ".join(cell("All" if key == "scenario_id" and row[key] is None else row[key])
                       for key in columns) + " |" for row in rows)
    if closed_loop:
        content.extend(["## Initial planning", ""])
    append_table(names)
    if closed_loop:
        content.extend(["", "## Complete episodes", "",
            "Episode columns summarize available measurements from successful and failed episodes. "
            "Latency is a state/command round trip including transport. The median of per-episode p95s is not a pooled tick p95. "
            "Cross-track error is the tracker-reported distance to a waypoint in its active search window, before any replan. "
            "Missing observations are omitted; see CSV for sample counts.", ""])
        append_table(["scenario_id", "variant_id", "expected", "incomplete", "parking_success_rate",
                      *(f"{metric}_median" for metric in EPISODE_METRICS), "failure_breakdown"])
    (directory / "report.md").write_text("\n".join(content) + "\n", encoding="utf-8")
    if plots:
        _plot(directory, metadata, rows, [row for row in trials if not row["is_warmup"]])
    return rows


def _plot(directory, metadata, rows, data):
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg

    def figure(title, ylabel):
        fig = Figure(figsize=(10, 5), layout="constrained")
        FigureCanvasAgg(fig)
        ax = fig.subplots()
        ax.set(title=title, ylabel=ylabel)
        return fig, ax

    variants = [v["id"] for v in metadata["variants"]]
    scenarios = metadata["scenario_ids"]
    aggregate_rows = [r for r in rows if r["scenario_id"] is None]
    fig, ax = figure("Success across scheduled measured trials", "Success rate")
    ax.bar(variants, [r["success_rate"] for r in aggregate_rows])
    ax.set_ylim(0, 1)
    fig.savefig(directory / "success_rates.png")
    fig, ax = figure("Scenario-by-scenario success", "Success rate")
    x = np.arange(len(scenarios))
    width = .8 / len(variants)
    for i, variant in enumerate(variants):
        ax.bar(x + i * width, [r["success_rate"] for r in rows if r["scenario_id"] is not None and
                              r["variant_id"] == variant], width, label=variant)
    ax.set_xticks(x + width * (len(variants)-1) / 2, scenarios, rotation=25, ha="right")
    ax.set_ylim(0, 1)
    ax.legend()
    fig.savefig(directory / "scenario_success.png")
    timings = [(variant, _values([r for r in data if r["variant_id"] == variant], "planning_time_ms")) for variant in variants]
    timings = [(v, t) for v, t in timings if t]
    fig, ax = figure("Planning-time box plots", "Compute time (ms)")
    if timings:
        ax.boxplot([t for _, t in timings])
        ax.set_xticks(range(1, len(timings)+1), [v for v, _ in timings])
    fig.savefig(directory / "planning_time_boxplots.png")
    fig, ax = figure("Planning-time empirical distributions", "Cumulative fraction")
    ax.set_xlabel("Compute time (ms)")
    for variant, values in timings:
        ax.step(sorted(values), np.arange(1, len(values)+1)/len(values), where="post", label=variant)
    if timings:
        ax.legend()
    fig.savefig(directory / "planning_time_distribution.png")
    for i, scenario in enumerate(scenarios, start=1):
        scene_rows = [r for r in data if r["scenario_id"] == scenario and "scene" in r]
        if not scene_rows:
            continue
        fig, ax = figure(f"First reported path per variant: {scenario}", "y (m)")
        scene = scene_rows[0]["scene"]
        for polygon in scene["obstacles"]:
            ax.fill(*np.asarray(polygon).T, color="grey", alpha=.4)
        goal = scene["goal_slot"]
        ax.plot(*np.asarray([*goal, goal[0]]).T, "k--")
        ax.scatter(*scene["start"], marker="x", color="black")
        drawn = False
        for variant in variants:
            candidates = [r for r in scene_rows if r["variant_id"] == variant and r.get("path")]
            if candidates:
                row = candidates[0]
                ax.plot([p["x"] for p in row["path"]], [p["y"] for p in row["path"]],
                        label=f"{variant} ({row['status']})")
                drawn = True
        if drawn:
            ax.legend()
        ax.set(xlabel="x (m)", aspect="equal")
        fig.savefig(directory / f"path_overlay_{i:02}.png")