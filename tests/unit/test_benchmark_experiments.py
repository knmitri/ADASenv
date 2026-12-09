import json

import pytest

from simulator.benchmark_experiments import classify_planning_result, resolve_manifest, run_manifest
from simulator.benchmark_reporting import aggregate, minimum_clearance, report
from simulator.simulation import AudiA5
from simulator.simulation.challenge import scenario_artifacts_for_suite
from simulator.simulation.scenarios import load_parking_scenario


def manifest():
    return {"experiment_id": "test", "mode": "connector", "scenario_suite": "smoke",
            "scenarios": ["empty_parallel"], "repetitions": 1, "warmups": 1,
            "variants": [{"id": "a", "implementation": "analytical"},
                         {"id": "n", "implementation": "numerical"}]}


def test_manifest_expands_settings_and_rejects_unfair_connector_controls():
    spec = manifest()
    spec["vehicle"] = {"wheelbase": 3.0}
    _, vehicle, _, variants, _ = resolve_manifest(spec, {})
    assert vehicle["length"] == pytest.approx(4.85)
    assert variants[0]["objective"] == "length"
    spec["variants"][1]["clearance_m"] = .25
    with pytest.raises(ValueError, match="must share"):
        resolve_manifest(spec, {})


def test_missing_build_is_journaled_and_reports_can_be_replayed(tmp_path):
    source = tmp_path / "experiment.json"
    source.write_text(json.dumps(manifest()), encoding="utf-8")
    catalog = tmp_path / "catalog.json"
    catalog.write_text('{"stacks": []}', encoding="utf-8")
    out = run_manifest(source, tmp_path / "missing", catalog, tmp_path, plots=False)
    journal = out / "trials.jsonl"
    observations = journal.read_text(encoding="utf-8").splitlines()
    assert len(observations) == 4
    assert all(json.loads(row)["status"] == "incomplete" for row in observations)
    before = (out / "summary.csv").read_bytes()
    summary = report(out, plots=False)
    assert (out / "summary.csv").read_bytes() == before
    assert summary[0]["incomplete"] == 1 and summary[0]["completed_success_rate"] is None
    journal.write_text("\n".join(observations[:-1]) + "\n{", encoding="utf-8")
    assert any("missing_trial" in row["failure_breakdown"] for row in report(out, plots=False))


def test_clearance_detects_obstacle_between_waypoints():
    path = [{"x": x, "y": 0.0, "heading": 0.0} for x in (0.0, 10.0)]
    assert minimum_clearance(path, AudiA5(), []) is None
    assert minimum_clearance(path, AudiA5(), [[[5, -.1], [5.1, -.1], [5.1, .1], [5, .1]]]) == 0
    assert minimum_clearance(path, AudiA5(), [[[5, 2], [5.1, 2], [5.1, 3], [5, 3]]]) == pytest.approx(1.07)


def test_state_lattice_manifest_settings_and_isolated_scenario():
    settings = {"heading_bins": 24, "steering_fractions": [-1, 0, 1], "reverse_cost_per_m": 0}
    variant = {"id": "lattice", "planner": "state_lattice", "planner_config": settings}
    spec = {"experiment_id": "lattice", "mode": "component", "variants": [variant]}
    _, _, _, variants, _ = resolve_manifest(spec, {})
    args = variants[0]["planner_args"]
    assert args[args.index("--planner-steering-fractions") + 1] == "-1.0,0.0,1.0"
    settings["heading_bins"] = 2
    with pytest.raises(ValueError, match="heading_bins"):
        resolve_manifest(spec, {})
    (artifact,) = scenario_artifacts_for_suite("lattice")
    assert artifact not in scenario_artifacts_for_suite("all")
    scenario = load_parking_scenario(artifact)
    assert scenario.scenario_id == "lattice_offset_obstacle"
    assert [obj.object_type for obj in scenario.get_parked_cars()] == ["bollard"]


def test_returned_component_budget_failure_is_an_observed_outcome():
    diagnostics = {"time_limited": True, "planning_time_ms": 750.01, "solution_found": False}
    assert classify_planning_result(diagnostics, False, 6000, "component") == (
        "failure", False, "planning_deadline")
    assert classify_planning_result(diagnostics, False, 6000, "connector") == (
        "incomplete", None, "planning_deadline")


def test_connector_counts_include_failed_validation_but_not_partial_pools():
    metadata = {"scenario_ids": ["test"], "variants": [{"id": "numerical"}], "repetitions": 3}
    details = [
        {"generated_candidates": 12, "unique_candidates": 4, "unique_count_complete": True},
        {"generated_candidates": 8, "unique_candidates": 1, "unique_count_complete": False},
        {"generated_candidates": 2, "unique_candidates": 1, "unique_count_complete": True,
         "generation_deadline_expired": True},
    ]
    trials = [{"scenario_id": "test", "variant_id": "numerical", "is_warmup": False,
               "status": "failure", "connector_diagnostics": detail} for detail in details]
    summary = aggregate(metadata, trials)[0]
    assert summary["generated_candidates_count"] == 2
    assert summary["generated_candidates_median"] == 10
    assert summary["unique_candidates_count"] == 1
    assert summary["unique_candidates_median"] == 4


def test_closed_loop_aggregation_keeps_initial_and_episode_metrics_separate():
    metadata = {"mode": "closed_loop", "scenario_ids": ["test"], "variants": [{"id": "stack"}],
                "repetitions": 3}
    base = {"scenario_id": "test", "variant_id": "stack", "is_warmup": False}
    rows = [
        dict(base, status="success", planning_time_ms=12, path_length_m=10,
             episode={"initial_plan_valid": True, "distance_travelled_m": 8, "collision_ticks": 0,
                      "command_latency_mean_ms": 4, "cross_track_error_max_m": None}),
        dict(base, status="failure", planning_time_ms=16, path_length_m=14,
             episode={"initial_plan_valid": True, "distance_travelled_m": 9, "collision_ticks": 1,
                      "cross_track_error_max_m": .2}),
        dict(base, status="incomplete"),
    ]
    summary = aggregate(metadata, rows)[0]
    assert summary["parking_success_rate"] == pytest.approx(1 / 3)
    assert summary["planning_time_ms_median"] == 14
    assert summary["path_length_m_median"] == 12
    assert summary["distance_travelled_m_median"] == 8.5
    assert summary["collision_ticks_median"] == .5
    assert summary["command_latency_mean_ms_count"] == 1
    assert summary["cross_track_error_max_m_median"] == .2
    assert summary["replan_events_count"] == 0 and summary["replan_events_median"] is None