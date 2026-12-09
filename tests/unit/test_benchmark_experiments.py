import json

import pytest

from simulator.benchmark_experiments import classify_planning_result, resolve_manifest, run_manifest
from simulator.benchmark_reporting import minimum_clearance, report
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