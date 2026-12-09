"""Exercise all benchmark modes with the Release bridge and isolated output."""

import json
import os

import pytest

from simulator.adas_stack_catalog import PROJECT_ROOT
from simulator.benchmark import _release_executable
from simulator.benchmark_experiments import run_manifest
from simulator.benchmark_reporting import report

pytestmark = pytest.mark.integration


@pytest.fixture
def execute(tmp_path):
    build = PROJECT_ROOT / "build"
    try:
        bridge = _release_executable(build)
    except (OSError, ValueError) as exc:
        if os.environ.get("ADAS_REQUIRE_BRIDGE") == "1":
            pytest.fail(str(exc))
        pytest.skip(str(exc))
    catalog = tmp_path / "stacks.json"
    catalog.write_text(json.dumps({"stacks": [{"id": "hybrid", "executable": str(bridge),
        "args": ["--tcp-client", "--host", "{host}", "--port", "{port}", "--path-planner", "hybrid_astar"]}]}),
        encoding="utf-8")

    def run(mode, variants, **overrides):
        manifest = tmp_path / "manifest.json"
        manifest.write_text(json.dumps(dict({"experiment_id": mode, "mode": mode, "scenario_suite": "smoke",
            "scenarios": ["empty_parallel"], "repetitions": 1, "warmups": 0, "deadline_ms": 10000,
            "variants": variants}, **overrides)), encoding="utf-8")
        directory = run_manifest(manifest, build, catalog, tmp_path / "results", plots=False)
        rows = [json.loads(line) for line in (directory / "trials.jsonl").read_text(encoding="utf-8").splitlines()]
        assert len(rows) == len(variants) * (1 + overrides.get("warmups", 0))
        assert all(r["status"] in {"success", "failure"} for r in rows), [
            (r["variant_id"], r["failure_reason"]) for r in rows]
        assert (directory / "summary.csv").is_file()
        return directory, rows

    return run


@pytest.mark.parametrize("validation", ["shared", "native"])
def test_connector_manifests(execute, validation):
    controls = {"duplicate_length_tolerance_m": .002, "duplicate_zero_length_tolerance_m": 1e-8} if validation == "shared" else {}
    directory, rows = execute("connector", [dict(id=impl, implementation=impl, validation=validation, **controls)
        for impl in ("analytical", "numerical")], warmups=1)
    assert len({r["request_sha256"] for r in rows}) == 1
    assert all(r["is_warmup"] == (r["trial_index"] == 1) for r in rows)
    for row in rows:
        detail = row["connector_diagnostics"]
        if validation == "native":
            assert row["planner_diagnostics"]["reeds_shepp_connector"]["connector_attempts"] == 1
            assert "unique_candidates" not in detail
            continue
        assert detail["duplicate_length_tolerance_m"] == .002
        assert detail["duplicate_zero_length_tolerance_m"] == 1e-8
        assert detail["unique_count_complete"]
        assert detail["generated_candidates"] == detail["unique_candidates"] + detail["duplicate_candidates"] + detail["unscorable_candidates"]
        assert sum(detail["validation_outcomes"].values()) <= detail["unique_candidates"]
        if row["variant_id"] == "numerical":
            assert detail["solver"]["converged"] == detail["generated_candidates"] > 0
    if validation == "shared":
        assert all(r["unique_candidates_count"] == 1 for r in report(directory, plots=False))


def test_path_planner_manifest(execute):
    _, rows = execute("component", [{"id": "baseline", "planner": "hybrid_astar"},
        {"id": "tuned", "planner": "hybrid_astar", "planner_config": {"position_bin": .4}}])
    assert len({row["request_sha256"] for row in rows}) == 1
    configs = {row["variant_id"]: row["planner_configuration"]["position_bin_m"] for row in rows}
    assert configs == {"baseline": .35, "tuned": .4}


def test_closed_loop_manifest(execute):
    directory, (row,) = execute("closed_loop", [{"id": "hybrid", "stack": "hybrid"}], max_steps=5)
    episode = row["episode"]
    assert row["status"] == "failure" and row["failure_kind"] == "episode_limit"
    assert episode["steps"] == episode["command_latency_count"] == episode["replan_observation_count"] == 5
    assert episode["initial_plan_valid"] and episode["cross_track_error_count"] > 0
    assert episode["simulated_duration_seconds"] == pytest.approx(.25)
    before = (directory / "summary.csv").read_bytes()
    overall = report(directory, plots=False)[0]
    assert (directory / "summary.csv").read_bytes() == before
    assert overall["parking_success_rate"] == 0
    assert overall["path_length_m_count"] == 1
    assert overall["command_latency_mean_ms_count"] == overall["cross_track_error_max_m_count"] == 1
    assert overall["distance_travelled_m_median"] == episode["distance_travelled_m"]