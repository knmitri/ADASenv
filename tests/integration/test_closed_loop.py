"""Exercise the real Python/TCP/C++ loop, including stopped-and-settled scoring."""

import json
import os
import subprocess
import sys

import pytest

from simulator.adas_stack_catalog import PROJECT_ROOT
from simulator.benchmark import _release_executable, build_plan_request


@pytest.mark.integration
def test_closed_loop_parks_and_records_diagnostics(tmp_path) -> None:
    try:
        executable = _release_executable(PROJECT_ROOT / "build")
    except (FileNotFoundError, ValueError) as exc:
        if os.environ.get("ADAS_REQUIRE_BRIDGE") == "1":
            pytest.fail(f"Required Release simulator bridge unavailable: {exc}")
        pytest.skip(str(exc))

    catalog = tmp_path / "stacks.json"
    catalog.write_text(json.dumps({"stacks": [{
        "id": "hybrid_astar",
        "name": "Integration Hybrid A*",
        "executable": str(executable),
        "args": ["--tcp-client", "--path-planner", "hybrid_astar",
                 "--host", "{host}", "--port", "{port}"],
    }]}), encoding="utf-8")
    artifact = PROJECT_ROOT / "artifacts/scenarios/smoke/empty_perpendicular.json"
    result_path = tmp_path / "result.json"
    traces = tmp_path / "traces"
    command = [
        sys.executable, "-m", "simulator.experiment_runner",
        "--adas-stack-catalog", str(catalog), "--adas-stack", "hybrid_astar",
        "--scenario-artifact", str(artifact), "--port", "0",
        "--max-steps", "2000", "--log-interval", "0",
        "--trace-dir", str(traces), "--result-json", str(result_path),
    ]
    try:
        completed = subprocess.run(command, cwd=PROJECT_ROOT, capture_output=True,
                                   text=True, timeout=180, check=False)
    except subprocess.TimeoutExpired as exc:
        (tmp_path / "runner.log").write_text(str(exc), encoding="utf-8")
        pytest.fail("Closed-loop runner exceeded 180 seconds")
    (tmp_path / "runner.log").write_text(
        completed.stdout + completed.stderr, encoding="utf-8"
    )
    assert completed.returncode == 0, completed.stdout + completed.stderr
    result = json.loads(result_path.read_text(encoding="utf-8"))
    assert result["success"]
    assert not result["collision_occurred"]
    assert result["command_latency_count"] == result["steps"]
    assert result["planner_configuration"]["position_bin_m"] == 0.35
    assert result["command_latency_max_ms"] >= result["command_latency_mean_ms"] >= 0
    records = [json.loads(line) for path in traces.glob("*.jsonl")
               for line in path.read_text(encoding="utf-8").splitlines()]
    steps = [record for record in records if record["event"] == "step"]
    assert steps[-1]["info"]["goal_settled_seconds"] >= 0.5
    assert abs(steps[-1]["state_after"]["velocity"][0]) <= 0.05


@pytest.mark.integration
def test_planner_only_records_runtime_configuration() -> None:
    try:
        executable = _release_executable(PROJECT_ROOT / "build")
    except (FileNotFoundError, ValueError) as exc:
        if os.environ.get("ADAS_REQUIRE_BRIDGE") == "1":
            pytest.fail(str(exc))
        pytest.skip(str(exc))
    from simulator.experiment_runner import to_jsonable

    request, sim = build_plan_request(
        PROJECT_ROOT / "artifacts/scenarios/smoke/empty_perpendicular.json", max_steps=200
    )
    try:
        completed = subprocess.run(
            [str(executable), "--plan-once", "--planner-position-bin", "0.4",
             "--planner-heading-bin", "0.3", "--planner-max-expanded-nodes", "10",
             "--planner-time-limit-ms", "100"],
            input=json.dumps(to_jsonable(request), allow_nan=False) + "\n",
            capture_output=True, text=True, timeout=10, check=False,
        )
        assert completed.returncode == 0, completed.stderr
        config = json.loads(completed.stdout)["planning_diagnostics"]["planner_configuration"]
        assert config["position_bin_m"] == 0.4
        assert config["heading_bin_rad"] == 0.3
        assert config["max_expanded_nodes"] == 10
        assert config["time_limit_ms"] == 100
    finally:
        sim.close()