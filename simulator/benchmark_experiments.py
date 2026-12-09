"""Manifest-driven benchmark runs. The legacy simulator.benchmark CLI remains available."""

from __future__ import annotations

import argparse
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import platform
import subprocess
import time

from simulator import benchmark as legacy, experiment_runner as runner
from simulator.adas_stack_catalog import DEFAULT_ADAS_STACK_CATALOG, load_adas_stack_catalog, resolve_adas_executable
from simulator.benchmark_metrics import measure_path, path_points_from_response
from simulator.benchmark_reporting import minimum_clearance, report
from simulator.config_loader import get_config
from simulator.simulation.challenge import scenario_artifacts_for_suite
from simulator.simulation.environment import ParkingSimulationEnvironment
from simulator.simulation.scenarios import load_parking_scenario


def fingerprint(value) -> str:
    return hashlib.sha256(json.dumps(legacy._jsonable(value), sort_keys=True,
        separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def integer(value, name, minimum=1, maximum=2_147_483_647):
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValueError(f"{name} must be an integer in [{minimum}, {maximum}]")
    return value


def number(value, name, *, minimum=0.0, strict=False):
    if type(value) not in (int, float) or not math.isfinite(value) or value < minimum or (strict and value == minimum):
        raise ValueError(f"invalid {name}: {value!r}")
    return float(value)


def keys(obj, allowed, label):
    if not isinstance(obj, dict) or set(obj) - set(allowed):
        raise ValueError(f"invalid or unknown fields in {label}")


def resolve_manifest(manifest, stack_catalog):
    keys(manifest, ("experiment_id", "mode", "component", "scenario_suite", "scenarios", "vehicle",
        "deadline_ms", "repetitions", "warmups", "max_steps", "variants"), "manifest")
    mode = manifest.get("mode")
    if mode not in {"connector", "component", "closed_loop"}:
        raise ValueError("mode must be connector, component, or closed_loop")
    if not isinstance(manifest.get("experiment_id"), str) or not manifest["experiment_id"].strip():
        raise ValueError("experiment_id is required")
    component = manifest.get("component", "path_planner") if mode == "component" else None
    if (component not in {None, "path_planner", "tracker"} or
            (mode != "component" and "component" in manifest)):
        raise ValueError("component mode supports path_planner and tracker")
    raw_variants = manifest.get("variants")
    if not isinstance(raw_variants, list) or not raw_variants:
        raise ValueError("variants must be a nonempty array")
    deadline_ms = integer(manifest.get("deadline_ms", 10000), "deadline_ms", 2)
    config = deepcopy(get_config())
    config["simulation"].update(render=False, random_spawn=False)
    if "max_steps" in manifest:
        config["simulation"]["max_episode_steps"] = integer(manifest["max_steps"], "max_steps")
    vehicle = manifest.get("vehicle", {})
    keys(vehicle, runner.vehicle_as_dict(runner.configured_vehicle()), "vehicle")
    for key, value in vehicle.items():
        if key == "max_deceleration":
            if type(value) not in (int, float) or not math.isfinite(value) or value >= 0:
                raise ValueError("max_deceleration must be finite and negative")
        else:
            number(value, key, strict=key not in {"front_overhang", "rear_overhang"})
    config["benchmark_vehicle"] = vehicle
    effective_vehicle = runner.vehicle_as_dict(runner.configured_vehicle(vehicle))
    if (effective_vehicle["max_steering_angle"] >= math.pi / 2 or not math.isclose(effective_vehicle["length"],
            sum(effective_vehicle[key] for key in ("wheelbase", "front_overhang", "rear_overhang")))):
        raise ValueError("inconsistent vehicle geometry or steering angle")
    variants = []
    seen = set()
    for variant in raw_variants:
        allowed = {"id"}
        if mode == "connector":
            allowed |= {"implementation", "validation", "objective", "gear_change_penalty_m",
                        "initial_direction", "clearance_m", "max_footprint_motion_m",
                        "duplicate_length_tolerance_m", "duplicate_zero_length_tolerance_m"}
        elif component == "path_planner":
            allowed |= {"planner", "planner_config"}
        else:
            allowed |= {"stack", "planner_config"} if mode == "closed_loop" else {"stack"}
        keys(variant, allowed, "variant")
        variant_id = variant.get("id")
        if not isinstance(variant_id, str) or not variant_id.strip() or variant_id in seen:
            raise ValueError("variant IDs must be nonempty and unique")
        seen.add(variant_id)
        resolved = dict(variant)
        if mode == "connector":
            validation = variant.get("validation", "shared")
            objective = variant.get("objective", "native" if validation == "native" else "length")
            if (variant.get("implementation") not in {"numerical", "analytical"} or
                    (validation, objective) not in {("native", "native"), ("shared", "length"),
                    ("shared", "length_plus_gear_changes")}):
                raise ValueError("invalid connector implementation, validation, or objective")
            if objective != "length_plus_gear_changes" and "gear_change_penalty_m" in variant:
                raise ValueError("gear_change_penalty_m requires length_plus_gear_changes")
            if validation == "native" and {"max_footprint_motion_m", "duplicate_length_tolerance_m",
                                           "duplicate_zero_length_tolerance_m"} & variant.keys():
                raise ValueError("native connector sampling and deduplication cannot be overridden")
            resolved.update(validation=validation, objective=objective, deadline_ms=deadline_ms,
                initial_direction=integer(variant.get("initial_direction", 1), "initial_direction", -1, 1),
                clearance_m=number(variant.get("clearance_m", .1), "clearance_m"))
            if validation == "shared":
                resolved.update(max_footprint_motion_m=number(variant.get("max_footprint_motion_m", .025),
                    "sampling resolution", strict=True),
                    duplicate_length_tolerance_m=number(variant.get("duplicate_length_tolerance_m", .001),
                        "duplicate_length_tolerance_m"),
                    duplicate_zero_length_tolerance_m=number(variant.get("duplicate_zero_length_tolerance_m", 1e-10),
                        "duplicate_zero_length_tolerance_m"), gear_change_penalty_m=number(
                        variant.get("gear_change_penalty_m", .35 if objective == "length_plus_gear_changes" else 0),
                        "gear penalty"))
            if validation == "native" and resolved["initial_direction"] == 0:
                raise ValueError("native comparisons require initial_direction of -1 or 1")
        elif component == "path_planner":
            if not isinstance(variant.get("planner"), str) or not variant["planner"].strip():
                raise ValueError("planner is required for path_planner comparisons")
        elif variant.get("stack") not in stack_catalog:
            raise ValueError(f"unknown stack: {variant.get('stack')}")
        if mode != "connector":
            tuning = variant.get("planner_config", {})
            planner = variant.get("planner")
            if planner is None:
                stack_args = stack_catalog[variant["stack"]].args
                if "--path-planner" in stack_args and stack_args.index("--path-planner") + 1 < len(stack_args):
                    planner = stack_args[stack_args.index("--path-planner") + 1]
            integer_keys = {"max_expanded_nodes", "time_limit_ms"}
            costs = {"reverse_cost_per_m", "gear_change_cost", "steering_cost_per_rad"}
            if planner == "state_lattice":
                integer_keys |= {"heading_bins"}
                allowed_config = integer_keys | costs | {"position_resolution_m", "primitive_length_m", "steering_fractions"}
            else:
                allowed_config = integer_keys | {"position_bin", "heading_bin"}
            keys(tuning, allowed_config, "planner_config")
            resolved["planner_args"] = []
            for key, value in sorted(tuning.items()):
                if key == "steering_fractions":
                    if not isinstance(value, list) or not 1 <= len(value) <= 25:
                        raise ValueError("steering_fractions must contain 1–25 numbers in [-1, 1]")
                    fractions = [number(f, key, minimum=-1.0) for f in value]
                    if any(f > 1 for f in fractions):
                        raise ValueError("steering fractions must be in [-1, 1]")
                    text = ",".join(map(str, fractions))
                elif key == "heading_bins":
                    text = str(integer(value, key, 4, 360))
                elif key in integer_keys:
                    text = str(integer(value, key))
                else:
                    text = str(number(value, key, strict=key not in costs))
                resolved["planner_args"].extend(("--planner-" + key.replace("_", "-"), text))
        variants.append(resolved)
    if mode == "connector":
        matched = [{k: v for k, v in variant.items() if k not in {"id", "implementation"}} for variant in variants]
        if any(value != matched[0] for value in matched[1:]):
            raise ValueError("connector variants must share validation, objective, direction and geometry controls")
    return config, effective_vehicle, component, variants, deadline_ms


def run_manifest(manifest_path: Path, build_dir: Path, catalog_path: Path, output_root: Path,
                 *, plots=True) -> Path:
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    catalog = load_adas_stack_catalog(catalog_path)
    config, vehicle, component, variants, deadline_ms = resolve_manifest(manifest, catalog)
    repetitions = integer(manifest.get("repetitions", 5), "repetitions")
    warmups = integer(manifest.get("warmups", 1), "warmups", 0)
    mode = manifest["mode"]
    closed = mode == "closed_loop" or component == "tracker"
    artifacts = {}
    for artifact in scenario_artifacts_for_suite(manifest.get("scenario_suite", "benchmark")):
        scenario_id = load_parking_scenario(artifact).scenario_id
        if scenario_id in artifacts:
            raise ValueError(f"duplicate scenario ID: {scenario_id}")
        artifacts[scenario_id] = artifact.resolve()
    selection = manifest.get("scenarios", list(artifacts))
    if not isinstance(selection, list) or not selection or not all(isinstance(s, str) and s in artifacts for s in selection) or len(set(selection)) != len(selection):
        raise ValueError("scenarios must select unique IDs from the configured suite")
    output = legacy._new_output_directory(output_root)
    executable = None
    setup_error = None
    if not closed:
        try:
            executable = legacy._release_executable(build_dir.resolve())
        except (ValueError, OSError) as exc:
            setup_error = str(exc)
    stacks = {}
    binaries = {}
    if executable is not None:
        binaries[str(executable)] = legacy._executable_metadata(executable)
    if closed:
        tracker_baselines = []
        for variant in variants:
            stack = catalog[variant["stack"]]
            binary = resolve_adas_executable(stack.executable)
            binaries[str(binary)] = legacy._executable_metadata(binary)
            args = [*stack.args, *variant["planner_args"]]
            if component == "tracker":
                if args.count("--trajectory-tracker") != 1:
                    raise ValueError("tracker variants need exactly one --trajectory-tracker option")
                index = args.index("--trajectory-tracker")
                if index + 1 >= len(args) or args[index+1].startswith("--"):
                    raise ValueError("missing tracker ID")
                tracker_baselines.append((binary, args[:index] + args[index+2:]))
            stacks[variant["id"]] = {"id": variant["id"], "executable": str(binary), "args": args}
        if tracker_baselines and any(base != tracker_baselines[0] for base in tracker_baselines):
            raise ValueError("tracker component trials must vary only the tracker ID")
        legacy._write_json(output / "resolved_stacks.json", {"stacks": list(stacks.values())})
    metadata = {
        "schema_version": 1, "manifest": manifest, "mode": mode, "component": component,
        "experiment_id": manifest["experiment_id"], "variants": variants, "vehicle": vehicle,
        "simulation": config["simulation"], "deadline_ms": deadline_ms,
        "repetitions": repetitions, "warmups": warmups, "git_commit_sha": legacy._git_sha(),
        "git_worktree_dirty": legacy._git_worktree_dirty(),
        "system": {"host": platform.node(), "os": platform.platform(), "arch": platform.machine(), "processor": platform.processor(),
                   "python": platform.python_version()},
        "build": {"compiler": legacy._compiler_metadata(build_dir), **legacy._cmake_behavior_metadata(build_dir),
                  "binaries": binaries, "closed_loop_build_note": "catalog binaries may not belong to build-dir"},
        "stacks": stacks, "scenario_ids": selection,
        "scenario_sha256": {s: legacy._scenario_hash(artifacts[s]) for s in selection},
        "expected_trials": len(selection) * len(variants) * (repetitions + warmups),
        "setup_error": setup_error,
    }
    metadata["comparison_fingerprint"] = fingerprint(metadata)
    legacy._write_json(output / "metadata.json", metadata)
    with (output / "trials.jsonl").open("w", encoding="utf-8") as journal:
        for s_index, scenario_id in enumerate(selection):
            for index in range(warmups + repetitions):
                ordered = variants if (s_index + index) % 2 == 0 else list(reversed(variants))
                for variant in ordered:
                    row = {
                        "experiment_id": manifest["experiment_id"], "scenario_id": scenario_id,
                        "variant_id": variant["id"], "algorithm": variant.get("implementation", variant.get("planner", variant.get("stack"))),
                        "configuration": variant, "vehicle": vehicle, "git_commit_sha": metadata["git_commit_sha"],
                        "comparison_fingerprint": metadata["comparison_fingerprint"],
                        "trial_index": index + 1, "is_warmup": index < warmups,
                        "status": "incomplete", "success": None, "failure_reason": None,
                    }
                    try:
                        if setup_error:
                            raise RuntimeError(setup_error)
                        run_trial(row, config, artifacts[scenario_id], variant, mode, closed, executable,
                            deadline_ms, output)
                    except Exception as exc:
                        timeout = isinstance(exc, (TimeoutError, subprocess.TimeoutExpired))
                        row.update(status="incomplete", success=None, failure_kind="execution_timeout" if timeout
                            else "execution_error", failure_reason=f"{type(exc).__name__}: {exc}")
                    finally:
                        journal.write(json.dumps(legacy._jsonable(row), allow_nan=False) + "\n")
                        journal.flush()
    report(output, plots=plots)
    return output


def run_trial(row, config, artifact, variant, mode, closed, executable, deadline_ms, output):
    scenario = load_parking_scenario(artifact)
    car = runner.configured_vehicle(config["benchmark_vehicle"])
    sim = ParkingSimulationEnvironment(car, config, scenario=scenario)
    try:
        request = runner.to_jsonable(runner.reset_payload_for_simulation(config, scenario, car, sim, sim.reset()))
        obstacles = [o.get_corners().tolist() for o in scenario.get_parked_cars()]
        row["scene"] = {"obstacles": obstacles, "goal_slot": sim.goal_slot.get_corners().tolist(),
                        "start": request["start"], "goal": request["goal"]}
        row["request_sha256"] = fingerprint(request)
        if closed:
            trial_name = fingerprint([row["scenario_id"], row["variant_id"], row["trial_index"]])[:20]
            trial_path = output / f"episode_{trial_name}.json"
            args = legacy._runner_namespace(planner_id=variant["id"], catalog_path=output / "resolved_stacks.json",
                artifact=artifact, result_path=trial_path, max_steps=config["simulation"]["max_episode_steps"],
                accept_timeout=deadline_ms / 1000, socket_timeout=deadline_ms / 1000)
            args.benchmark_config = deepcopy(config)
            args.benchmark_deadline = time.perf_counter() + deadline_ms / 1000
            with (output / f"episode_{trial_name}.log").open("w", encoding="utf-8") as log:
                with redirect_stdout(log), redirect_stderr(log):
                    runner.run_experiment(args)
            response = json.loads(trial_path.read_text(encoding="utf-8"))
            path = response["initial_planned_path"]
            diagnostics = response["initial_planning_diagnostics"]
            success = bool(response["success"])
            status = "success" if success else "failure"
            reason = None if success else "collision" if response["collision_occurred"] else "episode_limit" if response["timed_out"] else "not_parked"
            row["episode"] = response
        else:
            if mode == "connector":
                request["connector_benchmark"] = variant
                command = [str(executable), "--connect-once"]
            else:
                command = [str(executable), "--plan-once", "--path-planner", variant["planner"], *variant["planner_args"]]
            # The connector has an internal deadline; give it time to serialize diagnostics on expiry.
            started = time.perf_counter()
            process = subprocess.run(command, input=json.dumps(request, allow_nan=False) + "\n",
                capture_output=True, text=True, timeout=deadline_ms / 1000 + (2 if mode == "connector" else 0))
            row["process_wall_ms"] = (time.perf_counter() - started) * 1000
            if process.returncode:
                raise RuntimeError(f"bridge exit {process.returncode}: {process.stderr.strip()}")
            response = json.loads(process.stdout)
            _, diagnostics = legacy._validate_planner_response(response)
            path = path_points_from_response(response)
            if mode == "connector":
                row["connector_diagnostics"] = response["connector_benchmark"]
                valid = diagnostics["solution_found"]  # Do not silently add simulator validation to native mode.
            else:
                valid = diagnostics["solution_found"] and measure_path(path, sim)["path_valid"]
            status, success, reason = classify_planning_result(diagnostics, valid, deadline_ms, mode)
        row.update(path=path, planner_diagnostics=diagnostics,
            planner_configuration=diagnostics.get("planner_configuration"),
            planning_time_ms=diagnostics.get("planning_time_ms"), status=status, success=success,
            failure_kind=reason, failure_reason=reason)
        if mode != "connector":
            row["expanded_nodes"] = diagnostics.get("expanded_nodes")
            row["lattice_edges_checked"] = diagnostics.get("state_lattice", {}).get("edges_checked")
        detail = row.get("connector_diagnostics", {})
        row["path_length_m"] = detail.get("path_length_m", sum(math.hypot(b["x"]-a["x"], b["y"]-a["y"])
            for a, b in zip(path, path[1:])) if path else None)
        row["gear_changes"] = detail.get("gear_changes", sum(a["direction"] != b["direction"]
            for a, b in zip(path, path[1:])) if path and all("direction" in p for p in path) else None)
        row["minimum_clearance_m"] = minimum_clearance(path, car, obstacles)
    finally:
        sim.close()


def classify_planning_result(diagnostics, valid, deadline_ms, mode):
    late = diagnostics["time_limited"] or diagnostics["planning_time_ms"] > deadline_ms
    if late:
        # A returned planner-budget outcome is observed. A missing bridge response
        # is caught by the journal as incomplete; retain connector-mode semantics.
        if mode == "component":
            return "failure", False, "planning_deadline"
        return "incomplete", None, "planning_deadline"
    if valid:
        return "success", True, None
    termination = diagnostics.get("state_lattice", {}).get("termination")
    return "failure", False, "invalid_path" if diagnostics["solution_found"] else termination or "no_solution"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    execute = commands.add_parser("run")
    execute.add_argument("manifest", type=Path)
    execute.add_argument("--build-dir", type=Path, default=legacy.PROJECT_ROOT / "build")
    execute.add_argument("--stack-catalog", type=Path, default=DEFAULT_ADAS_STACK_CATALOG)
    execute.add_argument("--output-root", type=Path, default=legacy.PROJECT_ROOT / "artifacts" / "benchmarks")
    replay = commands.add_parser("report")
    replay.add_argument("directory", type=Path)
    for command in (execute, replay):
        command.add_argument("--no-plots", action="store_true")
    args = parser.parse_args(argv)
    if args.action == "run":
        print(run_manifest(args.manifest, args.build_dir, args.stack_catalog, args.output_root, plots=not args.no_plots))
    else:
        report(args.directory, plots=not args.no_plots)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())