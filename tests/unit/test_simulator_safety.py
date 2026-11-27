"""Parking dwell and continuous endpoint-interpolated footprint contracts."""

from unittest.mock import patch

import numpy as np
import pytest

from simulator.benchmark_metrics import measure_path
from simulator.simulation import AudiA5, ParkingLot, ParkingSimulationEnvironment
from simulator.simulation.commands import MotionCommand
from simulator.simulation.controller import SimulatorController
from simulator.simulation.kinematics import VehicleGeometry, polygon_intersects_polygon
from simulator.simulation.scenarios.models import ScenarioObject
from simulator.simulation.scenarios.parking import ParkingScenario


def _config():
    return {
        "parking_lot": {
            "rows": 6, "cols": 1, "layout": "single_side",
            "origin_x": 20.0, "origin_y": 10.0,
            "slot_width": 2.5, "slot_length": 5.0,
            "gap_between_slots": 0.0, "aisle_width": 6.0,
            "slot_orientation_deg": 90.0,
        },
        "scenario": {"occupancy": 0.0, "seed": 42},
        "simulation": {
            "render": False, "dt": 0.05, "max_episode_steps": 1000,
            "random_spawn": False, "spawn_x": 5.0, "spawn_y": 5.0,
            "spawn_heading": 0.0, "world_min_x": 0.0, "world_min_y": 0.0,
            "goal_heading_tolerance_deg": 10.0,
        },
    }


def _sim(obstacles=(), config=None):
    config = _config() if config is None else config
    scenario = ParkingScenario(
        scenario_id="safety", lot=ParkingLot(config["parking_lot"]),
        goal_slot_index=0, parked_cars=tuple(obstacles),
    )
    sim = ParkingSimulationEnvironment(AudiA5(), config, scenario=scenario)
    sim.reset()
    return sim


def _park(sim, speed=0.0):
    sim.vehicle.x, sim.vehicle.y, sim.vehicle.yaw = sim.get_goal_pose()
    sim.vehicle.vx = speed


def _tick(sim, count=1):
    for _ in range(count):
        _, info = sim.step(0.0, 0.0)
    return info


def _obstacle(x, y, length=0.001, width=0.001):
    return ScenarioObject(
        object_id="thin", object_type="obstacle", x=x, y=y,
        heading=0.0, length=length, width=width,
    )


def test_default_dwell_counts_simulated_time_not_wall_time():
    sim = _sim()
    _park(sim)
    assert sim.goal_speed_tolerance_mps == 0.05
    assert sim.goal_settle_time_seconds == 0.5
    assert not _tick(sim, 9)["goal_reached"]
    info = _tick(sim)
    assert info["goal_reached"]
    assert info["goal_settled_seconds"] == pytest.approx(0.5)


def test_dwell_uses_dt_and_rounds_up_to_a_complete_interval():
    config = _config()
    config["simulation"]["dt"] = 0.03
    sim = _sim(config=config)
    _park(sim)
    assert not _tick(sim, 16)["goal_reached"]
    info = _tick(sim)
    assert info["goal_reached"]
    assert info["goal_settled_seconds"] == pytest.approx(0.51)


@pytest.mark.parametrize("speed", [0.051, -0.051, 0.5, -0.5])
def test_moving_through_goal_does_not_succeed(speed):
    sim = _sim()
    _park(sim, speed)
    info = _tick(sim, 10)
    assert not info["goal_reached"]
    assert info["goal_settled_seconds"] == 0.0


@pytest.mark.parametrize("speed", [0.05, -0.05])
def test_speed_tolerance_includes_both_signed_limits(speed):
    sim = _sim()
    _park(sim, speed)
    assert _tick(sim, 10)["goal_reached"]


@pytest.mark.parametrize("violation", ["speed", "heading", "position", "collision"])
def test_goal_violation_resets_entire_hold(violation):
    sim = _sim()
    _park(sim)
    assert _tick(sim, 6)["goal_settled_seconds"] == pytest.approx(0.3)
    if violation == "speed":
        sim.vehicle.vx = -0.06
    elif violation == "heading":
        sim.vehicle.yaw += np.deg2rad(11.0)
    elif violation == "position":
        sim.vehicle.x -= 1.0
    else:
        with patch.object(sim, "check_motion_collision", return_value=True):
            info = _tick(sim)
        assert info["collision"]
    if violation != "collision":
        info = _tick(sim)
    assert not info["goal_reached"]
    assert info["goal_settled_seconds"] == 0.0
    _park(sim)
    assert not _tick(sim, 9)["goal_reached"]
    assert _tick(sim)["goal_reached"]


def test_reset_clears_settling_counter():
    sim = _sim()
    _park(sim)
    _tick(sim, 9)
    sim.reset()
    _park(sim)
    assert not _tick(sim)["goal_reached"]
    assert not _tick(sim, 8)["goal_reached"]
    assert _tick(sim)["goal_reached"]


def test_arrival_interval_does_not_count_as_full_dwell():
    sim = _sim()
    _park(sim, 0.1)
    # Braking into the tolerance does not retroactively qualify the interval.
    _, info = sim.step(-2.0, 0.0)
    assert info["goal_settled_seconds"] == 0.0
    assert not _tick(sim, 9)["goal_reached"]
    assert _tick(sim)["goal_reached"]


def test_zero_dwell_allows_immediate_stopped_goal_but_not_collision():
    config = _config()
    config["simulation"].update(goal_settle_time_seconds=0.0, goal_speed_tolerance_mps=0.0)
    sim = _sim(config=config)
    _park(sim)
    assert _tick(sim)["goal_reached"]
    with patch.object(sim, "check_motion_collision", return_value=True):
        assert not _tick(sim)["goal_reached"]
    _park(sim, -0.001)
    assert not _tick(sim)["goal_reached"]


@pytest.mark.parametrize("key", ["goal_speed_tolerance_mps", "goal_settle_time_seconds"])
@pytest.mark.parametrize("value", [-0.01, np.nan, np.inf, -np.inf])
def test_goal_settings_require_finite_nonnegative_values(key, value):
    config = _config()
    config["simulation"][key] = value
    with pytest.raises(ValueError, match=key):
        _sim(config=config)


@pytest.mark.parametrize("value", [0.0, -0.1, np.nan, np.inf, -np.inf])
def test_dt_must_be_finite_positive(value):
    config = _config()
    config["simulation"]["dt"] = value
    with pytest.raises(ValueError, match="dt"):
        _sim(config=config)


@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
@pytest.mark.parametrize("index", [0, 1])
def test_nonfinite_commands_are_rejected_without_state_mutation(value, index):
    sim = _sim()
    _park(sim)
    _tick(sim, 2)
    vehicle_before = vars(sim.vehicle).copy()
    trajectory_before = list(sim.trajectory)
    episode_before = (sim.step_count, sim._goal_settle_steps, sim.collision_occurred)
    command = [0.0, 0.0]
    command[index] = value
    with patch.object(sim.vehicle, "update", wraps=sim.vehicle.update) as update:
        with pytest.raises(ValueError, match="finite"):
            sim.step(*command)
        update.assert_not_called()
    assert vars(sim.vehicle) == vehicle_before
    assert sim.trajectory == trajectory_before
    assert (sim.step_count, sim._goal_settle_steps, sim.collision_occurred) == episode_before
    with pytest.raises(ValueError, match="finite"):
        SimulatorController.from_vehicle(sim.vehicle).apply_limits(MotionCommand(*command))


def test_thin_obstacle_tunneling_updates_physics_exactly_once():
    config = _config()
    config["simulation"]["dt"] = 1.0
    sim = _sim([_obstacle(10.0, 5.0, width=3.0)], config)
    sim.vehicle.vx = 10.0
    reference = AudiA5()
    reference.x, reference.y, reference.yaw = 5.0, 5.0, 0.0
    reference.vx, reference.steering_angle = 10.0, 0.0
    reference.update(0.0, 0.0, sim.dt)
    geometry = VehicleGeometry.from_vehicle(sim.vehicle)
    assert not sim.check_collision(geometry.corners(5.0, 5.0, 0.0))
    assert not sim.check_collision(reference.get_corners())
    with patch.object(sim.vehicle, "update", wraps=sim.vehicle.update) as update:
        info = _tick(sim)
        update.assert_called_once_with(0.0, 0.0, 1.0)
    assert info["collision"] and info["collision_occurred"]
    np.testing.assert_array_equal(sim.vehicle.get_corners(), reference.get_corners())
    assert sim.vehicle.vx == reference.vx
    assert sim.vehicle.steering_angle == reference.steering_angle


def test_rotation_padding_detects_obstacle_outside_endpoint_hull():
    obstacle = _obstacle(10.4, 10.4)
    sim = _sim([obstacle])
    geometry = VehicleGeometry.from_vehicle(sim.vehicle)
    start, end = (8.0, 8.0, 0.0), (8.0, 8.0, np.pi / 2)
    corners = [geometry.corners(*pose) for pose in (start, end)]
    assert not any(sim.check_collision(polygon) for polygon in corners)
    hull = sim._motion_hull(np.vstack(corners))
    assert not polygon_intersects_polygon(hull, obstacle.get_corners())
    before = vars(sim.vehicle).copy()
    assert sim.check_motion_collision(start, end)
    assert vars(sim.vehicle) == before


def test_rotation_can_cross_world_bound_between_clear_endpoints():
    sim = _sim()
    x = sim.scenario.lot.lot_width - 3.75
    start, end = (x, 8.0, 0.0), (x, 8.0, 0.5)
    geometry = VehicleGeometry.from_vehicle(sim.vehicle)
    assert not sim.check_collision(geometry.corners(*start))
    assert not sim.check_collision(geometry.corners(*end))
    assert sim.check_motion_collision(start, end)


def test_adaptive_checks_reject_coarse_overlap_without_false_collision():
    # This point overlaps the coarse padded hull but is farther from the axle
    # than any vehicle corner can reach throughout the 90-degree rotation.
    sim = _sim([_obstacle(11.0, 11.0)])
    assert not sim.check_motion_collision((8.0, 8.0, 0.0), (8.0, 8.0, np.pi / 2))


@pytest.mark.parametrize("translation", [0.0, 5.0])
def test_stationary_and_straight_motion_clear_at_world_boundary(translation):
    sim = _sim()
    pose = (5.0, sim.vehicle.width / 2.0, 0.0)
    assert not sim.check_motion_collision(pose, (pose[0] + translation, pose[1], pose[2]))
    outside = (pose[0], pose[1] - 1e-5, pose[2])
    assert sim.check_motion_collision(pose, outside)


def test_collision_boundary_margin_applies_to_swept_bounds():
    config = _config()
    config["simulation"]["collision_boundary_margin"] = 0.2
    sim = _sim(config=config)
    assert sim.check_motion_collision((5.0, 1.0, 0.0), (10.0, 1.0, 0.0))
    assert not sim.check_motion_collision((5.0, 1.14, 0.0), (10.0, 1.14, 0.0))


def test_heading_interpolation_takes_shortest_normalized_turn():
    sim = _sim([_obstacle(10.0, 8.0)])
    assert not sim.check_motion_collision((8.0, 8.0, np.pi - 0.01), (8.0, 8.0, -np.pi + 0.01))


@pytest.mark.parametrize("limit", ["_MOTION_MAX_NODES", "_MOTION_MAX_DEPTH"])
def test_ambiguous_motion_resource_caps_fail_closed(limit):
    sim = _sim([_obstacle(11.0, 11.0)])
    setattr(sim, limit, 0)
    assert sim.check_motion_collision((8.0, 8.0, 0.0), (8.0, 8.0, np.pi / 2))


@pytest.mark.parametrize("index", [0, 1, 2])
@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
def test_nonfinite_motion_poses_fail_closed(index, value):
    sim = _sim()
    bad = [5.0, 5.0, 0.0]
    bad[index] = value
    assert sim.check_motion_collision(bad, (5.0, 5.0, 0.0))
    assert sim.check_motion_collision((5.0, 5.0, 0.0), bad)


def test_nonfinite_footprint_fails_closed():
    sim = _sim()
    corners = sim.vehicle.get_corners()
    corners[0, 0] = np.nan
    assert sim.check_collision(corners)


def test_path_metrics_use_swept_check_between_sparse_waypoints():
    sim = _sim([_obstacle(10.0, 5.0)])
    goal = sim.get_goal_pose()
    path = [
        {"x": x, "y": y, "heading": heading}
        for x, y, heading in [(5.0, 5.0, 0.0), (15.0, 5.0, 0.0), goal]
    ]
    geometry = VehicleGeometry.from_vehicle(sim.vehicle)
    assert all(not sim.check_collision(geometry.corners(point["x"], point["y"], point["heading"])) for point in path)
    result = measure_path(path, sim)
    assert result["path_collision"] is True
    assert result["path_valid"] is False