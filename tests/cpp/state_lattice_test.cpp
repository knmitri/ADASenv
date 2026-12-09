#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "parking_adas/common/math.hpp"
#include "parking_adas/planning/planning_context.hpp"
#include "parking_adas/state_lattice/state_lattice.hpp"
#include "sim_bridge/cli.hpp"

namespace {
using namespace parking_adas;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

PlanRequest corridor(double goal_x) {
    PlanRequest request;
    request.world_min_x = -20;
    request.world_max_x = 20;
    request.world_min_y = -1.5;
    request.world_max_y = 1.5;
    request.goal = {goal_x, 0, 0};
    request.goal_slot_footprint = {{goal_x-1.05, -1.05}, {goal_x+3.8, -1.05},
        {goal_x+3.8, 1.05}, {goal_x-1.05, 1.05}};
    return request;
}

void test_search() {
    const auto factory = make_path_planner("state_lattice");
    require(std::string(factory->name()) == "state_lattice", "planner factory wiring missing");
    for (int direction : {1, -1}) {
        auto request = corridor(8.4 * direction);
        request.start_direction = 1; // At rest either gear is available.
        StateLatticePlanner planner;
        const auto path = planner.plan(request);
        const auto diagnostics = planner.diagnostics();
        require(path.size() > 2 && diagnostics.solution_found && diagnostics.expanded_nodes > 1,
                "lattice did not find a multi-edge corridor route");
        require(diagnostics.state_lattice.templates_generated > 0 && diagnostics.state_lattice.edges_checked > 0,
                "missing lattice work counters");
        require(std::abs(path.front().x) < 1e-10 && path.front().direction == direction &&
                path.back().target_speed == 0.0, "wrong start gear or missing terminal stop");
        require(std::any_of(path.begin(), path.end(), [direction](const Waypoint& p) {
            return std::abs(p.x - direction * 1.4) < 1e-10 && std::abs(p.y) < 1e-10;
        }), "first primitive did not close at its lattice endpoint");
        const PlanningContext context(request);
        require(context.goal_evaluator().is_satisfied({path.back().x, path.back().y, path.back().heading}),
                "route endpoint did not meet slot constraints");
        for (const auto& point : path) {
            require(!context.collision_checker().is_collision({point.x, point.y, point.heading}),
                    "route contains an invalid pose");
            require(std::abs(point.curvature) <= curvature_from_steering_angle(
                        request.vehicle.max_steering_angle, request.vehicle.wheelbase) + 1e-12,
                    "route exceeds vehicle curvature limit");
        }
    }
    auto blocked = corridor(8.4);
    blocked.static_obstacles = {{4.45, 0, 0, .03, 3.0, {}}};
    StateLatticePlanner planner;
    require(planner.plan(blocked).empty() && !planner.diagnostics().solution_found &&
        planner.diagnostics().state_lattice.edges_rejected > 0, "accepted a route through an impassable obstacle");
    blocked.static_obstacles.front().x = 0;
    require(planner.plan(blocked).empty() && planner.diagnostics().state_lattice.termination == "blocked_start" &&
        planner.diagnostics().expanded_nodes == 0, "blocked start or diagnostic reset failed");
}

parking_adas::StateLatticeConfig parse(std::vector<std::string> values) {
    std::vector<char*> argv;
    for (auto& value : values) argv.push_back(value.data());
    return sim_bridge::parse_lattice_config(static_cast<int>(argv.size()), argv.data());
}

void test_limits_and_configuration() {
    const auto config = parse({"bridge", "--planner-heading-bins", "32", "--planner-steering-fractions", "-1,0,1",
        "--planner-max-expanded-nodes", "1", "--planner-time-limit-ms", "1000", "--planner-position-resolution-m", "0.25",
        "--planner-primitive-length-m", "1.25", "--planner-reverse-cost-per-m", "0", "--planner-gear-change-cost", "5",
        "--planner-steering-cost-per-rad", "0.1"});
    require(config.heading_bins == 32 && config.steering_fractions == std::vector<double>{-1, 0, 1} &&
            config.max_expanded_nodes == 1 && config.position_resolution_m == 0.25 && config.gear_change_cost == 5 &&
            config.steering_cost_per_rad == 0.1 && config.time_limit_ms == 1000 && config.primitive_length_m == 1.25,
            "CLI ignored lattice overrides");
    StateLatticePlanner limited(config);
    require(limited.plan(corridor(8.4)).empty() && limited.diagnostics().expanded_nodes == 1 &&
            limited.diagnostics().state_lattice.termination == "node_limit", "node cap not honored");
        auto moving = corridor(-8.4);
        moving.start_velocity = 0.6;
        const auto path = StateLatticePlanner().plan(moving);
        require(path.size() > 2 && path[0].direction == 1 && path[1].direction == 1 && path[1].x > 0.0,
            "moving start changed gear before its first lattice motion");
    for (const auto& args : std::vector<std::vector<std::string>>{
            {"bridge", "--planner-heading-bins", "0"}, {"bridge", "--planner-steering-fractions", "-1,1.1"},
            {"bridge", "--planner-gear-change-cost", "-1"}, {"bridge", "--planner-primitive-length-m"},
            {"bridge", "--planner-heading-bins", "32", "--planner-heading-bins", "24"}}) {
        bool rejected = false;
        try { parse(args); } catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "invalid CLI option accepted");
    }
}
}  // namespace

int main() {
    try { test_search(); test_limits_and_configuration(); }
    catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
    return 0;
}