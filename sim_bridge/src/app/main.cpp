#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include <nlohmann/json.hpp>

#include "parking_adas/common/math.hpp"
#include "parking_adas/planning/path_planner.hpp"
#include "parking_adas/planning/planning_context.hpp"
#include "parking_adas/planning/reeds_shepp_connector.hpp"
#include "parking_adas/stack/parking_adas_stack.hpp"
#include "sim_bridge/cli.hpp"
#include "sim_bridge/protocol/simulator_protocol.hpp"
#include "sim_bridge/transport/tcp_client.hpp"

namespace sim_bridge {

namespace {

std::unique_ptr<parking_adas::PathPlanner> configured_planner(
    const std::string& planner_id, int argc, char** argv, nlohmann::json& result) {
    result = {{"planner_id", planner_id}, {"cli_arguments", nlohmann::json::array()}};
    for (int i = 1; i < argc; ++i) result["cli_arguments"].push_back(argv[i]);
    if (planner_id == "state_lattice") {
        const auto config = parse_lattice_config(argc, argv);
        result.update(nlohmann::json{{"position_resolution_m", config.position_resolution_m},
            {"heading_bins", config.heading_bins}, {"heading_resolution_rad", 2 * parking_adas::kPi / config.heading_bins},
            {"primitive_length_m", config.primitive_length_m}, {"steering_fractions", config.steering_fractions},
            {"max_expanded_nodes", config.max_expanded_nodes}, {"time_limit_ms", config.time_limit_ms},
            {"reverse_cost_per_m", config.reverse_cost_per_m}, {"gear_change_cost", config.gear_change_cost},
            {"steering_cost_per_rad", config.steering_cost_per_rad}});
        return std::make_unique<parking_adas::StateLatticePlanner>(config);
    }
    const auto config = parse_planner_config(argc, argv, planner_id);
    if (planner_id == "hybrid_astar") {
        result["position_bin_m"] = config.position_bin;
        result["heading_bin_rad"] = config.heading_bin;
        result["max_expanded_nodes"] = config.max_expanded_nodes;
        result["time_limit_ms"] = config.time_limit_ms;
        return std::make_unique<parking_adas::HybridAStarPlanner>(config);
    }
    return parking_adas::make_path_planner(planner_id);
}

// App-layer enrichment keeps protocol serializers and shared domain types unchanged.
std::string configured_ready_response(
    const std::vector<parking_adas::Waypoint>& path,
    const parking_adas::PlanningDiagnostics& diagnostics,
    const nlohmann::json& configuration) {
    auto response = nlohmann::json::parse(ready_response(path, diagnostics));
    response["planning_diagnostics"]["planner_configuration"] = configuration;
    return response.dump();
}

}  // namespace

int run_tcp_client(int argc, char** argv) {
    const std::string host = arg_value(argc, argv, "--host", "127.0.0.1");
    const std::string port = arg_value(argc, argv, "--port", "8765");
    const std::string frame_size_arg = arg_value(
        argc,
        argv,
        "--max-frame-size",
        std::to_string(TcpClient::kDefaultMaxFrameSize)
    );
    std::size_t max_frame_size = 0;
    const auto frame_size_result = std::from_chars(
        frame_size_arg.data(),
        frame_size_arg.data() + frame_size_arg.size(),
        max_frame_size
    );
    if (frame_size_result.ec != std::errc{} ||
        frame_size_result.ptr != frame_size_arg.data() + frame_size_arg.size() ||
        max_frame_size == 0) {
        throw std::invalid_argument("--max-frame-size must be a positive integer");
    }
    const std::string planner_id = arg_value(argc, argv, "--path-planner", "hybrid_astar");
    const std::string tracker_id = arg_value(argc, argv, "--trajectory-tracker", "pure_pursuit");
    nlohmann::json configuration;
    auto planner = configured_planner(planner_id, argc, argv, configuration);

    parking_adas::ParkingAdasStack stack(
        std::move(planner),
        parking_adas::make_trajectory_tracker(tracker_id));
    TcpClient client(max_frame_size);
    client.connect_to(host, port);

    std::string line;
    while (client.read_line(line)) {
        try {
            const std::string type = message_type(line);
            if (type == "hello") {
                client.write_line(hello_response());
            } else if (type == "reset") {
                const auto path = stack.reset(parse_reset_request(line));
                client.write_line(configured_ready_response(
                    path, stack.planning_diagnostics(), configuration));
            } else if (type == "state") {
                client.write_line(command_response(
                    stack.command(parse_state_request(line)), stack.trajectory(),
                    stack.command_diagnostics()));
            } else if (type == "result") {
                client.write_line(ack_response());
            } else if (type == "shutdown") {
                client.write_line(ack_response());
                break;
            } else {
                client.write_line(error_response("unknown remote request type"));
            }
        } catch (const std::exception& exc) {
            client.write_line(error_response(exc.what()));
        }
    }
    return 0;
}

int run_connector_once() {
    using namespace parking_adas;
    using Clock = std::chrono::steady_clock;
    std::string line;
    if (!std::getline(std::cin, line)) throw std::invalid_argument("expected one reset JSON line");
    const auto request = parse_reset_request(line);
    const auto options = nlohmann::json::parse(line).at("connector_benchmark");
    const auto implementation = options.at("implementation").get<std::string>();
    const auto mode = options.at("validation").get<std::string>();
    if (implementation != "numerical" && implementation != "analytical") {
        throw std::invalid_argument("unknown connector implementation");
    }
    const auto solver = implementation == "numerical" ? ReedsSheppImplementation::Numerical
                                                      : ReedsSheppImplementation::Analytical;
    const int budget_ms = options.at("deadline_ms").get<int>();
    const int direction = options.at("initial_direction").get<int>();
    if (budget_ms <= 0 || direction < -1 || direction > 1 || (mode == "native" && direction == 0)) {
        throw std::invalid_argument("invalid connector budget or direction");
    }
    const PlanningContext context(request, options.at("clearance_m").get<double>());
    const Pose start{request.start_x, request.start_y, request.start_heading};
    std::vector<Waypoint> path;
    PlanningDiagnostics diagnostics;
    nlohmann::json detail;
    const auto started = Clock::now();
    const auto deadline = started + std::chrono::milliseconds(budget_ms);
    if (mode == "native") {
        diagnostics.solution_found = ReedsSheppConnector{}.connect(start, request.goal, direction,
            context, deadline, path, solver, &diagnostics.reeds_shepp_connector);
        diagnostics.time_limited = diagnostics.reeds_shepp_connector.numerical.deadline_rejections > 0 ||
            diagnostics.reeds_shepp_connector.analytical.deadline_rejections > 0;
        if (diagnostics.solution_found) {
            detail["path_length_m"] = diagnostics.reeds_shepp_connector.selected_path_length_m;
            int changes = 0;
            for (std::size_t i = 1; i < path.size(); ++i) changes += path[i-1].direction != path[i].direction;
            detail["gear_changes"] = changes;
            path.insert(path.begin(), {start.x, start.y, path.front().direction, start.yaw});
        }
    } else if (mode == "shared") {
        const double radius = request.vehicle.wheelbase / std::tan(request.vehicle.max_steering_angle);
        ReedsSheppComparisonOptions comparison;
        comparison.gear_change_penalty_m = options.at("gear_change_penalty_m").get<double>();
        comparison.max_footprint_motion_m = options.at("max_footprint_motion_m").get<double>();
        comparison.duplicate_length_tolerance_m = options.value("duplicate_length_tolerance_m", comparison.duplicate_length_tolerance_m);
        comparison.duplicate_zero_length_tolerance_m = options.value("duplicate_zero_length_tolerance_m", comparison.duplicate_zero_length_tolerance_m);
        // Fixed phase allocations give both implementations the same independent budgets.
        const auto generated = ReedsSheppConnector{}.generate_candidates(start, request.goal, radius,
            solver, started + std::chrono::milliseconds(budget_ms / 2));
        const auto selection_started = Clock::now();
        auto selected = ReedsSheppConnector{}.select_candidate(generated.candidates, start, direction,
            radius, context, comparison, std::min(deadline,
                selection_started + std::chrono::milliseconds(budget_ms - budget_ms / 2)));
        path = std::move(selected.waypoints);
        diagnostics.solution_found = !path.empty();
        diagnostics.time_limited = generated.deadline_expired || selected.deadline_expired;
        detail = {{"turning_radius_m", radius}, {"generated_candidates", selected.raw_candidates},
            {"unique_candidates", selected.unique_candidates}, {"unique_count_complete", selected.unique_count_complete},
            {"duplicate_candidates", selected.duplicate_candidates},
            {"duplicate_length_tolerance_m", comparison.duplicate_length_tolerance_m},
            {"duplicate_zero_length_tolerance_m", comparison.duplicate_zero_length_tolerance_m},
            {"generation_time_ms", generated.generation_time_ms}, {"ranking_time_ms", selected.ranking_time_ms},
            {"validation_time_ms", selected.validation_time_ms}, {"generation_deadline_expired", generated.deadline_expired},
            {"validation_deadline_expired", selected.deadline_expired}, {"invalid_input", generated.invalid_input},
            {"generation_budget_ms", budget_ms / 2}, {"selection_budget_ms", budget_ms - budget_ms / 2},
            {"unscorable_candidates", selected.unscorable_candidates}};
        if (solver == ReedsSheppImplementation::Numerical) {
            detail["solver"] = {{"attempts", generated.combinations_attempted}, {"converged", generated.solver_converged},
                {"failures", generated.solver_failures}, {"iterations", generated.solver_iterations}};
        }
        auto outcomes = nlohmann::json::object();
        for (auto outcome : selected.validation_outcomes) {
            auto& count = outcomes[to_string(outcome)];
            count = count.is_null() ? 1 : count.get<int>() + 1;
        }
        detail["validation_outcomes"] = std::move(outcomes);
        if (diagnostics.solution_found) {
            detail["path_length_m"] = selected.selected_score.geometric_length_m;
            detail["gear_changes"] = selected.selected_score.gear_changes;
            detail["ranking_cost"] = selected.selected_score.cost;
        }
    } else {
        throw std::invalid_argument("unknown connector validation mode");
    }
    diagnostics.planning_time_ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
    diagnostics.time_limited = diagnostics.time_limited || Clock::now() >= deadline;
    auto response = nlohmann::json::parse(ready_response(path, diagnostics));
    response["connector_benchmark"] = std::move(detail);
    std::cout << response.dump() << '\n';
    return 0;
}

int run_plan_once(int argc, char** argv) {
    const std::string planner_id = arg_value(argc, argv, "--path-planner", "hybrid_astar");
    nlohmann::json configuration;
    auto planner = configured_planner(planner_id, argc, argv, configuration);

    std::string request_json;
    if (!std::getline(std::cin, request_json)) {
        throw std::invalid_argument("planner-only mode expects one reset JSON line on stdin");
    }

    const parking_adas::PlanRequest request = parse_reset_request(request_json);
    const std::vector<parking_adas::Waypoint> path = planner->plan(request);
    std::cout << configured_ready_response(path, planner->diagnostics(), configuration) << '\n';
    return 0;
}

}  // namespace sim_bridge

int main(int argc, char** argv) {
    try {
    if (sim_bridge::has_arg(argc, argv, "--connect-once")) return sim_bridge::run_connector_once();
        if (sim_bridge::has_arg(argc, argv, "--plan-once")) {
            return sim_bridge::run_plan_once(argc, argv);
        }
        if (!sim_bridge::has_arg(argc, argv, "--tcp-client")) {
            std::cerr << "Choose --tcp-client or --plan-once mode.\n";
            return 2;
        }
        return sim_bridge::run_tcp_client(argc, argv);
    } catch (const std::exception& exc) {
        std::cerr << "ADAS stack failed: " << exc.what() << '\n';
        return 1;
    }
}
