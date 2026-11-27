#include <charconv>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include <nlohmann/json.hpp>

#include "parking_adas/planning/path_planner.hpp"
#include "parking_adas/stack/parking_adas_stack.hpp"
#include "sim_bridge/cli.hpp"
#include "sim_bridge/protocol/simulator_protocol.hpp"
#include "sim_bridge/transport/tcp_client.hpp"

namespace sim_bridge {

namespace {

std::unique_ptr<parking_adas::PathPlanner> configured_planner(
    const std::string& planner_id, const parking_adas::HybridAStarConfig& config) {
    if (planner_id == "hybrid_astar") {
        return std::make_unique<parking_adas::HybridAStarPlanner>(config);
    }
    return parking_adas::make_path_planner(planner_id);
}

nlohmann::json planner_configuration(
    const std::string& planner_id, const parking_adas::HybridAStarConfig& config,
    int argc, char** argv) {
    nlohmann::json result = {{"planner_id", planner_id},
                             {"cli_arguments", nlohmann::json::array()}};
    for (int i = 1; i < argc; ++i) result["cli_arguments"].push_back(argv[i]);
    if (planner_id == "hybrid_astar") {
        result["position_bin_m"] = config.position_bin;
        result["heading_bin_rad"] = config.heading_bin;
        result["max_expanded_nodes"] = config.max_expanded_nodes;
        result["time_limit_ms"] = config.time_limit_ms;
    }
    return result;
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
    const auto config = parse_planner_config(argc, argv, planner_id);
    const auto configuration = planner_configuration(planner_id, config, argc, argv);

    parking_adas::ParkingAdasStack stack(
        configured_planner(planner_id, config),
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

int run_plan_once(int argc, char** argv) {
    const std::string planner_id = arg_value(argc, argv, "--path-planner", "hybrid_astar");
    const auto config = parse_planner_config(argc, argv, planner_id);
    const auto configuration = planner_configuration(planner_id, config, argc, argv);
    std::unique_ptr<parking_adas::PathPlanner> planner = configured_planner(planner_id, config);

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
