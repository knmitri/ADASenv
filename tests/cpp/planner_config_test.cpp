#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "parking_adas/hybrid_astar/hybrid_a_star.hpp"
#include "sim_bridge/cli.hpp"

namespace {

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

template <typename Function>
void rejects(Function function) {
    try {
        function();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("expected invalid_argument");
}

parking_adas::HybridAStarConfig parse(
    std::vector<std::string> arguments, const std::string& planner = "hybrid_astar") {
    arguments.insert(arguments.begin(), "planner_config_test");
    std::vector<char*> argv;
    for (auto& argument : arguments) argv.push_back(argument.data());
    return sim_bridge::parse_planner_config(static_cast<int>(argv.size()), argv.data(), planner);
}

void test_defaults_and_overrides() {
    const parking_adas::HybridAStarPlanner defaults;
    const auto& config = defaults.config();
    require(config.position_bin == 0.35 && config.heading_bin == 0.26 &&
            config.max_expanded_nodes == 15000 && config.time_limit_ms == 3000,
            "legacy defaults changed");
    const auto parsed_defaults = parse({});
    require(parsed_defaults.position_bin == config.position_bin &&
            parsed_defaults.heading_bin == config.heading_bin &&
            parsed_defaults.max_expanded_nodes == config.max_expanded_nodes &&
            parsed_defaults.time_limit_ms == config.time_limit_ms, "CLI defaults differ");
    auto custom = parse({"--planner-position-bin", "0.2", "--planner-heading-bin", "1e-1",
                         "--planner-max-expanded-nodes", "42", "--planner-time-limit-ms", "75"});
    const parking_adas::HybridAStarPlanner planner(custom);
    custom.position_bin = 1.0;
    require(planner.config().position_bin == 0.2 && planner.config().heading_bin == 0.1 &&
            planner.config().max_expanded_nodes == 42 && planner.config().time_limit_ms == 75,
            "configuration not copied/applied");
    parse({}, "reeds_shepp_local");
}

void test_constructor_rejection() {
    for (double value : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                         -std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
        parking_adas::HybridAStarConfig config;
        config.position_bin = value;
        rejects([&] { parking_adas::HybridAStarPlanner planner(config); });
        config = {};
        config.heading_bin = value;
        rejects([&] { parking_adas::HybridAStarPlanner planner(config); });
    }
    for (int value : {0, -1}) {
        parking_adas::HybridAStarConfig config;
        config.max_expanded_nodes = value;
        rejects([&] { parking_adas::HybridAStarPlanner planner(config); });
        config = {};
        config.time_limit_ms = value;
        rejects([&] { parking_adas::HybridAStarPlanner planner(config); });
    }
}

void test_cli_rejection() {
    const std::vector<std::string> options = {
        "--planner-position-bin", "--planner-heading-bin",
        "--planner-max-expanded-nodes", "--planner-time-limit-ms"};
    for (const auto& option : options) {
        for (const std::string value : {"", "0", "-1", "nan", "inf", "1x", " 1", "1 "}) {
            rejects([&] { parse({option, value}); });
        }
        rejects([&] { parse({option}); });
        rejects([&] { parse({option, "--plan-once"}); });
        rejects([&] { parse({option, "1", option, "2"}); });
        rejects([&] { parse({option, "1"}, "reeds_shepp_local"); });
    }
    for (const std::string option : {"--planner-max-expanded-nodes", "--planner-time-limit-ms"}) {
        for (const std::string value : {"1.5", "1.0", "1e3", "+1", "2147483648"}) {
            rejects([&] { parse({option, value}); });
        }
    }
    rejects([] { parse({"--planner-position-bin", "1e9999"}); });
    rejects([] { parse({"--planner-heading-bin", "1e-9999"}); });
    rejects([] { parse({"--planner-unknown", "1"}); });
    rejects([] { parse({"--planner-position-bin=0.2"}); });
}

}  // namespace

int main() {
    try {
        test_defaults_and_overrides();
        test_constructor_rejection();
        test_cli_rejection();
        std::cout << "planner_config_test passed\n";
        return 0;
    } catch (const std::exception& exception) {
        std::cerr << exception.what() << '\n';
        return 1;
    }
}