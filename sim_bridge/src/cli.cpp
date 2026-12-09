#include "sim_bridge/cli.hpp"

#include <charconv>
#include <cmath>
#include <locale>
#include <set>
#include <sstream>
#include <stdexcept>
#include <system_error>

namespace sim_bridge {

namespace {

double finite_number(const std::string& text, const std::string& option) {
    std::istringstream input(text);
    input.imbue(std::locale::classic());
    double value = 0.0;
    input >> std::noskipws >> value;
    if (!input || input.peek() != std::char_traits<char>::eof() ||
        !std::isfinite(value)) {
        throw std::invalid_argument(option + " must be a finite number");
    }
    return value;
}

double positive_number(const std::string& text, const std::string& option) {
    const double value = finite_number(text, option);
    if (value <= 0.0) throw std::invalid_argument(option + " must be a finite positive number");
    return value;
}

int positive_integer(const std::string& text, const std::string& option) {
    int value = 0;
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
    if (result.ec != std::errc{} || result.ptr != text.data() + text.size() || value <= 0) {
        throw std::invalid_argument(option + " must be a positive integer in int range");
    }
    return value;
}

}  // namespace

parking_adas::HybridAStarConfig parse_planner_config(
    int argc, char** argv, const std::string& planner_id) {
    parking_adas::HybridAStarConfig config;
    std::set<std::string> seen;
    for (int i = 1; i < argc; ++i) {
        const std::string option = argv[i];
        if (option.compare(0, 10, "--planner-") != 0) continue;
        if (option != "--planner-position-bin" && option != "--planner-heading-bin" &&
            option != "--planner-max-expanded-nodes" && option != "--planner-time-limit-ms") {
            throw std::invalid_argument("unsupported planner option: " + option);
        }
        if (planner_id != "hybrid_astar") {
            throw std::invalid_argument(option + " is only supported by hybrid_astar");
        }
        if (!seen.insert(option).second) {
            throw std::invalid_argument("duplicate planner option: " + option);
        }
        if (i + 1 >= argc || std::string(argv[i + 1]).compare(0, 2, "--") == 0) {
            throw std::invalid_argument(option + " requires a value");
        }
        const std::string value = argv[++i];
        if (option == "--planner-position-bin") config.position_bin = positive_number(value, option);
        else if (option == "--planner-heading-bin") config.heading_bin = positive_number(value, option);
        else if (option == "--planner-max-expanded-nodes") {
            config.max_expanded_nodes = positive_integer(value, option);
        } else config.time_limit_ms = positive_integer(value, option);
    }
    config.validate();
    return config;
}

std::string arg_value(int argc, char** argv, const std::string& name, const std::string& fallback) {
    for (int i = 1; i + 1 < argc; ++i) {
        if (name == argv[i]) {
            return argv[i + 1];
        }
    }
    return fallback;
}

parking_adas::StateLatticeConfig parse_lattice_config(int argc, char** argv) {
    parking_adas::StateLatticeConfig config;
    std::set<std::string> seen;
    for (int i = 1; i < argc; ++i) {
        const std::string option = argv[i];
        if (option.compare(0, 10, "--planner-") != 0) continue;
        if (!seen.insert(option).second) throw std::invalid_argument("duplicate planner option: " + option);
        if (i + 1 >= argc || std::string(argv[i + 1]).compare(0, 2, "--") == 0) {
            throw std::invalid_argument(option + " requires a value");
        }
        const std::string value = argv[++i];
        if (option == "--planner-position-resolution-m") config.position_resolution_m = positive_number(value, option);
        else if (option == "--planner-heading-bins") config.heading_bins = positive_integer(value, option);
        else if (option == "--planner-primitive-length-m") config.primitive_length_m = positive_number(value, option);
        else if (option == "--planner-max-expanded-nodes") config.max_expanded_nodes = positive_integer(value, option);
        else if (option == "--planner-time-limit-ms") config.time_limit_ms = positive_integer(value, option);
        else if (option == "--planner-reverse-cost-per-m") config.reverse_cost_per_m = finite_number(value, option);
        else if (option == "--planner-gear-change-cost") config.gear_change_cost = finite_number(value, option);
        else if (option == "--planner-steering-cost-per-rad") config.steering_cost_per_rad = finite_number(value, option);
        else if (option == "--planner-steering-fractions") {
            config.steering_fractions.clear();
            std::size_t start = 0;
            while (true) {
                const auto comma = value.find(',', start);
                config.steering_fractions.push_back(finite_number(value.substr(start, comma - start), option));
                if (comma == std::string::npos) break;
                start = comma + 1;
            }
        } else throw std::invalid_argument("unsupported State Lattice planner option: " + option);
    }
    config.validate();
    return config;
}

bool has_arg(int argc, char** argv, const std::string& name) {
    for (int i = 1; i < argc; ++i) {
        if (name == argv[i]) {
            return true;
        }
    }
    return false;
}

}  // namespace sim_bridge
