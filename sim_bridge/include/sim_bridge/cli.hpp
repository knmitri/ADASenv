#pragma once

#include <string>

#include "parking_adas/hybrid_astar/hybrid_a_star.hpp"
#include "parking_adas/state_lattice/state_lattice.hpp"

namespace sim_bridge {

std::string arg_value(int argc, char** argv, const std::string& name, const std::string& fallback);
bool has_arg(int argc, char** argv, const std::string& name);
// Parses --planner-* name/value pairs; rejects duplicates, unknown tuning flags,
// missing/malformed values, and any tuning for a non-Hybrid-A* planner.
parking_adas::HybridAStarConfig parse_planner_config(
	int argc, char** argv, const std::string& planner_id);
parking_adas::StateLatticeConfig parse_lattice_config(int argc, char** argv);

}  // namespace sim_bridge
