#pragma once

#include "parking_adas/planning/path_planner.hpp"

namespace parking_adas {

struct StateLatticeConfig {
    double position_resolution_m = 0.35;
    int heading_bins = 24;
    double primitive_length_m = 1.5;
    std::vector<double> steering_fractions{-1.0, -0.5, 0.0, 0.5, 1.0};
    int max_expanded_nodes = 15000;
    int time_limit_ms = 3000;
    double reverse_cost_per_m = 0.0;
    double gear_change_cost = 4.0;
    double steering_cost_per_rad = 0.08;

    void validate() const;
};

class StateLatticePlanner final : public PathPlanner {
public:
    explicit StateLatticePlanner(StateLatticeConfig config = {});
    std::vector<Waypoint> plan(const PlanRequest& request) override;
    const PlanningDiagnostics& diagnostics() const override { return diagnostics_; }
    const char* name() const override { return "state_lattice"; }

private:
    StateLatticeConfig config_;
    PlanningDiagnostics diagnostics_;
};

}  // namespace parking_adas