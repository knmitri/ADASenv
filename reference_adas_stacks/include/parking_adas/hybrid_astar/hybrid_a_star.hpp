#pragma once

#include <vector>

#include "parking_adas/planning/path_planner.hpp"

namespace parking_adas {

struct HybridAStarConfig {
    double position_bin = 0.35;  // metres
    double heading_bin = 0.26;   // radians
    int max_expanded_nodes = 15000;
    int time_limit_ms = 3000;

    // Throws std::invalid_argument for non-finite/non-positive settings.
    void validate() const;
};

class HybridAStarPlanner final : public PathPlanner {
public:
    HybridAStarPlanner();
    explicit HybridAStarPlanner(HybridAStarConfig config);
    const HybridAStarConfig& config() const { return config_; }
    std::vector<Waypoint> plan(const PlanRequest& request) override;
    const PlanningDiagnostics& diagnostics() const override { return diagnostics_; }
    const char* name() const override { return "hybrid_astar"; }

private:
    HybridAStarConfig config_;
    PlanningDiagnostics diagnostics_;
};

}  // namespace parking_adas
