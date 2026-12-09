#pragma once

#include <chrono>
#include <cstddef>
#include <string>
#include <vector>

#include "parking_adas/domain/types.hpp"

namespace parking_adas {

class PlanningContext;

enum class ReedsSheppSegmentType {
    Left,
    Straight,
    Right,
};

struct ReedsSheppSegment {
    ReedsSheppSegmentType type = ReedsSheppSegmentType::Straight;
    double signed_length = 0.0;
};

struct ReedsSheppPath {
    std::string family;
    std::vector<ReedsSheppSegment> segments;
    double geometric_length = 0.0;
};

// ReedsSheppImplementation is declared in parking_adas/domain/types.hpp so the
// planner diagnostics can name the connector implementation.

// Outcome of validating/sampling a single connector candidate.
enum class ReedsSheppRejectionReason {
    Accepted,
    InitialPoseCollision,
    InitialDirectionMismatch,
    PoseCollision,
    SweptCollision,
    GoalEvaluatorRejection,
    DeadlineExpired,
    InvalidCandidate,
};

const char* to_string(ReedsSheppRejectionReason reason);

// Shared continuous-arc collision checking and waypoint sampling, without a
// terminal goal test. Includes the start pose, and clears output on rejection.
ReedsSheppRejectionReason sample_swept_path(
    const ReedsSheppPath& candidate, const Pose& start, int initial_direction,
    double turning_radius, const PlanningContext& context, double max_footprint_motion_m,
    const std::chrono::steady_clock::time_point& deadline, std::vector<Waypoint>& result);

struct ReedsSheppGenerationResult {
    std::vector<ReedsSheppPath> candidates;
    int combinations_attempted = 0;
    int solver_converged = 0;
    int solver_failures = 0;
    int solver_iterations = 0;  // Includes each residual/convergence check.
    bool invalid_input = false;
    bool deadline_expired = false;
    double generation_time_ms = 0.0;
};

struct ReedsSheppComparisonOptions {
    // Zero ranks by geometric length alone; positive adds metres per cusp.
    double gear_change_penalty_m = 0.0;
    double endpoint_position_tolerance_m = 0.015;
    double endpoint_heading_tolerance_rad = 0.01;
    double max_footprint_motion_m = 0.025;
    double duplicate_length_tolerance_m = 0.001;
    double duplicate_zero_length_tolerance_m = 1e-10;
};

struct ReedsSheppCandidateScore {
    double geometric_length_m;
    int gear_changes;
    double cost;
};

struct ReedsSheppComparisonResult {
    std::vector<Waypoint> waypoints;
    std::size_t selected_index = 0;  // Only meaningful when waypoints is nonempty.
    ReedsSheppCandidateScore selected_score{};
    std::vector<ReedsSheppRejectionReason> validation_outcomes;  // Ranked order.
    std::size_t raw_candidates = 0;
    std::size_t unique_candidates = 0;  // Scorable representatives, before validation.
    std::size_t duplicate_candidates = 0;
    std::size_t unscorable_candidates = 0;
    bool unique_count_complete = false;
    bool deadline_expired = false;
    double ranking_time_ms = 0.0;
    double validation_time_ms = 0.0;  // Includes waypoint sampling.
};

// Adds one connector call's diagnostics into an aggregate (used by planners
// that issue several connect() calls). Counters and planning time are summed;
// the selected-path fields follow the most recent accepted call.
void accumulate_connector_diagnostics(
    ReedsSheppConnectorDiagnostics& total,
    const ReedsSheppConnectorDiagnostics& call);

class ReedsSheppConnector {
public:
    // Enumerates all feasible canonical analytical paths in metres. This stage
    // is purely geometric and does not consult obstacles.
    std::vector<ReedsSheppPath> analytical_candidates(
        const Pose& start,
        const Pose& goal,
        double turning_radius) const;

    // No collision, direction, or ranking-policy filtering. Numerical results
    // retain one candidate per converged seed, including duplicates.
    ReedsSheppGenerationResult generate_candidates(
        const Pose& start, const Pose& goal, double turning_radius,
        ReedsSheppImplementation implementation,
        const std::chrono::steady_clock::time_point& deadline) const;

    // Invalid candidate geometry or penalty throws std::invalid_argument.
    static ReedsSheppCandidateScore score_candidate(
        const ReedsSheppPath& candidate, double gear_change_penalty_m);

    // Pass the same turning radius used for generation (metres). It must
    // respect the context's steering limit. Direction 0 means unconstrained.
    ReedsSheppRejectionReason validate_candidate(
        const ReedsSheppPath& candidate, const Pose& start, int initial_direction,
        double turning_radius, const PlanningContext& context,
        const ReedsSheppComparisonOptions& options,
        const std::chrono::steady_clock::time_point& deadline,
        std::vector<Waypoint>& result) const;

    // Keep the first representative per geometry, then rank by common cost.
    // The input pool and selected index stay raw.
    ReedsSheppComparisonResult select_candidate(
        const std::vector<ReedsSheppPath>& candidates, const Pose& start,
        int initial_direction, double turning_radius, const PlanningContext& context,
        const ReedsSheppComparisonOptions& options,
        const std::chrono::steady_clock::time_point& deadline) const;

    // `diagnostics`, when non-null, is fully reset at the start of the call and
    // describes only this call (also on failure).
    bool connect(
        const Pose& start,
        const Pose& goal,
        int initial_direction,
        const PlanningContext& context,
        const std::chrono::steady_clock::time_point& deadline,
        std::vector<Waypoint>& result,
        ReedsSheppConnectorDiagnostics* diagnostics = nullptr) const;

    bool connect(
        const Pose& start,
        const Pose& goal,
        int initial_direction,
        const PlanningContext& context,
        const std::chrono::steady_clock::time_point& deadline,
        std::vector<Waypoint>& result,
        ReedsSheppImplementation implementation,
        ReedsSheppConnectorDiagnostics* diagnostics = nullptr) const;

private:
    bool connect_numerical(
        const Pose& start,
        const Pose& goal,
        int initial_direction,
        const PlanningContext& context,
        const std::chrono::steady_clock::time_point& deadline,
        std::vector<Waypoint>& result,
        ReedsSheppConnectorDiagnostics& diagnostics) const;
};

}  // namespace parking_adas
