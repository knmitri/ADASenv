#include "parking_adas/planning/reeds_shepp_connector.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "parking_adas/common/math.hpp"
#include "parking_adas/planning/planning_context.hpp"

namespace {
using namespace parking_adas;
using Clock = std::chrono::steady_clock;
using Type = ReedsSheppSegmentType;
using Reason = ReedsSheppRejectionReason;
constexpr double kRadius = 4.0;
const auto kNoDeadline = Clock::time_point::max();

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

PlanRequest request_for(Pose goal) {
    PlanRequest request;
    request.goal = goal;
    request.world_min_x = request.world_min_y = -100.0;
    request.world_max_x = request.world_max_y = 100.0;
    const auto x = goal.x;
    const auto y = goal.y;
    request.goal_slot_footprint = {{x-6, y-6}, {x+6, y-6}, {x+6, y+6}, {x-6, y+6}};
    return request;
}

// Independent segment integration for endpoint checks across every candidate.
Pose endpoint(const ReedsSheppPath& candidate) {
    Pose pose{};
    for (const auto& segment : candidate.segments) {
        const double s = segment.signed_length;
        if (segment.type == Type::Straight) {
            pose.x += s * std::cos(pose.yaw);
            pose.y += s * std::sin(pose.yaw);
        } else {
            const double k = (segment.type == Type::Left ? 1.0 : -1.0) / kRadius;
            const double next_yaw = pose.yaw + k * s;
            pose.x += (std::sin(next_yaw) - std::sin(pose.yaw)) / k;
            pose.y += (std::cos(pose.yaw) - std::cos(next_yaw)) / k;
            pose.yaw = next_yaw;
        }
    }
    return pose;
}

void test_generation() {
    const ReedsSheppConnector connector;
    const Pose goal{3.0, 0.0, 0.0};
    const PlanningContext context(request_for(goal));
    for (auto implementation : {ReedsSheppImplementation::Numerical, ReedsSheppImplementation::Analytical}) {
        const auto generated = connector.generate_candidates({}, goal, kRadius, implementation, kNoDeadline);
        require(!generated.invalid_input && !generated.deadline_expired && !generated.candidates.empty(),
                "generator did not produce candidates");
        const bool numerical = implementation == ReedsSheppImplementation::Numerical;
        for (const auto& candidate : generated.candidates) {
            const auto pose = endpoint(candidate);
            require(std::hypot(pose.x - goal.x, pose.y - goal.y) < (numerical ? 0.015 : 1e-8),
                    "position convergence failed");
            require(std::abs(normalize_angle(pose.yaw - goal.yaw)) < (numerical ? 0.01 : 1e-8),
                    "heading convergence failed");
            double length = 0.0;
            for (const auto& segment : candidate.segments) length += std::abs(segment.signed_length);
            require(std::abs(length - candidate.geometric_length) < 1e-10, "incorrect geometric length");
        }
        if (numerical) {
            require(generated.solver_failures > 0 && generated.solver_converged > 0 &&
                    generated.combinations_attempted == generated.solver_failures + generated.solver_converged &&
                    static_cast<std::size_t>(generated.solver_converged) == generated.candidates.size() &&
                    generated.solver_iterations >= generated.combinations_attempted,
                    "inconsistent numerical solver counters");
            require(std::any_of(generated.candidates.begin(), generated.candidates.end(), [](const auto& path) {
                const auto first = std::find_if(path.segments.begin(), path.segments.end(), [](const auto& s) {
                    return std::abs(s.signed_length) > 1e-10;
                });
                return first != path.segments.end() && first->signed_length < 0.0;
            }), "numerical generation prematurely removed reverse candidates");
        } else {
            require(generated.combinations_attempted == 0 && generated.solver_iterations == 0,
                    "analytical generation unexpectedly reported numerical work");
        }
        const auto selected = connector.select_candidate(generated.candidates, {}, 1, kRadius,
            context, {}, kNoDeadline);
        require(!selected.waypoints.empty(), "generator output did not pass the common pipeline");
        require(selected.unique_count_complete && selected.raw_candidates == generated.candidates.size() &&
            selected.unique_candidates <= selected.raw_candidates &&
            selected.validation_outcomes.size() <= selected.unique_candidates,
            "inconsistent candidate counts for generated paths");
        require(selected.waypoints.front().x == 0.0 && selected.waypoints.back().target_speed == 0.0,
                "missing start pose or terminal stop");
        for (const auto& waypoint : selected.waypoints) {
            require(std::abs(waypoint.curvature) <= 1.0 / kRadius, "curvature limit exceeded");
        }
        require(connector.generate_candidates({}, goal, kRadius, implementation,
            Clock::time_point::min()).deadline_expired, "expired generation deadline ignored");
        require(connector.generate_candidates({}, goal, 0.0, implementation, kNoDeadline).invalid_input,
                "invalid radius accepted");
    }
}

void test_validation_and_ranking() {
    const ReedsSheppConnector connector;
    const PlanningContext context(request_for({3.0, 0.0, 0.0}));
    const ReedsSheppPath cusp{"cusp", {{Type::Left, -0.0}, {Type::Straight, 4.0},
        {Type::Right, 0.0}, {Type::Straight, -1.0}}, 5.0};
    const ReedsSheppPath loop{"loop", {{Type::Left, 2.0 * kPi * kRadius}, {Type::Straight, 3.0}},
        2.0 * kPi * kRadius + 3.0};
    ReedsSheppComparisonOptions options;
    auto selection = connector.select_candidate({loop, cusp}, {}, 1, kRadius, context, options, kNoDeadline);
    require(selection.selected_index == 1 && selection.selected_score.geometric_length_m == 5.0 &&
            selection.selected_score.gear_changes == 1 && selection.selected_score.cost == 5.0,
            "geometric ranking or cusp count incorrect");
    int stops = 0;
    for (std::size_t i = 0; i + 1 < selection.waypoints.size(); ++i) {
        const auto& point = selection.waypoints[i];
        if (!point.gear_change) continue;
        ++stops;
        require(point.x == 4.0 && point.target_speed == 0.0 && point.direction == 1 &&
                selection.waypoints[i+1].direction == -1, "cusp not marked at the exact stop");
    }
    require(stops == 1, "incorrect number of gear stops");
    options.gear_change_penalty_m = 30.0;
    selection = connector.select_candidate({cusp, loop}, {}, 1, kRadius, context, options, kNoDeadline);
    require(selection.selected_index == 1 && selection.selected_score.gear_changes == 0 &&
            selection.selected_score.geometric_length_m > 5.0 && !selection.waypoints.empty(),
            "higher gear penalty did not select longer lower-cost path");

    std::vector<Waypoint> path(1);
    const auto validate = [&](const auto& candidate, int direction, const PlanningContext& scene,
                              double radius = kRadius) {
        return connector.validate_candidate(candidate, {}, direction, radius, scene, options, kNoDeadline, path);
    };
    require(validate(cusp, -1, context) == Reason::InitialDirectionMismatch && path.empty(),
            "wrong first direction accepted or stale output retained");
    require(validate(cusp, 0, context) == Reason::Accepted, "unconstrained direction rejected");
    require(validate(cusp, 1, context, 1.0) == Reason::InvalidCandidate, "infeasible steering radius accepted");
    require(validate(cusp, 1, PlanningContext(request_for({3.1, 0.0, 0.0}))) == Reason::GoalEvaluatorRejection,
            "endpoint tolerance not enforced independently of slot containment");
    const ReedsSheppPath malformed{"bad", {{Type::Straight, std::numeric_limits<double>::quiet_NaN()}}, 0.0};
    require(validate(malformed, 1, context) == Reason::InvalidCandidate, "nonfinite segment accepted");
    const ReedsSheppPath wrong_endpoint{"short", {{Type::Straight, 1.0}}, 1.0};
    selection = connector.select_candidate({wrong_endpoint, malformed, loop}, {}, 1, kRadius,
        context, options, kNoDeadline);
    require(selection.unscorable_candidates == 1 && selection.selected_index == 2 &&
            selection.validation_outcomes == std::vector<Reason>{Reason::GoalEvaluatorRejection, Reason::Accepted},
            "ranking failed to skip malformed and rejected candidates");
    require(connector.select_candidate({cusp}, {}, 1, kRadius, context, options,
        Clock::time_point::min()).deadline_expired, "expired selection deadline ignored");

    auto request = request_for({12.0, 0.0, 0.0});
    request.static_obstacles.push_back({6.0, 0.0, 0.0, 0.01, 0.01, {}});
    const PlanningContext blocked(request);
    require(!blocked.collision_checker().is_collision({}) &&
            !blocked.collision_checker().is_collision(request.goal), "thin obstacle test endpoints not clear");
    const ReedsSheppPath straight{"straight", {{Type::Straight, 12.0}}, 12.0};
    options.max_footprint_motion_m = 20.0;
    require(validate(straight, 1, blocked) == Reason::SweptCollision && path.empty(),
            "swept validator missed thin obstacle between clear endpoints");

    options.max_footprint_motion_m = 0.025;
    request.static_obstacles = {{0.0, 1.1, 0.0, 0.1, 0.1, {}}};
    require(validate(straight, 1, PlanningContext(request, 0.0)) == Reason::Accepted &&
            validate(straight, 1, PlanningContext(request, 0.25)) == Reason::InitialPoseCollision,
            "shared validator did not honor scene clearance at start");
}

void test_duplicate_geometry() {
    const ReedsSheppConnector connector;
    const PlanningContext context(request_for({3.0, 0.0, 0.0}));
    const std::vector<ReedsSheppPath> raw{
    {"seed 1", {{Type::Straight, 3.0005}}, 3.0005},
    {"seed 2", {{Type::Straight, 3.0}}, 3.0},
    {"seed 3", {{Type::Left, 0.0}, {Type::Straight, 3.0}}, 3.0},
    {"seed 4", {{Type::Straight, 1.0}, {Type::Right, -0.0}, {Type::Straight, 2.0}}, 3.0},
    {"seed 5", {{Type::Straight, 3.0002}}, 3.0002},
    {"seed 6", {{Type::Straight, 3.0009}}, 3.0009},
    {"beyond tolerance", {{Type::Straight, 3.0018}}, 3.0018},
    {"different turn", {{Type::Left, 3.0}}, 3.0},
    {"short forward", {{Type::Straight, 0.0002}}, 0.0002},
    {"short reverse", {{Type::Straight, -0.0002}}, 0.0002},
    };
    auto selection = connector.select_candidate(raw, {}, 0, kRadius, context, {}, kNoDeadline);
    require(selection.unique_count_complete && selection.raw_candidates == 10 &&
            selection.unique_candidates == 5 && selection.duplicate_candidates == 5 && selection.selected_index == 0,
            "duplicate grouping lost a distinct motion or did not retain the first raw index");
        ReedsSheppComparisonOptions exact;
        exact.duplicate_length_tolerance_m = 0.0;
        selection = connector.select_candidate(raw, {}, 0, kRadius, context, exact, kNoDeadline);
        require(selection.unique_candidates == 8 && selection.duplicate_candidates == 2,
            "configured length tolerance was not applied");

    auto request = request_for({3.0, 0.0, 0.0});
    request.static_obstacles.push_back({0.0, 0.0, 0.0, 0.1, 0.1, {}});
    const PlanningContext blocked(request);
    selection = connector.select_candidate(raw, {}, 0, kRadius, blocked, {}, kNoDeadline);
    require(selection.waypoints.empty() && selection.validation_outcomes ==
        std::vector<Reason>(5, Reason::InitialPoseCollision), "duplicate paths reached the validator");

    selection = connector.select_candidate(raw, {}, 0, kRadius, context, {}, Clock::time_point::min());
    require(selection.raw_candidates == 10 && !selection.unique_count_complete && selection.deadline_expired,
        "deadline incorrectly reported a complete distinct count");
}
}  // namespace

int main() {
    try {
        test_generation();
        test_validation_and_ranking();
        test_duplicate_geometry();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}