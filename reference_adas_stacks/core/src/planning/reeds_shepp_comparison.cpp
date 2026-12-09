#include "parking_adas/planning/reeds_shepp_connector.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "parking_adas/common/math.hpp"
#include "parking_adas/planning/planning_context.hpp"

namespace parking_adas {
namespace {

constexpr double kZeroLengthM = 1e-10;
constexpr double kHalfPi = 1.5707963267948966;
constexpr std::size_t kMaxSamples = 1000000;
using Clock = std::chrono::steady_clock;
using Reason = ReedsSheppRejectionReason;

bool finite_pose(const Pose& pose) {
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

bool nonnegative(double value) { return std::isfinite(value) && value >= 0.0; }
bool positive(double value) { return std::isfinite(value) && value > 0.0; }

double turn_sign(ReedsSheppSegmentType type) {
    switch (type) {
        case ReedsSheppSegmentType::Left: return 1.0;
        case ReedsSheppSegmentType::Straight: return 0.0;
        case ReedsSheppSegmentType::Right: return -1.0;
    }
    throw std::invalid_argument("invalid Reeds-Shepp segment type");
}

int direction_of(double signed_length) {
    if (std::abs(signed_length) <= kZeroLengthM) return 0;
    return signed_length < 0.0 ? -1 : 1;
}

// Match geometry, not solver family labels or the way identical arcs were split.
std::vector<ReedsSheppSegment> canonical_segments(const ReedsSheppPath& candidate, double zero_tolerance) {
    std::vector<ReedsSheppSegment> segments;
    for (const auto& segment : candidate.segments) {
        turn_sign(segment.type);
        if (!std::isfinite(segment.signed_length)) throw std::invalid_argument("invalid segment length");
        const int direction = direction_of(segment.signed_length);
        if (direction == 0 || std::abs(segment.signed_length) <= zero_tolerance) continue;
        if (!segments.empty() && segments.back().type == segment.type &&
            direction_of(segments.back().signed_length) == direction) {
            segments.back().signed_length += segment.signed_length;
        } else {
            segments.push_back(segment);
        }
    }
    return segments;
}

bool same_geometry(const std::vector<ReedsSheppSegment>& a, const std::vector<ReedsSheppSegment>& b,
                   double length_tolerance) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end(), [length_tolerance](const auto& lhs, const auto& rhs) {
        return lhs.type == rhs.type && direction_of(lhs.signed_length) == direction_of(rhs.signed_length) &&
            std::abs(lhs.signed_length - rhs.signed_length) <= length_tolerance;
    });
}

void validate_options(const ReedsSheppComparisonOptions& options) {
    if (!nonnegative(options.gear_change_penalty_m) ||
        !nonnegative(options.endpoint_position_tolerance_m) ||
        !nonnegative(options.endpoint_heading_tolerance_rad) ||
        !positive(options.max_footprint_motion_m) || !nonnegative(options.duplicate_length_tolerance_m) ||
        !nonnegative(options.duplicate_zero_length_tolerance_m)) {
        throw std::invalid_argument("invalid Reeds-Shepp comparison options");
    }
}

Pose advance(Pose start, double curvature, double distance) {
    const double half_turn = curvature * distance * 0.5;
    const double chord = half_turn == 0.0 ? distance : distance * std::sin(half_turn) / half_turn;
    return {start.x + chord * std::cos(start.yaw + half_turn),
            start.y + chord * std::sin(start.yaw + half_turn),
            normalize_angle(start.yaw + 2.0 * half_turn)};
}

// Sample exact constant-curvature arcs. Supply motion bounds to the visitor
// rather than assuming linear motion between sampled waypoints.
template <typename Visitor>
Reason sample_path(const ReedsSheppPath& candidate, Pose pose, double radius,
                   double footprint_radius, double resolution,
                   const Clock::time_point& deadline, Visitor visit) {
    std::size_t samples_left = kMaxSamples;
    for (const auto& segment : candidate.segments) {
        const int direction = direction_of(segment.signed_length);
        if (direction == 0) continue;
        const double curvature = turn_sign(segment.type) / radius;
        const double motion = std::abs(segment.signed_length) *
            (1.0 + footprint_radius * std::abs(curvature));
        const double count = std::max(1.0, std::ceil(motion / resolution));
        if (!std::isfinite(count) || count > static_cast<double>(samples_left)) {
            return Reason::InvalidCandidate;
        }
        const auto steps = static_cast<std::size_t>(count);
        samples_left -= steps;
        const double step = segment.signed_length / count;
        const Pose origin = pose;
        for (std::size_t i = 1; i <= steps; ++i) {
            if (Clock::now() >= deadline) return Reason::DeadlineExpired;
            const Pose next = advance(origin, curvature, i == steps ? segment.signed_length : step * i);
            const auto outcome = visit(pose, next, direction, curvature, std::abs(step));
            if (outcome != Reason::Accepted) return outcome;
            pose = next;
        }
    }
    return Reason::Accepted;
}

}  // namespace

ReedsSheppCandidateScore ReedsSheppConnector::score_candidate(
    const ReedsSheppPath& candidate, double gear_change_penalty_m) {
    if (!nonnegative(gear_change_penalty_m)) throw std::invalid_argument("invalid gear penalty");
    ReedsSheppCandidateScore score{};
    int previous_direction = 0;
    for (const auto& segment : candidate.segments) {
        if (!std::isfinite(segment.signed_length)) throw std::invalid_argument("invalid segment length");
        turn_sign(segment.type);
        const int direction = direction_of(segment.signed_length);
        if (direction == 0) continue;
        score.geometric_length_m += std::abs(segment.signed_length);
        if (previous_direction != 0 && previous_direction != direction) ++score.gear_changes;
        previous_direction = direction;
    }
    score.cost = score.geometric_length_m + gear_change_penalty_m * score.gear_changes;
    if (!std::isfinite(score.cost)) throw std::invalid_argument("non-finite candidate cost");
    return score;
}

ReedsSheppRejectionReason sample_swept_path(
    const ReedsSheppPath& candidate, const Pose& start, int initial_direction,
    double turning_radius, const PlanningContext& context,
    double max_footprint_motion_m, const Clock::time_point& deadline,
    std::vector<Waypoint>& result) {
    result.clear();
    if (Clock::now() >= deadline) return Reason::DeadlineExpired;
    const auto& request = context.request();
    const auto& vehicle = request.vehicle;
    if (!finite_pose(start) || !positive(max_footprint_motion_m) ||
        !positive(turning_radius) || !positive(vehicle.wheelbase) ||
        !nonnegative(vehicle.max_steering_angle) || vehicle.max_steering_angle >= kHalfPi ||
        !std::isfinite(1.0 / turning_radius) ||
        std::atan(vehicle.wheelbase / turning_radius) > vehicle.max_steering_angle + 1e-12 ||
        initial_direction < -1 || initial_direction > 1) return Reason::InvalidCandidate;
    try {
        ReedsSheppConnector::score_candidate(candidate, 0.0);
    } catch (const std::invalid_argument&) {
        return Reason::InvalidCandidate;
    }
    const auto& checker = context.collision_checker();
    if (checker.is_collision(start)) return Reason::InitialPoseCollision;

    int first_direction = 0;
    for (const auto& segment : candidate.segments) {
        first_direction = direction_of(segment.signed_length);
        if (first_direction != 0) break;
    }
    if (first_direction != 0 && initial_direction != 0 && first_direction != initial_direction) {
        return Reason::InitialDirectionMismatch;
    }
    const double clearance = context.collision_scene().clearance();
    const double footprint_radius = std::hypot(
        std::max(vehicle.wheelbase + vehicle.front_overhang, vehicle.rear_overhang) + clearance,
        vehicle.width / 2.0 + clearance);
    std::vector<Waypoint> sampled{{start.x, start.y,
        first_direction == 0 ? (initial_direction < 0 ? -1 : 1) : first_direction, start.yaw}};
    const auto outcome = sample_path(candidate, start, turning_radius, footprint_radius,
        max_footprint_motion_m, deadline,
        [&](const Pose& from, const Pose& to, int direction, double curvature, double step) {
            if (checker.is_swept_collision(from, to, step, std::abs(curvature) * step)) {
                return Reason::SweptCollision;
            }
            if (sampled.back().direction != direction) {
                sampled.back().gear_change = true;
                sampled.back().target_speed = 0.0;
            }
            sampled.push_back({to.x, to.y, direction, to.yaw, curvature,
                direction < 0 ? -std::min(vehicle.max_reverse_speed, 0.25)
                              : std::min(vehicle.max_speed, 0.25), false});
            return Reason::Accepted;
        });
    if (outcome != Reason::Accepted) return outcome;
    if (Clock::now() >= deadline) return Reason::DeadlineExpired;
    result = std::move(sampled);
    return Reason::Accepted;
}

ReedsSheppRejectionReason ReedsSheppConnector::validate_candidate(
    const ReedsSheppPath& candidate, const Pose& start, int initial_direction,
    double turning_radius, const PlanningContext& context,
    const ReedsSheppComparisonOptions& options, const Clock::time_point& deadline,
    std::vector<Waypoint>& result) const {
    result.clear();
    validate_options(options);
    const auto& request = context.request();
    if (!finite_pose(request.goal) || !nonnegative(request.goal_heading_tolerance)) {
        return Reason::InvalidCandidate;
    }
    std::vector<Waypoint> sampled;
    const auto outcome = sample_swept_path(candidate, start, initial_direction, turning_radius,
        context, options.max_footprint_motion_m, deadline, sampled);
    if (outcome != Reason::Accepted) return outcome;
    const auto& last = sampled.back();
    if (std::hypot(last.x - request.goal.x, last.y - request.goal.y) >
            options.endpoint_position_tolerance_m ||
        std::abs(normalize_angle(last.heading - request.goal.yaw)) >
            options.endpoint_heading_tolerance_rad ||
        !context.goal_evaluator().is_satisfied({last.x, last.y, last.heading})) {
        return Reason::GoalEvaluatorRejection;
    }
    sampled.back().target_speed = 0.0;
    result = std::move(sampled);
    return Reason::Accepted;
}

ReedsSheppComparisonResult ReedsSheppConnector::select_candidate(
    const std::vector<ReedsSheppPath>& candidates, const Pose& start, int initial_direction,
    double turning_radius, const PlanningContext& context,
    const ReedsSheppComparisonOptions& options, const Clock::time_point& deadline) const {
    const auto started = Clock::now();
    validate_options(options);
    ReedsSheppComparisonResult result;
    result.raw_candidates = candidates.size();
    // Tolerance matching is not transitive: compare only to retained
    // representatives, in generation order, not to discarded neighbors.
    struct Representative {
        std::size_t index;
        ReedsSheppCandidateScore score;
        std::vector<ReedsSheppSegment> segments;
    };
    std::vector<Representative> unique;
    std::size_t index = 0;
    for (; index < candidates.size() && Clock::now() < deadline; ++index) {
        try {
            auto segments = canonical_segments(candidates[index], options.duplicate_zero_length_tolerance_m);
            if (std::any_of(unique.begin(), unique.end(), [&](const auto& prior) {
                    return same_geometry(segments, prior.segments, options.duplicate_length_tolerance_m);
                })) {
                ++result.duplicate_candidates;
            } else {
                const auto score = score_candidate(candidates[index], options.gear_change_penalty_m);
                unique.push_back({index, score, std::move(segments)});
            }
        } catch (const std::invalid_argument&) {
            ++result.unscorable_candidates;
        }
    }
    result.unique_candidates = unique.size();
    result.unique_count_complete = index == candidates.size();
    if (Clock::now() < deadline) {
        std::stable_sort(unique.begin(), unique.end(), [](const auto& a, const auto& b) {
            return a.score.cost < b.score.cost;
        });
    }
    const auto validation_started = Clock::now();
    result.ranking_time_ms = std::chrono::duration<double, std::milli>(validation_started - started).count();
    for (const auto& entry : unique) {
        if (Clock::now() >= deadline) break;
        const auto outcome = validate_candidate(candidates[entry.index], start, initial_direction,
            turning_radius, context, options, deadline, result.waypoints);
        result.validation_outcomes.push_back(outcome);
        if (outcome == Reason::Accepted) {
            result.selected_index = entry.index;
            result.selected_score = entry.score;
            break;
        }
        if (outcome == Reason::DeadlineExpired) break;
    }
    const auto finished = Clock::now();
    result.deadline_expired = finished >= deadline;
    result.validation_time_ms =
        std::chrono::duration<double, std::milli>(finished - validation_started).count();
    return result;
}

}  // namespace parking_adas