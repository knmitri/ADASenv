#include "parking_adas/hybrid_astar/hybrid_a_star.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include "parking_adas/common/math.hpp"
#include "parking_adas/planning/collision_checker.hpp"
#include "parking_adas/planning/planning_context.hpp"
#include "parking_adas/planning/reeds_shepp_connector.hpp"

namespace parking_adas {
namespace {
constexpr double kVelocityBinSize = 0.1;
constexpr double kSteeringBinSize = 0.1;
constexpr double kHeadingHeuristicWeight = 1.2;
constexpr double kPrimitiveDurationSeconds = 0.5;
constexpr double kTargetSpeedMagnitude = 0.5;
constexpr double kDirectionChangeDistance = 1.0;
constexpr double kDirectionChangeCost = 4.0;
constexpr double kSteeringCostWeight = 0.08;
constexpr double kGoalConnectionDistance = 3.0;
constexpr double kGoalConnectionHeadingTolerance = 2.4;
constexpr int kMaxGoalConnectionAttempts = 8;

struct StateKey {
    int x;
    int y;
    int heading;
    int direction;
    int velocity;
    int steering;

    bool operator==(const StateKey& other) const {
        return x == other.x && y == other.y && heading == other.heading &&
            direction == other.direction && velocity == other.velocity &&
            steering == other.steering;
    }
};

struct StateKeyHash {
    std::size_t operator()(const StateKey& state) const {
        std::size_t seed = std::hash<int>{}(state.x);
        const auto combine = [&seed](int value) {
            seed ^= std::hash<int>{}(value) + 0x9e3779b9U +
                (seed << 6) + (seed >> 2);
        };
        combine(state.y);
        combine(state.heading);
        combine(state.direction);
        combine(state.velocity);
        combine(state.steering);
        return seed;
    }
};

struct Node {
    Pose pose;
    int parent;
    int direction;
    double steering;
    double velocity;
    double cost;
    double run_distance;
};
struct QueueItem { double score; int index; bool operator<(const QueueItem& other) const { return score > other.score; } };

int quantize(double value, double bin) {
    const double result = std::round(value / bin);
    if (!std::isfinite(result) || result < std::numeric_limits<int>::min() ||
        result > std::numeric_limits<int>::max()) {
        throw std::invalid_argument("Hybrid A* state exceeds bin index range");
    }
    return static_cast<int>(result);
}

StateKey state_key(const Pose& pose, int direction, double velocity, double steering,
                   const HybridAStarConfig& config) {
    return {
        quantize(pose.x, config.position_bin),
        quantize(pose.y, config.position_bin),
        quantize(normalize_angle(pose.yaw), config.heading_bin),
        direction,
        quantize(velocity, kVelocityBinSize),
        quantize(steering, kSteeringBinSize),
    };
}

double heuristic(const Pose& pose, const Pose& goal) {
    return std::hypot(goal.x - pose.x, goal.y - pose.y) +
        kHeadingHeuristicWeight * std::abs(normalize_angle(goal.yaw - pose.yaw));
}

bool propagate(const Node& current, int direction, double target_steering,
               const PlanRequest& request, const CollisionChecker& checker,
               Node& next, double primitive_duration = kPrimitiveDurationSeconds) {
    const int steps = std::max(1, static_cast<int>(std::ceil(primitive_duration / request.dt)));
    const double target_speed = direction > 0
        ? std::min(request.vehicle.max_speed, kTargetSpeedMagnitude)
        : -std::min(request.vehicle.max_reverse_speed, kTargetSpeedMagnitude);
    next = current;
    next.direction = direction;
    next.steering = current.steering;
    next.velocity = current.velocity;
    for (int step = 0; step < steps; ++step) {
        const double steering_delta = request.vehicle.max_steering_rate * request.dt;
        next.steering = clamp_value(
            next.steering + clamp_value(target_steering - next.steering,
                                        -steering_delta, steering_delta),
            -request.vehicle.max_steering_angle,
            request.vehicle.max_steering_angle);
        const double acceleration = clamp_value(
            (target_speed - next.velocity) / request.dt,
            request.vehicle.max_deceleration,
            request.vehicle.max_acceleration);
        next.velocity += acceleration * request.dt;
        next.velocity = clamp_value(next.velocity,
                                    -request.vehicle.max_reverse_speed,
                                    request.vehicle.max_speed);
        next.pose = integrate_pose_by_distance(
            next.pose, next.steering, next.velocity * request.dt,
            request.vehicle.wheelbase, request.dt);
        if (checker.is_collision(next.pose)) return false;
    }
    next.run_distance = direction == current.direction
        ? current.run_distance + std::abs(next.velocity) * primitive_duration
        : 0.0;
    return true;
}

}  // namespace

void HybridAStarConfig::validate() const {
    if (!std::isfinite(position_bin) || position_bin <= 0.0) {
        throw std::invalid_argument("planner position bin must be finite and positive (metres)");
    }
    if (!std::isfinite(heading_bin) || heading_bin <= 0.0) {
        throw std::invalid_argument("planner heading bin must be finite and positive (radians)");
    }
    if (max_expanded_nodes <= 0) {
        throw std::invalid_argument("planner max expanded nodes must be a positive integer");
    }
    if (time_limit_ms <= 0) {
        throw std::invalid_argument("planner time limit must be a positive integer (milliseconds)");
    }
}

HybridAStarPlanner::HybridAStarPlanner() : HybridAStarPlanner(HybridAStarConfig{}) {}

HybridAStarPlanner::HybridAStarPlanner(HybridAStarConfig config) : config_(config) {
    config_.validate();
}

std::vector<Waypoint> HybridAStarPlanner::plan(const PlanRequest& input_request) {
    const PlanningContext context(input_request);
    const PlanRequest& request = context.request();
    const auto plan_start = std::chrono::steady_clock::now();
    diagnostics_ = {};
    diagnostics_.closest_goal_distance = std::hypot(
        request.start_x - request.goal.x, request.start_y - request.goal.y);
    const ReedsSheppConnector reeds_shepp_connector;
    std::vector<Node> nodes{{
        {request.start_x, request.start_y, request.start_heading},
        -1,
        request.start_direction,
        request.start_steering,
        request.start_velocity,
        0.0,
        0.0,
    }};
    std::priority_queue<QueueItem> open;

    std::unordered_map<StateKey, double, StateKeyHash> best;
    open.push({heuristic(nodes.front().pose, request.goal), 0});
    best.emplace(state_key(nodes.front().pose, nodes.front().direction,
                           nodes.front().velocity, nodes.front().steering, config_), 0.0);
    const std::vector<double> steering = {-request.vehicle.max_steering_angle, -0.5 * request.vehicle.max_steering_angle,
        0.0, 0.5 * request.vehicle.max_steering_angle, request.vehicle.max_steering_angle};
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(config_.time_limit_ms);
    int goal_connection_attempts = 0;
    int best_index = 0;
    double best_goal_score = heuristic(nodes.front().pose, request.goal);
    const auto path_to = [&](int terminal_index) {
        std::vector<Waypoint> path;
        for (int index = terminal_index; index >= 0; index = nodes.at(index).parent) {
            const Node& node = nodes.at(index);
            path.push_back({node.pose.x, node.pose.y, node.direction, node.pose.yaw,
                            curvature_from_steering_angle(
                                node.steering, request.vehicle.wheelbase),
                            node.velocity});
        }
        std::reverse(path.begin(), path.end());
        return path;
    };
    for (int expanded = 0;
         !open.empty() && expanded < config_.max_expanded_nodes &&
             std::chrono::steady_clock::now() < deadline;
         ++expanded) {
        const int current_index = open.top().index;
        const Node current = nodes.at(current_index); open.pop();
        ++diagnostics_.expanded_nodes;
        const double goal_distance = std::hypot(
            current.pose.x - request.goal.x, current.pose.y - request.goal.y);
        diagnostics_.closest_goal_distance = std::min(
            diagnostics_.closest_goal_distance, goal_distance);
        const double current_goal_score = heuristic(current.pose, request.goal);
        if (current_goal_score < best_goal_score) {
            best_goal_score = current_goal_score;
            best_index = current_index;
        }
        const double goal_heading_error = std::abs(
            normalize_angle(current.pose.yaw - request.goal.yaw));
        if (goal_distance < kGoalConnectionDistance &&
            goal_heading_error < kGoalConnectionHeadingTolerance &&
            goal_connection_attempts++ < kMaxGoalConnectionAttempts) {
            diagnostics_.goal_connection_attempts = goal_connection_attempts;
            std::vector<Waypoint> connection;
            ReedsSheppConnectorDiagnostics connection_diagnostics;
            const bool connected = reeds_shepp_connector.connect(
                current.pose, request.goal, current.direction, context,
                deadline, connection, &connection_diagnostics);
            accumulate_connector_diagnostics(
                diagnostics_.reeds_shepp_connector, connection_diagnostics);
            if (connected) {
                std::vector<Waypoint> path = path_to(current_index);
                path.insert(path.end(), connection.begin(), connection.end());
                diagnostics_.planning_time_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - plan_start).count();
                diagnostics_.solution_found = true;
                return path;
            }
        }
        for (int direction : {-1, 1}) for (double steer : steering) {
            if (direction != current.direction &&
                current.run_distance < kDirectionChangeDistance) continue;
            Node next;
            if (!propagate(current, direction, steer, request,
                           context.collision_checker(), next)) continue;
            const double distance = std::hypot(next.pose.x - current.pose.x,
                                               next.pose.y - current.pose.y);
            const double cost = current.cost + distance +
                (direction != current.direction ? kDirectionChangeCost : 0.0) +
                kSteeringCostWeight * std::abs(steer);
            const StateKey next_key =
                state_key(next.pose, direction, next.velocity, next.steering, config_);
            auto found = best.find(next_key);
            if (found != best.end() && found->second <= cost) continue;
            best[next_key] = cost;
            next.parent = current_index;
            next.cost = cost;
            if (nodes.size() >= static_cast<std::size_t>(std::numeric_limits<int>::max())) {
                throw std::overflow_error("Hybrid A* node index range exhausted");
            }
            nodes.push_back(next);
            const int index = static_cast<int>(nodes.size()) - 1;
            open.push({cost + heuristic(next.pose, request.goal), index});
        }
    }
    diagnostics_.planning_time_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - plan_start).count();
    diagnostics_.time_limited = std::chrono::steady_clock::now() >= deadline;
    if (best_index == 0) return {};
    diagnostics_.partial_plan = true;
    return path_to(best_index);
}

}  // namespace parking_adas
