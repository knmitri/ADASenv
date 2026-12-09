#include "parking_adas/state_lattice/state_lattice.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include "parking_adas/common/math.hpp"
#include "parking_adas/planning/planning_context.hpp"
#include "parking_adas/planning/reeds_shepp_connector.hpp"

namespace parking_adas {
namespace {
using Clock = std::chrono::steady_clock;
constexpr double kTunnellingResolution = 0.025;
constexpr double kHandoffDistance = 3.0;
constexpr int kMaxHandoffs = 8;
constexpr std::int64_t kMaxGridIndex = 1000000000;

struct Key {
    std::int64_t x, y;
    int heading, direction;
    bool operator==(const Key& rhs) const {
        return x == rhs.x && y == rhs.y && heading == rhs.heading && direction == rhs.direction;
    }
};

struct Hash {
    std::size_t operator()(const Key& k) const {
        std::size_t seed = 0;
        for (auto v : {k.x, k.y, static_cast<std::int64_t>(k.heading), static_cast<std::int64_t>(k.direction)}) {
            seed ^= std::hash<std::int64_t>{}(v) + 0x9e3779b9U + (seed << 6) + (seed >> 2);
        }
        return seed;
    }
};

struct Primitive {
    Key delta;  // Position offset, absolute destination heading and gear.
    ReedsSheppPath path;
    double heading_travel;
};

struct Node {
    Key key;
    double cost;
    std::size_t parent;
    std::vector<Waypoint> incoming;
};

struct QueueEntry {
    double score;
    std::size_t index;
    bool operator>(const QueueEntry& rhs) const {
        return score > rhs.score || (score == rhs.score && index > rhs.index);
    }
};

bool finite_pose(Pose pose) {
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

int wrap_bin(int bin, int bins) { return (bin % bins + bins) % bins; }

double yaw_at(double origin, int index, double step) { return normalize_angle(origin + index * step); }

bool single_gear(const ReedsSheppPath& path, int direction) {
    return std::all_of(path.segments.begin(), path.segments.end(), [direction](const auto& segment) {
        return segment.signed_length * direction >= -1e-10;
    });
}

// Curve seeds propose nearby grid endpoints; they are never inserted as edges.
// Keep only exact feasible, single-gear closures and reuse them by translation.
std::vector<Primitive> generate_primitives(int heading, double origin_yaw, double heading_step,
    const StateLatticeConfig& config, double max_steering, double wheelbase, double radius,
    const Clock::time_point& deadline) {
    std::vector<Primitive> primitives;
    const Pose start{0.0, 0.0, yaw_at(origin_yaw, heading, heading_step)};
    const double resolution = config.position_resolution_m;
    const ReedsSheppConnector connector;
    for (int direction : {1, -1}) for (double fraction : config.steering_fractions) {
        const double signed_distance = direction * config.primitive_length_m;
        const double turn = curvature_from_steering_angle(fraction * max_steering, wheelbase) * signed_distance;
        if (!std::isfinite(turn)) continue;
        const double half = turn / 2.0;
        const double chord = half == 0.0 ? signed_distance : signed_distance * std::sin(half) / half;
        const double ideal_x = chord * std::cos(start.yaw + half);
        const double ideal_y = chord * std::sin(start.yaw + half);
        const auto x0 = std::llround(ideal_x / resolution);
        const auto y0 = std::llround(ideal_y / resolution);
        const int next_heading = wrap_bin(heading + static_cast<int>(std::lround(normalize_angle(turn) / heading_step)), config.heading_bins);
        double best_score = std::numeric_limits<double>::infinity();
        Primitive best{};
        for (int i = -1; i <= 1; ++i) for (int j = -1; j <= 1; ++j) {
            if (Clock::now() >= deadline) return primitives;
            const auto x = x0 + i;
            const auto y = y0 + j;
            if (x == 0 && y == 0) continue;
            const Pose target{x * resolution, y * resolution, yaw_at(origin_yaw, next_heading, heading_step)};
            auto candidates = connector.analytical_candidates(start, target, radius);
            for (auto& path : candidates) {
                if (path.geometric_length > 1.75 * config.primitive_length_m) break;
                if (path.geometric_length < 0.5 * config.primitive_length_m || !single_gear(path, direction)) continue;
                const double score = std::hypot(target.x - ideal_x, target.y - ideal_y) +
                    std::abs(path.geometric_length - config.primitive_length_m);
                if (score < best_score) {
                    double heading_travel = 0.0;
                    for (const auto& segment : path.segments) {
                        if (segment.type != ReedsSheppSegmentType::Straight) heading_travel += std::abs(segment.signed_length) / radius;
                    }
                    best = {{x, y, next_heading, direction}, std::move(path), heading_travel};
                    best_score = score;
                }
                break;
            }
        }
        if (std::isfinite(best_score)) {
            auto existing = std::find_if(primitives.begin(), primitives.end(), [&](const Primitive& p) { return p.delta == best.delta; });
            if (existing == primitives.end()) primitives.push_back(std::move(best));
            else if (best.path.geometric_length < existing->path.geometric_length) *existing = std::move(best);
        }
    }
    return primitives;
}

}  // namespace

void StateLatticeConfig::validate() const {
    const auto positive = [](double x) { return std::isfinite(x) && x > 0.0; };
    const auto nonnegative = [](double x) { return std::isfinite(x) && x >= 0.0; };
    if (!positive(position_resolution_m) || !positive(primitive_length_m) ||
        primitive_length_m / position_resolution_m > 10000.0 || heading_bins < 4 || heading_bins > 360 ||
        max_expanded_nodes <= 0 || time_limit_ms <= 0 || steering_fractions.empty() || steering_fractions.size() > 25 ||
        !std::all_of(steering_fractions.begin(), steering_fractions.end(), [](double x) { return std::isfinite(x) && std::abs(x) <= 1.0; }) ||
        !nonnegative(reverse_cost_per_m) || !nonnegative(gear_change_cost) || !nonnegative(steering_cost_per_rad)) {
        throw std::invalid_argument("invalid State Lattice configuration");
    }
}

StateLatticePlanner::StateLatticePlanner(StateLatticeConfig config) : config_(std::move(config)) {
    config_.validate();
}

std::vector<Waypoint> StateLatticePlanner::plan(const PlanRequest& request) {
    const auto started = Clock::now();
    const PlanningContext context(request);
    const auto deadline = started + std::chrono::milliseconds(config_.time_limit_ms);
    diagnostics_ = {};
    auto& work = diagnostics_.state_lattice;
    const Pose start{request.start_x, request.start_y, request.start_heading};
    const auto& vehicle = request.vehicle;
    const auto& checker = context.collision_checker();
    const auto distance = [&](Pose p) { return std::hypot(p.x - request.goal.x, p.y - request.goal.y); };
    const auto finish = [&](const char* reason, std::vector<Waypoint> result = {}) {
        work.termination = reason;
        diagnostics_.time_limited = Clock::now() >= deadline;
        diagnostics_.solution_found = !result.empty();
        diagnostics_.planning_time_ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
        return result;
    };
    const double radius = vehicle.wheelbase / std::tan(vehicle.max_steering_angle);
    if (!finite_pose(start) || !finite_pose(request.goal) || !std::isfinite(distance(start)) ||
        !std::isfinite(radius) || radius <= 0.0 || vehicle.max_steering_angle <= 0.0 ||
        vehicle.max_steering_angle >= kPi / 2 || !std::isfinite(request.goal_heading_tolerance) ||
        request.goal_heading_tolerance < 0.0 || !std::isfinite(request.start_velocity)) {
        return finish("invalid_request");
    }
    diagnostics_.closest_goal_distance = distance(start);
    if (checker.is_collision(start)) return finish("blocked_start");
    const double step = 2 * kPi / config_.heading_bins;
    const auto pose_of = [&](const Key& key) {
        return Pose{start.x + key.x * config_.position_resolution_m,
                    start.y + key.y * config_.position_resolution_m, yaw_at(start.yaw, key.heading, step)};
    };
    const int initial_direction = request.start_velocity > 0.05 ? 1 : request.start_velocity < -0.05 ? -1 : 0;
    const Key root{0, 0, 0, initial_direction};
    const auto start_waypoint = Waypoint{start.x, start.y, initial_direction == -1 ? -1 : 1, start.yaw};
    const ReedsSheppConnector connector;
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> open;
    std::unordered_map<Key, double, Hash> best;
    std::vector<Node> nodes{{root, 0.0, 0, {}}};
    std::unordered_map<int, std::vector<Primitive>> library;
    best.emplace(root, 0.0);
    open.push({distance(start), 0});

    while (!open.empty() && diagnostics_.expanded_nodes < config_.max_expanded_nodes && Clock::now() < deadline) {
        const auto index = open.top().index;
        open.pop();
        const auto key = nodes[index].key;
        const double cost = nodes[index].cost;
        if (cost > best.at(key)) continue;
        ++diagnostics_.expanded_nodes;
        const Pose pose = pose_of(key);
        const double remaining = distance(pose);
        diagnostics_.closest_goal_distance = std::min(diagnostics_.closest_goal_distance, remaining);
        std::vector<Waypoint> terminal;
        bool reached = context.goal_evaluator().is_satisfied(pose);
        if (!reached && remaining < kHandoffDistance &&
            std::abs(normalize_angle(request.goal.yaw - pose.yaw)) < 2.4 &&
            diagnostics_.goal_connection_attempts < kMaxHandoffs) {
            ++diagnostics_.goal_connection_attempts;
            ReedsSheppConnectorDiagnostics handoff;
            reached = connector.connect(pose, request.goal, key.direction, context, deadline,
                terminal, ReedsSheppImplementation::Analytical, &handoff);
            accumulate_connector_diagnostics(diagnostics_.reeds_shepp_connector, handoff);
        }
        if (reached) {
            std::vector<std::size_t> chain;
            for (auto at = index; at != 0; at = nodes[at].parent) chain.push_back(at);
            std::vector<Waypoint> path{start_waypoint};
            const auto append = [&](const std::vector<Waypoint>& edge, std::size_t first) {
                if (first >= edge.size()) return;
                if (path.size() == 1 && initial_direction == 0) path.back().direction = edge[first].direction;
                if (path.back().direction != edge[first].direction) {
                    path.back().gear_change = true;
                    path.back().target_speed = 0.0;
                }
                path.insert(path.end(), edge.begin() + first, edge.end());
            };
            for (auto it = chain.rbegin(); it != chain.rend(); ++it) append(nodes[*it].incoming, 1);
            append(terminal, 0);
            path.back().target_speed = 0.0;
            diagnostics_.closest_goal_distance = std::min(diagnostics_.closest_goal_distance,
                distance({path.back().x, path.back().y, path.back().heading}));
            return finish("solution", std::move(path));
        }

        auto found = library.find(key.heading);
        if (found == library.end()) {
            auto primitives = generate_primitives(key.heading, start.yaw, step, config_,
                vehicle.max_steering_angle, vehicle.wheelbase, radius, deadline);
            work.templates_generated += static_cast<int>(primitives.size());
            found = library.emplace(key.heading, std::move(primitives)).first;
        }
        for (const auto& primitive : found->second) {
            if (Clock::now() >= deadline) break;
            const auto& delta = primitive.delta;
            if (index == 0 && initial_direction != 0 && delta.direction != initial_direction) continue;
            const Key next{key.x + delta.x, key.y + delta.y, delta.heading, delta.direction};
            if (std::abs(next.x) > kMaxGridIndex || std::abs(next.y) > kMaxGridIndex) continue;
            const double length = primitive.path.geometric_length;
            const double next_cost = cost + length * (1.0 + (next.direction < 0 ? config_.reverse_cost_per_m : 0.0)) +
                (key.direction != 0 && key.direction != next.direction ? config_.gear_change_cost : 0.0) +
                config_.steering_cost_per_rad * primitive.heading_travel;
            const auto previous = best.find(next);
            if (!std::isfinite(next_cost) || (previous != best.end() && previous->second <= next_cost)) continue;
            std::vector<Waypoint> edge;
            ++work.edges_checked;
            if (sample_swept_path(primitive.path, pose, next.direction, radius, context, kTunnellingResolution,
                    deadline, edge) != ReedsSheppRejectionReason::Accepted) {
                ++work.edges_rejected;
                continue;
            }
            const Pose target = pose_of(next);
            // Analytical endpoint closure is checked again after translation.
            if (!finite_pose(target) || !std::isfinite(distance(target)) ||
                std::hypot(edge.back().x - target.x, edge.back().y - target.y) > 1e-8 ||
                std::abs(normalize_angle(edge.back().heading - target.yaw)) > 1e-8) {
                ++work.edges_rejected;
                continue;
            }
            best[next] = next_cost;
            open.push({next_cost + distance(target), nodes.size()});
            nodes.push_back({next, next_cost, index, std::move(edge)});
        }
    }
    return finish(Clock::now() >= deadline ? "deadline" :
        diagnostics_.expanded_nodes >= config_.max_expanded_nodes ? "node_limit" : "exhausted");
}

}  // namespace parking_adas