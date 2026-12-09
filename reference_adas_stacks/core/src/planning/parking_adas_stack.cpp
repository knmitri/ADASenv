#include "parking_adas/stack/parking_adas_stack.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "parking_adas/common/math.hpp"
#include "parking_adas/planning/planning_context.hpp"

namespace parking_adas {
namespace {

MotionCommand bounded_command(MotionCommand command, const VehicleParameters& vehicle) {
    command.acceleration = clamp_value(command.acceleration,
        vehicle.max_deceleration, vehicle.max_acceleration);
    command.steering = clamp_value(command.steering,
        -vehicle.max_steering_angle, vehicle.max_steering_angle);
    return command;
}

MotionCommand stopping_command(const VehicleState& state,
                               const VehicleParameters& vehicle, double dt) {
    // Applying maximum brake for a whole tick can accelerate through zero.
    // Request exactly zero velocity when it is reachable within this tick.
    const double acceleration = std::isfinite(dt) && dt > 0.0
        ? -state.velocity / dt
        : state.velocity > 0.0 ? vehicle.max_deceleration
        : state.velocity < 0.0 ? vehicle.max_acceleration : 0.0;
    MotionCommand brake = bounded_command({acceleration, state.steering_angle}, vehicle);
    // Division followed by multiplication can round just past zero. Bias one
    // representable value toward zero in that case, never into reverse motion.
    const double next_velocity = state.velocity + brake.acceleration * dt;
    if ((state.velocity > 0.0 && next_velocity < 0.0) ||
        (state.velocity < 0.0 && next_velocity > 0.0)) {
        brake.acceleration = std::nextafter(brake.acceleration, 0.0);
    }
    return brake;
}

bool valid_rollout(const VehicleState& state, const VehicleParameters& vehicle,
                   double dt) {
    return std::isfinite(dt) && dt > 0.0 &&
        std::isfinite(state.x) && std::isfinite(state.y) &&
        std::isfinite(state.yaw) && std::isfinite(state.velocity) &&
        std::isfinite(state.steering_angle) &&
        std::isfinite(vehicle.wheelbase) && vehicle.wheelbase > 0.0 &&
        std::isfinite(vehicle.max_acceleration) && vehicle.max_acceleration >= 0.0 &&
        std::isfinite(vehicle.max_deceleration) && vehicle.max_deceleration <= 0.0 &&
        std::isfinite(vehicle.max_speed) && vehicle.max_speed >= 0.0 &&
        std::isfinite(vehicle.max_reverse_speed) && vehicle.max_reverse_speed >= 0.0 &&
        std::isfinite(vehicle.max_steering_angle) && vehicle.max_steering_angle >= 0.0 &&
        vehicle.max_steering_angle < 1.5707963267948966 &&
        std::isfinite(vehicle.max_steering_rate) && vehicle.max_steering_rate >= 0.0;
}

bool rollout_step(VehicleState& state, MotionCommand command,
                  const VehicleParameters& vehicle, double dt,
                  const CollisionChecker& checker) {
    if (!std::isfinite(command.acceleration) || !std::isfinite(command.steering)) {
        return false;
    }
    command = bounded_command(command, vehicle);
    const double max_delta = vehicle.max_steering_rate * dt;
    state.steering_angle = clamp_value(state.steering_angle +
        clamp_value(command.steering - state.steering_angle, -max_delta, max_delta),
        -vehicle.max_steering_angle, vehicle.max_steering_angle);
    state.velocity = clamp_value(state.velocity + command.acceleration * dt,
        -vehicle.max_reverse_speed, vehicle.max_speed);

    // AudiA5.update / kinematic_bicycle_step use ONE Euler translation with
    // the updated actuators, not integrate_pose_by_distance's distance substeps.
    const Pose from{state.x, state.y, state.yaw};
    const double distance = state.velocity * dt;
    const double heading_delta = std::abs(state.velocity) > 1e-6
        ? distance * std::tan(state.steering_angle) / std::max(vehicle.wheelbase, 1e-3)
        : 0.0;
    const Pose to{from.x + distance * std::cos(from.yaw),
                  from.y + distance * std::sin(from.yaw),
                  normalize_angle(from.yaw + heading_delta)};

    // Bound every footprint point's motion. Subdivide the simulator's Euler
    // segment (NOT the actuator tick) to limit the swept API's isotropic
    // over-approximation near parked cars. This remains conservative, and may
    // reject a physically clear moving manoeuvre; endpoints alone are unsafe.
    const double radius = std::hypot(
        std::max(vehicle.wheelbase + vehicle.front_overhang, vehicle.rear_overhang),
        vehicle.width / 2.0);
    const double motion_bound = std::abs(distance) + radius * std::abs(heading_delta);
    constexpr double kSweepResolution = 0.02;
    constexpr int kMaxSweepSegments = 4096;
    if (!std::isfinite(motion_bound) ||
        motion_bound > kSweepResolution * kMaxSweepSegments) return false;

    // At rest steering changes do not move the footprint. In particular, do
    // not apply planning inflation (or a swept distance tolerance) to a legal
    // stationary target immediately next to an obstacle or world boundary.
    if (motion_bound == 0.0) return !checker.is_collision(from);

    const int segments = std::max(1,
        static_cast<int>(std::ceil(motion_bound / kSweepResolution)));
    Pose previous = from;
    for (int segment = 1; segment <= segments; ++segment) {
        const double fraction = static_cast<double>(segment) / segments;
        const Pose next{from.x + fraction * (to.x - from.x),
                        from.y + fraction * (to.y - from.y),
                        normalize_angle(from.yaw + fraction * heading_delta)};
        if (checker.is_swept_collision(previous, next,
                std::abs(distance) / segments,
                std::abs(heading_delta) / segments)) return false;
        previous = next;
    }
    state.x = to.x;
    state.y = to.y;
    state.yaw = to.yaw;
    return true;
}

bool can_stop_after_command(const VehicleState& initial, MotionCommand command,
                            const VehicleParameters& vehicle, double dt,
                            const CollisionChecker& checker) {
    if (!valid_rollout(initial, vehicle, dt)) return false;
    VehicleState predicted = initial;
    if (!rollout_step(predicted, command, vehicle, dt, checker)) return false;

    // A one-tick candidate must leave room to brake, not just a clear endpoint.
    // Hold its achieved steering while braking; this is the fallback policy,
    // not a prediction of future tracker commands or moving obstacle motion.
    constexpr int kMaxBrakingSteps = 4096;
    for (int step = 0; step < kMaxBrakingSteps; ++step) {
        if (predicted.velocity == 0.0) return true;
        const MotionCommand brake = stopping_command(predicted, vehicle, dt);
        if (brake.acceleration == 0.0) return false;
        const double previous_speed = std::abs(predicted.velocity);
        if (!rollout_step(predicted, brake, vehicle, dt, checker)) return false;
        if (std::abs(predicted.velocity) >= previous_speed) return false;
    }
    // Resource exhaustion is unverified, never a successful safety check.
    return false;
}

}  // namespace

ParkingAdasStack::ParkingAdasStack()
    : ParkingAdasStack(make_path_planner("hybrid_astar")) {}

ParkingAdasStack::ParkingAdasStack(
    std::unique_ptr<PathPlanner> planner,
    std::unique_ptr<TrajectoryTracker> trajectory_tracker,
    std::unique_ptr<TrajectoryGenerator> trajectory_generator,
    std::unique_ptr<TrajectoryOptimizer> trajectory_optimizer)
    : trajectory_tracker_(std::move(trajectory_tracker)),
      planner_(std::move(planner)),
      trajectory_generator_(std::move(trajectory_generator)),
      trajectory_optimizer_(std::move(trajectory_optimizer)) {
    if (!planner_ || !trajectory_tracker_ || !trajectory_generator_ || !trajectory_optimizer_) {
        throw std::invalid_argument("parking stack pipeline stages must not be null");
    }
}

std::vector<Waypoint> ParkingAdasStack::reset(const PlanRequest& request) {
    request_ = request;
    vehicle_ = request.vehicle;
    command_diagnostics_ = {};

    std::vector<Waypoint> planned_path = planner_->plan(request);
    trajectory_ = generate_trajectory(std::move(planned_path));

    trajectory_tracker_->reset(trajectory_, vehicle_);
    return trajectory_;
}

MotionCommand ParkingAdasStack::command(const VehicleState& state) {
    command_diagnostics_ = {};
    const TrackingStatus tracking_status = trajectory_tracker_->assess(state);
    if (tracking_status.cross_track_error_available && std::isfinite(tracking_status.cross_track_error)) {
        command_diagnostics_.cross_track_error_m = tracking_status.cross_track_error;
    }
    if (planner_->should_replan(tracking_status, request_)) {

        request_.start_x = state.x;
        request_.start_y = state.y;
        request_.start_heading = state.yaw;

        PlanRequest replanning_request = request_;
        replanning_request.start_direction = state.velocity < -0.05 ? -1 : 1;
        replanning_request.start_velocity = state.velocity;
        replanning_request.start_steering = state.steering_angle;

        replanning_request.static_obstacles.insert(
            replanning_request.static_obstacles.end(),
            state.dynamic_obstacles.begin(),
            state.dynamic_obstacles.end());

        std::vector<Waypoint> replacement =
            generate_trajectory(planner_->plan(replanning_request));

        if (!replacement.empty()) {
            trajectory_ = std::move(replacement);
            trajectory_tracker_->reset(trajectory_, vehicle_);
            command_diagnostics_.replanned = true;
            command_diagnostics_.replan_reason = "tracker";
        }
    }

    const MotionCommand command = trajectory_tracker_->command(state);

    PlanRequest safety_request = request_;

    safety_request.static_obstacles.insert(
        safety_request.static_obstacles.end(),
        state.dynamic_obstacles.begin(),
        state.dynamic_obstacles.end());

    // The simulator is authoritative for contact. Use its physical footprint for
    // safety intervention; planning remains conservative through its default
    // clearance so a legal near-boundary manoeuvre is not rejected mid-execution.
    const PlanningContext safety_context(safety_request, 0.0);

    if (!can_stop_after_command(state, command, vehicle_, request_.dt,
                               safety_context.collision_checker())) {
        command_diagnostics_.safety_override = true;

        safety_request.start_x = state.x;
        safety_request.start_y = state.y;
        safety_request.start_heading = state.yaw;
        safety_request.start_direction = state.velocity < -0.05 ? -1 : 1;
        safety_request.start_velocity = state.velocity;
        safety_request.start_steering = state.steering_angle;

        std::vector<Waypoint> replacement =
            generate_trajectory(planner_->plan(safety_request));

        if (!replacement.empty()) {
            trajectory_ = std::move(replacement);
            trajectory_tracker_->reset(trajectory_, vehicle_);
            command_diagnostics_.replanned = true;
            command_diagnostics_.replan_reason = "predicted_collision";

            const MotionCommand replacement_command =
                trajectory_tracker_->command(state);

            if (can_stop_after_command(state, replacement_command, vehicle_, request_.dt,
                                       safety_context.collision_checker())) {
                return bounded_command(replacement_command, vehicle_);
            }
        }

        const MotionCommand brake = stopping_command(state, vehicle_, request_.dt);
        const bool verified_stop = can_stop_after_command(
            state, brake, vehicle_, request_.dt, safety_context.collision_checker());
        command_diagnostics_.replan_reason = verified_stop
            ? "safety_braking" : "braking_collision_or_unverified";
        // Even when contact is unavoidable (or the conservative rollout fails),
        // return bounded braking, without claiming a collision-free guarantee.
        return brake;
    }

    return bounded_command(command, vehicle_);
}

std::vector<Waypoint> ParkingAdasStack::generate_trajectory(
    std::vector<Waypoint> path) const {
    return trajectory_optimizer_->optimize(
        trajectory_generator_->generate(std::move(path), vehicle_), request_);
}

}  // namespace parking_adas
