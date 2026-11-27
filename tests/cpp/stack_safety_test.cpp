#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "parking_adas/common/math.hpp"
#include "parking_adas/planning/collision_checker.hpp"
#include "parking_adas/stack/parking_adas_stack.hpp"

namespace {
using namespace parking_adas;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

class StubPlanner final : public PathPlanner {
public:
    int calls = 0;
    bool replacement_available = false;
    PlanRequest last_request;

    std::vector<Waypoint> plan(const PlanRequest& request) override {
        last_request = request;
        ++calls;
        if (calls > 1 && !replacement_available) return {};
        return {{request.start_x, request.start_y, 1, request.start_heading},
                {request.start_x + 1.0, request.start_y, 1, request.start_heading}};
    }
    bool should_replan(const TrackingStatus&, const PlanRequest&) const override {
        return false;
    }
    const PlanningDiagnostics& diagnostics() const override { return diagnostics_; }
    const char* name() const override { return "stub_planner"; }
private:
    PlanningDiagnostics diagnostics_;
};

class StubTracker final : public TrajectoryTracker {
public:
    MotionCommand initial;
    MotionCommand replacement;
    int resets = 0;
    void reset(const std::vector<Waypoint>&, VehicleParameters) override { ++resets; }
    MotionCommand command(const VehicleState&) override {
        return resets > 1 ? replacement : initial;
    }
    TrackingStatus assess(const VehicleState&) override { return {}; }
    const char* name() const override { return "stub_tracker"; }
};

class IdentityGenerator final : public TrajectoryGenerator {
public:
    std::vector<Waypoint> generate(std::vector<Waypoint> path,
                                   const VehicleParameters&) const override {
        return path;
    }
};

class IdentityOptimizer final : public TrajectoryOptimizer {
public:
    std::vector<Waypoint> optimize(std::vector<Waypoint> path,
                                   const PlanRequest&) const override {
        return path;
    }
};

struct Fixture {
    StubPlanner* planner;
    StubTracker* tracker;
    ParkingAdasStack stack;

    Fixture()
        : Fixture(std::make_unique<StubPlanner>(), std::make_unique<StubTracker>()) {}

    Fixture(std::unique_ptr<StubPlanner> p, std::unique_ptr<StubTracker> t)
        : planner(p.get()), tracker(t.get()),
          stack(std::move(p), std::move(t), std::make_unique<IdentityGenerator>(),
                std::make_unique<IdentityOptimizer>()) {}
};

PlanRequest clear_request() {
    PlanRequest request;
    request.world_min_x = request.world_min_y = -100.0;
    request.world_max_x = request.world_max_y = 100.0;
    request.dt = 0.1;
    return request;
}

// Independent simulator-order oracle: actuator clamps, rate limit, velocity
// clamp, then a single Euler pose update (including the low-speed yaw cutoff).
VehicleState simulator_step(VehicleState state, MotionCommand command,
                            const PlanRequest& request) {
    const auto& v = request.vehicle;
    const double dt = request.dt;
    const double acceleration = clamp_value(command.acceleration,
        v.max_deceleration, v.max_acceleration);
    const double steering = clamp_value(command.steering,
        -v.max_steering_angle, v.max_steering_angle);
    state.steering_angle = clamp_value(state.steering_angle + clamp_value(
        steering - state.steering_angle, -v.max_steering_rate * dt,
        v.max_steering_rate * dt), -v.max_steering_angle, v.max_steering_angle);
    state.velocity = clamp_value(state.velocity + acceleration * dt,
        -v.max_reverse_speed, v.max_speed);
    state.x += state.velocity * dt * std::cos(state.yaw);
    state.y += state.velocity * dt * std::sin(state.yaw);
    if (std::abs(state.velocity) > 1e-6) {
        state.yaw = normalize_angle(state.yaw + state.velocity * dt *
            std::tan(state.steering_angle) / std::max(v.wheelbase, 1e-3));
    }
    return state;
}

void test_stationary_physical_clearance() {
    Fixture f;
    auto request = clear_request();
    request.static_obstacles.push_back({0.0, 1.02, 0.0, 0.2, 0.1, {}});
    const CollisionChecker physical{CollisionScene(request, 0.0)};
    const CollisionChecker inflated{CollisionScene(request, 0.1)};
    require(!physical.is_collision({}) && inflated.is_collision({}),
            "stationary fixture must distinguish physical and planning clearance");
    f.tracker->initial = {0.0, request.vehicle.max_steering_angle};
    f.stack.reset(request);
    const auto command = f.stack.command({});
    require(command.acceleration == 0.0 && !f.stack.command_diagnostics().safety_override,
            "legal stationary target near planning inflation was rejected");
    require(f.planner->calls == 1, "stationary steering unnecessarily replanned");
}

void test_brake_never_reverses() {
    for (double velocity : {-0.03, -0.01, 0.0, 0.01, 0.03}) {
        Fixture f;
        auto request = clear_request();
        request.static_obstacles.push_back({0.0, 0.0, 0.0, 1.0, 1.0, {}});
        f.tracker->initial = {0.0, 0.0};
        f.stack.reset(request);
        VehicleState state;
        state.velocity = velocity;
        const auto command = f.stack.command(state);
        const auto next = simulator_step(state, command, request);
        require(command.acceleration >= request.vehicle.max_deceleration &&
                    command.acceleration <= request.vehicle.max_acceleration,
                "emergency acceleration exceeded actuator bounds");
        require(velocity > 0.0 ? next.velocity >= 0.0 : next.velocity <= 0.0,
                "emergency brake reversed velocity");
        require(std::abs(next.velocity) < 1e-12, "low-speed brake did not stop");
        require(f.stack.command_diagnostics().safety_override &&
                    std::string(f.stack.command_diagnostics().replan_reason) ==
                        "braking_collision_or_unverified",
                "unavoidable contact was reported as verified safety");
    }
}

void test_braking_horizon_and_dynamic_snapshot() {
    for (int direction : {-1, 1}) {
        Fixture f;
        auto request = clear_request();
        request.vehicle.max_speed = request.vehicle.max_reverse_speed = 2.0;
        request.vehicle.max_acceleration = 1.0;
        request.vehicle.max_deceleration = -1.0;
        f.stack.reset(request);
        VehicleState state;
        state.velocity = direction * 2.0;
        // More than one tick clear, but less than the stopping distance.
        const double edge = direction > 0 ? 3.71 : -0.96;
        state.dynamic_obstacles.push_back(
            {edge + direction * 1.5, 0.0, 0.0, 0.1, 0.2, {}});
        const auto command = f.stack.command(state);
        require(command.acceleration == -direction,
                "clear endpoint without a braking horizon was accepted");
        require(f.stack.command_diagnostics().safety_override && f.planner->calls == 2,
                "braking-horizon collision did not trigger replanning");
        require(f.planner->last_request.static_obstacles.size() == 1 &&
                    f.planner->last_request.start_velocity == state.velocity,
                "safety replan lost dynamic obstacle or actuator state");
    }
}

void test_swept_tunnelling() {
    Fixture f;
    auto request = clear_request();
    request.dt = 1.0;
    request.vehicle.max_speed = 10.0;
    request.vehicle.max_deceleration = -100.0;
    request.static_obstacles.push_back({5.0, 0.0, 0.0, 0.1, 0.2, {}});
    f.stack.reset(request);
    VehicleState state;
    state.velocity = 10.0;
    const CollisionChecker checker{CollisionScene(request, 0.0)};
    require(!checker.is_collision({}) && !checker.is_collision({10.0, 0.0, 0.0}),
            "tunnelling fixture endpoints must be collision-free");
    const auto command = f.stack.command(state);
    require(command.acceleration == -10.0 && f.stack.command_diagnostics().safety_override,
            "swept obstacle between clear endpoints was missed");
    require(std::string(f.stack.command_diagnostics().replan_reason) == "safety_braking",
            "immediate collision-free stop was not distinguished from unavoidable contact");
}

void test_steering_lag() {
    Fixture f;
    auto request = clear_request();
    request.dt = 1.0;
    request.vehicle.length = 0.4;
    request.vehicle.width = 0.2;
    request.vehicle.wheelbase = 0.3;
    request.vehicle.front_overhang = request.vehicle.rear_overhang = 0.05;
    request.vehicle.max_steering_rate = 0.0;
    request.static_obstacles.push_back({1.3, 0.0, 0.0, 0.1, 0.1, {}});
    f.tracker->initial = {0.0, 0.7};
    f.stack.reset(request);
    VehicleState state;
    state.velocity = 1.0;
    const auto command = f.stack.command(state);
    require(command.acceleration == -1.0 && f.stack.command_diagnostics().safety_override,
            "steering was predicted instantly instead of rate limited");
}

void test_single_euler_step_parity() {
    Fixture f;
    auto request = clear_request();
    request.dt = 1.0;
    request.vehicle.length = 0.4;
    request.vehicle.width = 0.2;
    request.vehicle.wheelbase = 0.3;
    request.vehicle.front_overhang = request.vehicle.rear_overhang = 0.05;
    request.static_obstacles.push_back({2.0, 0.0, 0.0, 0.05, 0.05, {}});
    f.tracker->initial = {0.0, 0.3};
    f.stack.reset(request);
    VehicleState state;
    state.velocity = 2.0;
    state.steering_angle = 0.3;
    const auto simulated = simulator_step(state, f.tracker->initial, request);
    const CollisionChecker checker{CollisionScene(request, 0.0)};
    const auto distance_integrated = integrate_pose_by_distance(
        {}, 0.3, 2.0, request.vehicle.wheelbase, request.dt);
    require(checker.is_collision({simulated.x, simulated.y, simulated.yaw}) &&
                !checker.is_collision(distance_integrated),
            "Euler parity fixture does not distinguish distance substepping");
    const auto command = f.stack.command(state);
    require(command.acceleration == -2.0 && f.stack.command_diagnostics().safety_override,
            "rollout did not match simulator's single Euler translation");
}

void test_no_braking_authority_is_unverified() {
    Fixture f;
    auto request = clear_request();
    request.vehicle.max_acceleration = 0.0;
    request.vehicle.max_deceleration = 0.0;
    f.stack.reset(request);
    VehicleState state;
    state.velocity = 0.5;
    const auto command = f.stack.command(state);
    require(command.acceleration == 0.0 &&
                std::string(f.stack.command_diagnostics().replan_reason) ==
                    "braking_collision_or_unverified",
            "missing braking authority was accepted as a verified stop");
}

void test_actuator_clamps_do_not_create_false_motion() {
    for (int direction : {-1, 1}) {
        Fixture f;
        auto request = clear_request();
        request.vehicle.max_acceleration = 1.0;
        request.vehicle.max_deceleration = -1.0;
        const double edge = direction > 0 ? 3.71 : -0.96;
        request.static_obstacles.push_back(
            {edge + direction * 0.3, 0.0, 0.0, 0.1, 0.2, {}});
        f.tracker->initial = {direction * 1000.0, direction * 1000.0};
        f.stack.reset(request);
        const auto command = f.stack.command({});
        require(command.acceleration == direction &&
                    command.steering == direction * request.vehicle.max_steering_angle,
                "returned candidate was not actuator bounded");
        require(!f.stack.command_diagnostics().safety_override,
                "unclamped command caused a fictitious collision");
    }
}

void test_velocity_clamps() {
    for (int direction : {-1, 1}) {
        Fixture f;
        auto request = clear_request();
        request.vehicle.max_speed = request.vehicle.max_reverse_speed = 0.2;
        const double edge = direction > 0 ? 3.71 : -0.96;
        request.static_obstacles.push_back(
            {edge + direction * 0.15, 0.0, 0.0, 0.1, 0.2, {}});
        f.tracker->initial = {direction * 9.0, 0.0};
        f.stack.reset(request);
        VehicleState state;
        state.velocity = direction * 0.2;
        f.stack.command(state);
        require(!f.stack.command_diagnostics().safety_override,
                "velocity clamp was omitted from safety prediction");
    }
}

void test_replacement_uses_same_braking_validation() {
    for (bool safe_replacement : {false, true}) {
        Fixture f;
        auto request = clear_request();
        request.vehicle.max_acceleration = 1.0;
        request.vehicle.max_deceleration = -1.0;
        request.static_obstacles.push_back({5.82, 0.0, 0.0, 0.1, 0.2, {}});
        f.planner->replacement_available = true;
        f.tracker->initial = {1.0, 0.0};
        f.tracker->replacement = {safe_replacement ? -1.0 : 1.0, 0.0};
        f.stack.reset(request);
        VehicleState state;
        state.velocity = 2.0;
        const auto command = f.stack.command(state);
        require(command.acceleration == -1.0,
                "unsafe replacement bypassed braking-horizon validation");
        const auto& diagnostic = f.stack.command_diagnostics();
        require(diagnostic.replanned && diagnostic.safety_override && f.tracker->resets == 2,
                "replacement path was not processed through tracker reset");
        require(std::string(diagnostic.replan_reason) ==
                    (safe_replacement ? "predicted_collision" : "safety_braking"),
                "replacement validation and fallback were not distinguished");
    }
}

}  // namespace

int main() {
    try {
        test_stationary_physical_clearance();
        test_brake_never_reverses();
        test_braking_horizon_and_dynamic_snapshot();
        test_swept_tunnelling();
        test_steering_lag();
        test_single_euler_step_parity();
        test_no_braking_authority_is_unverified();
        test_actuator_clamps_do_not_create_false_motion();
        test_velocity_clamps();
        test_replacement_uses_same_braking_validation();
    } catch (const std::exception& error) {
        std::cerr << "stack safety test failed: " << error.what() << '\n';
        return 1;
    }
    std::cout << "stack safety tests passed\n";
    return 0;
}