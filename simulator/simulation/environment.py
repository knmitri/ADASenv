"""
Realistic parking simulation environment using exact vehicle dynamics.

Inputs: Acceleration (m/s²) and steering angle at wheels (radians)
Units: SI (meters, seconds, radians)
"""

import numpy as np
from typing import Tuple, Dict, Any, List
from simulator.simulation.scenarios import ParkingScenario, ParkingScenarioFactory
from .kinematics import VehicleGeometry, polygon_contains_polygon, polygon_intersects_polygon
from .vehicle import Vehicle
from .utils import normalize_angle

class ParkingSimulationEnvironment:
    """Realistic parking simulation environment.
    
    This is a custom simulation environment for testing parking planners.
    Input: acceleration (m/s²) and steering angle (radians)
    Output: vehicle state (position, velocity, heading)
    """

    # An unresolved conservative overlap is a collision, never a clear result.
    _MOTION_MAX_NODES = 4096
    _MOTION_MAX_DEPTH = 20
    _MOTION_PADDING_TOLERANCE = 1e-7
    
    def __init__(
        self,
        vehicle: Vehicle,
        config: Dict[str, Any],
        scenario_factory: ParkingScenarioFactory | None = None,
        scenario: ParkingScenario | None = None,
    ):
        """Initialize the parking simulation.
        
        Args:
            vehicle: Vehicle instance (e.g., AudiA5)
            config: Configuration dictionary
        """
        
        self.vehicle = vehicle
        self.config = config
        self.sim_config = config['simulation']

        self.scenario_factory = scenario_factory or ParkingScenarioFactory.from_config(config)
        self.scenario = scenario or self.scenario_factory.create(goal_slot_index=0)
        self.fixed_scenario = scenario is not None

        # Load config values 

        # Simulation parameters
        self.dt = float(self.sim_config['dt'])
        if not np.isfinite(self.dt) or self.dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        self.goal_speed_tolerance_mps = float(self.sim_config.get('goal_speed_tolerance_mps', 0.05))
        self.goal_settle_time_seconds = float(self.sim_config.get('goal_settle_time_seconds', 0.5))
        for name in ('goal_speed_tolerance_mps', 'goal_settle_time_seconds'):
            value = getattr(self, name)
            if not np.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and nonnegative")
        self._goal_settle_steps = 0
        self.render_enabled = self.sim_config['render']
        self.max_episode_steps = self.sim_config['max_episode_steps']

        self.spawn_x = self.sim_config.get('spawn_x')
        self.spawn_y = self.sim_config.get('spawn_y')
        self.spawn_heading = self.sim_config.get('spawn_heading', 0.0)
        self.random_spawn = self.sim_config.get('random_spawn', False)
        self.x_range = self.sim_config.get('start_position_x_range', [0.0, 0.0])
        self.y_range = self.sim_config.get('start_position_y_range', [0.0, 0.0])
        self.world_min_x = float(self.sim_config.get('world_min_x', -self.vehicle.length))
        self.world_min_y = float(self.sim_config.get('world_min_y', -self.vehicle.width))

        self.boundary_margin = float(self.sim_config.get('collision_boundary_margin', 0.0))
        self.heading_tolerance = np.deg2rad(self.sim_config['goal_heading_tolerance_deg'])
   
    
        # Trajectory tracking for visualization
        self.trajectory = []
        self.planned_path = []
        self.planned_path_width = vehicle.width

        # Collision flag
        self.collision_occurred = False
        
        # Visualization (lazy-loaded)
        self.visualizer = None

        self.step_count = 0
                # Goal state
        self.goal_slot_index = 0
        self.goal_slot = None  # Store full slot info for whole-car check

    def get_static_obstacles(self) -> List[Dict[str, Any]]:
        """Return static obstacles (parked cars or lot slots) for planning."""
        obstacles = []
        if self.scenario is not None:
            # parked cars are obstacles (static)
            for car in self.scenario.get_parked_cars():
                obstacles.append({
                    'x': car.x,
                    'y': car.y,
                    'heading': car.heading,
                    'length': car.length + 0.6,
                    'width': car.width + 0.6,
                    'corners': car.get_corners(margin=0.3).tolist(),
                    'object_type': car.object_type,
                    'object_id': car.object_id,
                })

        wall_t = 0.25
        min_x = self.world_min_x
        min_y = self.world_min_y
        lot_width = self.scenario.lot.lot_width
        lot_length = self.scenario.lot.lot_length

        obstacles.extend([
            {'x': (min_x + lot_width) * 0.5, 'y': min_y - wall_t * 0.5, 'length': lot_width - min_x + 2 * wall_t, 'width': wall_t, 'boundary_wall': True},
            {'x': (min_x + lot_width) * 0.5, 'y': lot_length + wall_t * 0.5, 'length': lot_width - min_x + 2 * wall_t, 'width': wall_t, 'boundary_wall': True},
            {'x': min_x - wall_t * 0.5, 'y': (min_y + lot_length) * 0.5, 'length': wall_t, 'width': lot_length - min_y + 2 * wall_t, 'boundary_wall': True},
            {'x': lot_width + wall_t * 0.5, 'y': (min_y + lot_length) * 0.5, 'length': wall_t, 'width': lot_length - min_y + 2 * wall_t, 'boundary_wall': True},
        ])
        return obstacles

    def get_dynamic_obstacles(self) -> List[Dict[str, Any]]:
        """Return current dynamic obstacles (empty in static scenario)."""
        # extend with moving objects in future; for now no dynamic obstacles.
        return []

    def get_goal_pose(self) -> Tuple[float, float, float]:
        """Return the rear-axle pose that centers the vehicle footprint in the goal slot."""

        if self.goal_slot is None:
            goal_slot = self.scenario.goal_slot
        else:
            goal_slot = self.goal_slot

        front_overhang = float(getattr(self.vehicle, "_FRONT_OVERHANG", 0.0))
        rear_overhang = float(getattr(self.vehicle, "_REAR_OVERHANG", 0.0))
        front_extent = float(self.vehicle.wheelbase + front_overhang)
        rear_extent = rear_overhang
        rear_axle_offset_from_center = 0.5 * (front_extent - rear_extent)

        heading = float(goal_slot.heading)
        x = float(goal_slot.x - rear_axle_offset_from_center * np.cos(heading))
        y = float(goal_slot.y - rear_axle_offset_from_center * np.sin(heading))
        return x, y, heading
    
    def spawn_ego_vehicle(self) -> None:
        """Spawn the ego vehicle."""
        if self.random_spawn:
            self.vehicle.x = np.random.uniform(self.x_range[0], self.x_range[1])
            self.vehicle.y = np.random.uniform(self.y_range[0], self.y_range[1])
            self.vehicle.yaw = np.random.uniform(-np.pi/4, np.pi/4)
        else:
            self.vehicle.x = float(self.spawn_x)
            self.vehicle.y = float(self.spawn_y)
            self.vehicle.yaw = float(self.spawn_heading)
        self.vehicle.vx = 0.0
        self.vehicle.steering_angle = 0.0

    def reset(self, goal_slot_index: int | None = None) -> Dict[str, Any]:
        """Reset the simulation to initial state.
        
        Args:
            goal_slot_index: Specific goal slot index (default: random empty slot)
            
        Returns:
            Initial state dictionary with vehicle position, velocity, heading
        """

        if self.fixed_scenario:
            self.goal_slot_index = self.scenario.goal_slot_index
        else:
            self.goal_slot_index = 0 if goal_slot_index is None else goal_slot_index
            self.scenario = self.scenario_factory.create(goal_slot_index=self.goal_slot_index)

        # spawn the ego vehicle at a random position in the lot (not necessarily the same as start of episode, for more robustness)
        self.spawn_ego_vehicle()

        self.goal_slot = self.scenario.goal_slot

        
        # Reset tracking
        self.trajectory = [(self.vehicle.x, self.vehicle.y)]
        self.step_count = 0
        self.collision_occurred = False
        self._goal_settle_steps = 0
        
        return self._get_state()
    
    def step(self, acceleration: float, steering_angle: float) -> Tuple[Dict[str, Any], Dict[str, Any]]:
        """Execute one simulation step.
        
        Args:
            acceleration: Acceleration command in m/s² (positive forward)
            steering_angle: Steering angle at wheels in radians
            waypoints: Optional planned waypoints for visualization
            
        Returns:
            state: Current vehicle state (position, velocity, heading)
            info: Dictionary with episode information (done, errors, rewards)
        """
        # Reject invalid commands before changing any vehicle or episode state.
        acceleration, steering_angle = float(acceleration), float(steering_angle)
        if not np.isfinite(acceleration) or not np.isfinite(steering_angle):
            raise ValueError("acceleration and steering_angle must be finite")
        start_pose = (self.vehicle.x, self.vehicle.y, self.vehicle.yaw)
        start_speed = self.vehicle.vx
        # The authoritative Euler update runs exactly once; collision queries
        # interpolate its endpoints without mutating or substepping physics.
        self.vehicle.update(acceleration, steering_angle, self.dt)
        end_pose = (self.vehicle.x, self.vehicle.y, self.vehicle.yaw)
        
        # Record trajectory
        self.trajectory.append((self.vehicle.x, self.vehicle.y))
        
        # Check if goal is reached
        goal_x, goal_y, goal_heading = self.get_goal_pose()
        pos_error = np.sqrt((self.vehicle.x - goal_x)**2 + (self.vehicle.y - goal_y)**2)
        heading_error = normalize_angle(self.vehicle.yaw - goal_heading)
        
        # Collision check
        collision = self.check_motion_collision(start_pose, end_pose)

        if collision:
            self.collision_occurred = True

        eligible = self._goal_conditions_met(end_pose, self.vehicle.vx)
        if collision or not eligible:
            self._goal_settle_steps = 0
        elif self._goal_conditions_met(start_pose, start_speed):
            self._goal_settle_steps += 1
        else:
            # An interval that begins outside the tolerances cannot count as
            # a full interval of settling, even if its endpoint is parked.
            self._goal_settle_steps = 0
        settled_seconds = self._goal_settle_steps * self.dt
        goal_reached = bool(
            eligible and not collision
            and settled_seconds >= self.goal_settle_time_seconds
        )

        # Increment step counter
        self.step_count += 1
        # Do not terminate immediately on collision in test-loop, allow attempt to continue
        done = goal_reached or self.step_count >= self.max_episode_steps

        # Get state
        state = self._get_state()

        # Create info dictionary
        info = {
            'done': done,
            'position_error': float(pos_error),
            'heading_error': float(heading_error),
            'goal_reached': goal_reached,
            'goal_settled_seconds': settled_seconds,
            'collision': collision,
            'collision_occurred': self.collision_occurred,
            'stuck': self.step_count >= self.max_episode_steps and not goal_reached,
            'episode_step': self.step_count,
            'goal_slot': self.goal_slot_index,
        }
        
        # Render if enabled
        if self.render_enabled:
            self.render()
        
        return state, info

    def _goal_conditions_met(self, pose: Tuple[float, float, float], speed: float) -> bool:
        """Whether the full footprint, heading and signed speed meet the goal."""
        if not np.all(np.isfinite((*pose, speed))):
            return False
        goal_slot = self.goal_slot if self.goal_slot is not None else self.scenario.goal_slot
        return bool(
            abs(speed) <= self.goal_speed_tolerance_mps
            and abs(normalize_angle(pose[2] - goal_slot.heading)) <= self.heading_tolerance
            and polygon_contains_polygon(
                goal_slot.get_corners(), VehicleGeometry.from_vehicle(self.vehicle).corners(*pose)
            )
        )
    
    def _get_state(self) -> Dict[str, Any]:
        """Get current vehicle state.
        
        Returns:
            Dictionary with position, velocity, heading
        """
        return {
            'position': np.array([self.vehicle.x, self.vehicle.y], dtype=np.float32),
            'velocity': np.array([self.vehicle.vx], dtype=np.float32),
            'heading': np.float32(self.vehicle.yaw),
            'steering_angle': np.float32(self.vehicle.steering_angle)
        }
    
    def render(self) -> None:
        """Render the simulation environment using the visualizer."""
        if not self.render_enabled:
            return
        
        # Lazy-load visualizer on first render
        if self.visualizer is None:
            from .visualization import SimulationVisualizer
            self.visualizer = SimulationVisualizer(self.config.get("visualization"))
        
        # Render current frame
        self.visualizer.render(
            vehicle=self.vehicle,
            parking_lot=self.scenario.lot,
            goal_slot_index=self.goal_slot_index,
            trajectory=self.trajectory,
            step_count=self.step_count,
            planned_path=self.planned_path,
            goal_pose=self.get_goal_pose(),
        )
    

    def check_collision(self, vehicle_corners: np.ndarray) -> bool:
        """Check vehicle footprint against lot bounds and static objects.
        
        Args:
            vehicle_corners: Array [4,2] of vehicle corner points

        Returns:
            True if the footprint intersects an obstacle or leaves the lot.
        """
        vehicle_corners = np.asarray(vehicle_corners, dtype=float)
        if vehicle_corners.shape != (4, 2) or not np.all(np.isfinite(vehicle_corners)):
            return True
        vehicle_min_x = vehicle_corners[:, 0].min()
        vehicle_max_x = vehicle_corners[:, 0].max()
        vehicle_min_y = vehicle_corners[:, 1].min()
        vehicle_max_y = vehicle_corners[:, 1].max()

        margin = self.boundary_margin
        if (vehicle_min_x < self.world_min_x + margin or
            vehicle_max_x > self.scenario.lot.lot_width - margin or
            vehicle_min_y < self.world_min_y + margin or
            vehicle_max_y > self.scenario.lot.lot_length - margin):
            return True

        for obstacle in self.scenario.get_parked_cars():
            if polygon_intersects_polygon(vehicle_corners, obstacle.get_corners()):
                return True

        return False

    @staticmethod
    def _motion_hull(points: np.ndarray) -> np.ndarray:
        """Convex hull of at most eight endpoint corners (monotone chain)."""
        ordered = sorted(set(map(tuple, points)))

        def cross(a, b, c):
            return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

        lower, upper = [], []
        for point in ordered:
            while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0.0:
                lower.pop()
            lower.append(point)
        for point in reversed(ordered):
            while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0.0:
                upper.pop()
            upper.append(point)
        return np.asarray(lower[:-1] + upper[:-1], dtype=float)

    @staticmethod
    def _padded_hull_overlaps(hull: np.ndarray, obstacle: np.ndarray, padding: float) -> bool:
        """Conservative SAT for hull + a disk; missing disk axes only over-report."""
        for polygon in (hull, obstacle):
            edges = np.roll(polygon, -1, axis=0) - polygon
            axes = np.column_stack((-edges[:, 1], edges[:, 0]))
            for axis in axes:
                norm = float(np.linalg.norm(axis))
                if norm == 0.0:
                    continue
                axis = axis / norm
                first, second = hull @ axis, obstacle @ axis
                if first.max() + padding < second.min() or second.max() + padding < first.min():
                    return False
        return True

    def check_motion_collision(
        self, start_pose: Tuple[float, float, float], end_pose: Tuple[float, float, float]
    ) -> bool:
        """Check linear rear-axle translation and shortest normalized yaw motion.

        Every corner arc lies within r * delta_yaw**2 / 8 of its endpoint
        chord (linear interpolation error bound). Thus the endpoint convex
        hull plus that disk encloses the *entire* interval, including arbitrarily
        thin obstacles between samples. AABB rejection precedes padded SAT;
        ambiguous rotating intervals are bisected, not accepted from samples.
        Resource exhaustion or nonfinite poses fail closed. No vehicle mutation.
        """
        start = np.asarray(start_pose, dtype=float)
        end = np.asarray(end_pose, dtype=float)
        if start.shape != (3,) or end.shape != (3,):
            return True
        if not np.all(np.isfinite(start)) or not np.all(np.isfinite(end)):
            return True
        delta = end - start
        if not np.all(np.isfinite(delta)):
            return True
        delta[2] = normalize_angle(delta[2])
        end = start + delta
        geometry = VehicleGeometry.from_vehicle(self.vehicle)
        radius = float(np.hypot(
            max(abs(geometry.rear_overhang), abs(geometry.wheelbase + geometry.front_overhang)),
            geometry.width / 2.0,
        ))
        obstacles = [np.asarray(car.get_corners(), dtype=float) for car in self.scenario.get_parked_cars()]
        if any(not np.all(np.isfinite(polygon)) for polygon in obstacles):
            return True
        obstacle_bounds = [(polygon.min(axis=0), polygon.max(axis=0)) for polygon in obstacles]
        lower = np.array([self.world_min_x, self.world_min_y]) + self.boundary_margin
        upper = np.array([self.scenario.lot.lot_width, self.scenario.lot.lot_length]) - self.boundary_margin
        if not np.all(np.isfinite((lower, upper))) or not np.isfinite(radius):
            return True

        stack = [(start, end, geometry.corners(*start), geometry.corners(*end), 0)]
        visited = 0
        while stack:
            visited += 1
            if visited > self._MOTION_MAX_NODES:
                return True
            first, last, first_corners, last_corners, depth = stack.pop()
            points = np.vstack((first_corners, last_corners))
            if not np.all(np.isfinite(points)):
                return True
            point_min, point_max = points.min(axis=0), points.max(axis=0)
            if np.any(point_min < lower) or np.any(point_max > upper):
                return True
            padding = radius * float(last[2] - first[2]) ** 2 / 8.0
            bound_min, bound_max = point_min - padding, point_max + padding
            boundary_overlap = bool(np.any(bound_min < lower) or np.any(bound_max > upper))
            candidates = [
                index for index, (obs_min, obs_max) in enumerate(obstacle_bounds)
                if np.all(bound_max >= obs_min) and np.all(obs_max >= bound_min)
            ]
            if not boundary_overlap and not candidates:
                continue
            hull = self._motion_hull(points) if candidates else None
            overlap = boundary_overlap
            for index in candidates:
                obstacle = obstacles[index]
                if (polygon_intersects_polygon(first_corners, obstacle)
                        or polygon_intersects_polygon(last_corners, obstacle)):
                    return True
                if self._padded_hull_overlaps(hull, obstacle, padding):
                    overlap = True
            if not overlap:
                continue
            # With no rotation the hull is the exact translational sweep.
            # Otherwise tiny unresolved bounds and resource caps fail closed.
            if padding <= self._MOTION_PADDING_TOLERANCE or depth >= self._MOTION_MAX_DEPTH:
                return True
            midpoint = first + (last - first) * 0.5
            middle_corners = geometry.corners(*midpoint)
            stack.append((midpoint, last, middle_corners, last_corners, depth + 1))
            stack.append((first, midpoint, first_corners, middle_corners, depth + 1))
        return False
    
    def close(self) -> None:
        """Close the visualization."""
        if self.visualizer is not None:
            self.visualizer.close()
            self.visualizer = None
