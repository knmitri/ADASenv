export type Point = [number, number];
export type Pose = [number, number, number];
export type State = { position: Point; heading: number; velocity?: number[]; steering_angle?: number };
export type Vehicle = { wheelbase: number; width: number; front_overhang: number; rear_overhang: number };
export type Waypoint = { x: number; y: number; heading?: number; direction?: number; gear_change?: boolean; target_speed?: number };
export type Scene = { request: { initial_state: State; goal: Pose; goal_slot_index: number; vehicle: Vehicle;
  slots: { index: number; corners: Point[]; orientation: string }[];
  simulation: {dt: number; world_min_x: number; world_min_y: number; world_max_x: number; world_max_y: number} };
  obstacles: { id: string; type: string; polygon: Point[] }[] };
type Command = { requested?: { longitudinal_acceleration_mps2?: number; front_mid_axle_steering_angle_rad?: number;
  command_diagnostics?: { cross_track_error_m?: number; replanned?: boolean; safety_override?: boolean; replan_reason?: string } };
  applied_acceleration_mps2?: number; applied_steering_rad?: number };
export type Step = { state_after: State; command?: Command; command_latency_ms?: number;
  achieved_acceleration_mps2?: number; achieved_steering_rad?: number; obstacle_clearance_m?: number;
  info?: { position_error?: number; heading_error?: number; collision?: boolean; goal_settled_seconds?: number; goal_reached?: boolean } };
type Envelope = { schema_version: 1; sequence: number; run_id: string; scenario_id: string; tick: number; sim_time_s: number | null };
export type RecordEvent = Envelope & ({ event: 'scene'; data: Scene } | { event: 'step'; data: Step }
  | { event: 'reset'; data: { response: { planned_path?: Waypoint[]; planning_diagnostics?: Record<string, unknown> } } }
  | { event: 'trajectory_update'; data: { trajectory: Waypoint[] } }
  | { event: 'lifecycle' | 'result'; data: Record<string, unknown> });
export type Frame = { tick: number; time: number; state: State; step?: Step; plan: Waypoint[] };
export type Scenario = { id: string; suite: string; default_slot: number; slots: number[]; obstacle_count: number };
export type Stack = { id: string; name: string; available: boolean };
export type Run = { id: string; scenario_id: string; stack_id: string; slot: number; status: string; started_at: string;
  success: boolean | null; failure_reason: string | null; initial_planning_latency_ms: number | null;
  execution_duration_s: number | null; planner_configuration: Record<string, unknown> | null };
export const terminal = (status: string) => ['completed', 'failed', 'cancelled'].includes(status);

export function parseTrace(text: string): RecordEvent[] {
  // An interrupted writer may leave a partial last line, never a complete event.
  return text.split('\n').slice(0, -1).filter(line => line.trim()).map(line => {
    const event = JSON.parse(line) as RecordEvent;
    if (event.schema_version !== 1) throw new Error(`Unsupported telemetry version ${event.schema_version}`);
    return event;
  });
}

export function recording(events: RecordEvent[]) {
  let scene: Scene | undefined;
  let initial: Waypoint[] = [];
  let plan: Waypoint[] = [];
  const frames: Frame[] = [];
  for (const event of events) {
    switch (event.event) {
      case 'scene':
        scene = event.data;
        frames.push({ tick: 0, time: 0, state: scene.request.initial_state, plan: [] });
        break;
      case 'reset':
        initial = plan = event.data.response.planned_path ?? [];
        if (frames.length) frames[0] = { ...frames[0], plan };
        break;
      case 'trajectory_update': plan = event.data.trajectory; break;
      case 'step':
        if (event.sim_time_s !== null) frames.push({ tick: event.tick, time: event.sim_time_s,
          state: event.data.state_after, step: event.data, plan });
    }
  }
  return { scene, frames, initial };
}

export function frameAtTime(frames: Frame[], time: number) {
  return indexAtTime(frames, time, frame => frame.time);
}

export function indexAtTime<T>(samples: T[], time: number, timeOf: (sample: T) => number) {
  let lo = 0, hi = samples.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (timeOf(samples[mid]) <= time + 1e-9) lo = mid + 1;
    else hi = mid;
  }
  return Math.max(0, lo - 1);
}

export type Recording = ReturnType<typeof recording>;

function comparisonGeometry({ request, obstacles }: Scene) {
  const { initial_state, goal, goal_slot_index, vehicle, slots, simulation } = request;
  return {
    start: [initial_state.position, initial_state.heading], goal, goal_slot_index,
    vehicle: [vehicle.wheelbase, vehicle.width, vehicle.front_overhang, vehicle.rear_overhang],
    bounds: [simulation.world_min_x, simulation.world_min_y, simulation.world_max_x, simulation.world_max_y],
    slots: [...slots].sort((a, b) => a.index - b.index).map(s => [s.index, s.corners, s.orientation]),
    obstacles: obstacles.map(o => JSON.stringify(o.polygon)).sort(),
  };
}

export function comparisonIssue(a: Run, b: Run, left?: Recording, right?: Recording) {
  if (a.id === b.id) return 'Choose two different recordings.';
  if (a.status !== 'completed' || b.status !== 'completed') return 'Choose two completed recordings.';
  if (a.scenario_id !== b.scenario_id || a.slot !== b.slot) return 'Choose recordings from the same scenario and slot.';
  if (!left || !right) return;
  if (!left.scene || !right.scene || left.frames.length < 2 || right.frames.length < 2)
    return 'Both recordings need a scene and at least one simulation step.';
  if (JSON.stringify(comparisonGeometry(left.scene)) !== JSON.stringify(comparisonGeometry(right.scene)))
    return 'The recorded layouts, goal, vehicle dimensions, or start poses do not match.';
}

export function comparisonTimes(left: Frame[], right: Frame[]) {
  return [...new Set([...left, ...right].map(frame => frame.time))].sort((a, b) => a - b);
}

export function comparisonSample(frames: Frame[], time: number) {
  const index = frameAtTime(frames, time);
  return { index, frame: frames[index], ended: time > (frames.at(-1)?.time ?? 0) + 1e-9 };
}

export function footprint(state: State, car: Vehicle): Point[] {
  const front = car.wheelbase + car.front_overhang, half = car.width / 2;
  const c = Math.cos(state.heading), s = Math.sin(state.heading);
  return [[-car.rear_overhang, -half], [front, -half], [front, half], [-car.rear_overhang, half]]
    .map(([x, y]) => [state.position[0] + x*c - y*s, state.position[1] + x*s + y*c]);
}

export type Camera = { x: number; y: number; scale: number };
export const project = ([x, y]: Point, view: Camera): Point => [view.x + x*view.scale, view.y - y*view.scale];
export const unproject = ([x, y]: Point, view: Camera): Point => [(x - view.x)/view.scale, (view.y - y)/view.scale];

export function fit(scene: Scene, width: number, height: number): Camera {
  const s = scene.request.simulation;
  const scale = Math.max(.1, Math.min((width-48)/Math.max(1, s.world_max_x-s.world_min_x),
    (height-64)/Math.max(1, s.world_max_y-s.world_min_y)));
  return { scale, x: (width-scale*(s.world_max_x+s.world_min_x))/2, y: (height+scale*(s.world_max_y+s.world_min_y))/2 };
}