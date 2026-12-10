import assert from 'node:assert/strict';
import { test } from 'node:test';
import { comparisonIssue, comparisonSample, comparisonTimes, footprint, frameAtTime, parseTrace, project, recording, unproject,
  type Frame, type RecordEvent, type Run, type Scene } from './model.ts';

test('rear-axle footprint matches Python geometry at +90°', () => {
  const points = footprint({position:[4,3],heading:Math.PI/2}, {width:2,wheelbase:3,front_overhang:1,rear_overhang:1});
  assert.deepEqual(points.map(p => p.map(n => Math.round(n*1e8)/1e8)), [[5,2],[5,7],[3,7],[3,2]]);
});
test('camera has equal scale on both axes with an upward world Y', () => {
  const camera = {x:23,y:7,scale:12};
  assert.deepEqual(project([2,4],camera),[47,-41]);
  assert.deepEqual(unproject([47,-41],camera),[2,4]);
});
test('replay keeps plan revisions at the resulting tick and supports deterministic seeking', () => {
  const env = {schema_version:1 as const,run_id:'r',scenario_id:'s'};
  const events: RecordEvent[] = [
    {...env,event:'scene',sequence:0,tick:0,sim_time_s:0,data:{request:{initial_state:{position:[0,0],heading:0}}} as Scene},
    {...env,event:'reset',sequence:1,tick:0,sim_time_s:0,data:{response:{planned_path:[{x:1,y:0}]}}},
    {...env,event:'trajectory_update',sequence:2,tick:0,sim_time_s:0,data:{trajectory:[{x:2,y:0}]}},
    {...env,event:'step',sequence:3,tick:1,sim_time_s:.05,data:{state_after:{position:[1,0],heading:0},command_latency_ms:0}},
  ];
  const decoded = parseTrace(events.map(e=>JSON.stringify(e)+'\n').join('')+'{"event":');
  const replay = recording(decoded);
  assert.equal(replay.frames[0].plan[0].x,1);
  assert.equal(replay.frames[1].plan[0].x,2);
  assert.equal(frameAtTime(replay.frames,.049),0);
  assert.equal(frameAtTime(replay.frames,.05),1);
  assert.equal(replay.frames[1].step?.command_latency_ms,0);
  assert.equal(replay.frames[1].step?.obstacle_clearance_m,undefined);
});

const state = { position:[0,0] as [number, number], heading:0 };
const frame = (tick: number, time: number): Frame => ({ tick, time, state, plan:[] });
test('paired replay aligns differing sampling intervals and holds the last observed frame', () => {
  const a = [frame(0,0), frame(1,.125), frame(2,.25)];
  const b = [frame(0,0), frame(1,.25), frame(2,.5)];
  assert.deepEqual(comparisonTimes(a,b), [0,.125,.25,.5]);
  assert.equal(comparisonSample(b,.125).frame.tick,0);
  assert.equal(comparisonSample(a,.25).ended,false);
  assert.deepEqual(comparisonSample(a,.5), {index:2, frame:a[2], ended:true});
  assert.equal(comparisonSample(a,.5).frame.step?.obstacle_clearance_m,undefined);
});

test('comparison requires distinct completed runs and matching recorded geometry, not the same planner or dt', () => {
  const a: Run = { id:'a', status:'completed', scenario_id:'s', slot:0, stack_id:'hybrid_astar', started_at:'',
    success:false, failure_reason:'episode_limit', initial_planning_latency_ms:null, execution_duration_s:null, planner_configuration:null };
  const b = {...a, id:'b', stack_id:'state_lattice', success:true};
  const scene: Scene = {request:{initial_state:state, goal:[2,1,0], goal_slot_index:0,
    vehicle:{wheelbase:3,width:2,front_overhang:1,rear_overhang:1}, slots:[],
    simulation:{dt:.125,world_min_x:-5,world_min_y:-5,world_max_x:5,world_max_y:5}},
    obstacles:[{id:'one',type:'box',polygon:[[3,3],[4,3],[4,4],[3,4]]}]};
  const left = { scene, frames:[frame(0,0),frame(1,.125)], initial:[] };
  const right = structuredClone(left);
  right.scene.request.simulation.dt = .25;
  assert.equal(comparisonIssue(a,b,left,right),undefined);
  assert.match(comparisonIssue(a,a)!,/different/);
  assert.match(comparisonIssue(a,{...b,status:'running'})!,/completed/);
  assert.match(comparisonIssue(a,{...b,slot:1})!,/scenario and slot/);
  assert.match(comparisonIssue(a,b,left,{...right,frames:[frame(0,0)]})!,/simulation step/);
  right.scene.request.goal[0] += 1;
  assert.match(comparisonIssue(a,b,left,right)!,/do not match/);
  right.scene.request.goal = [...scene.request.goal];
  right.scene.obstacles[0].polygon[0][0] += 1;
  assert.match(comparisonIssue(a,b,left,right)!,/do not match/);
});