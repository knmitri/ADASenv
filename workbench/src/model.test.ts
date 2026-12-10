import assert from 'node:assert/strict';
import { test } from 'node:test';
import { footprint, frameAtTime, parseTrace, project, recording, unproject, type RecordEvent, type Scene } from './model.ts';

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