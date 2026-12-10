import { useEffect, useMemo, useState } from 'react';
import { createRoot } from 'react-dom/client';
import { Simulator } from './Simulator';
import { RunComparison } from './RunComparison';
import { Telemetry, reading } from './Telemetry';
import { frameAtTime, parseTrace, recording, terminal, type RecordEvent, type Run, type Scenario, type Scene, type Stack } from './model';
import './style.css';

const nav = ['Simulator', 'Scenario Explorer', 'Engineering Telemetry', 'Run Explorer'] as const;
type Tab = typeof nav[number];
async function request<T>(url: string, init?: RequestInit): Promise<T> {
  const response = await fetch(url, init);
  if (!response.ok) {
    const body = await response.json().catch(() => ({}));
    throw new Error(typeof body.detail === 'string' ? body.detail : `${response.status} ${response.statusText}`);
  }
  return response.json();
}
const plannerColor: Record<string,number> = { hybrid_astar:0x79aaff, state_lattice:0xc795ff, reeds_shepp_local:0x6bb2ea };
const post = (body?: unknown): RequestInit => ({method:'POST', headers:{'Content-Type':'application/json'},
  ...(body === undefined ? {} : {body:JSON.stringify(body)})});

function Workbench() {
  const [tab,setTab] = useState<Tab>('Simulator');
  const [scenarios,setScenarios] = useState<Scenario[]>([]);
  const [stacks,setStacks] = useState<Stack[]>([]);
  const [scenarioId,setScenario] = useState('empty_perpendicular');
  const [stackId,setStack] = useState('hybrid_astar');
  const [slot,setSlot] = useState<number>();
  const [preview,setPreview] = useState<Scene>();
  const [run,setRun] = useState<Run>();
  const [recordId,setRecordId] = useState<string>();
  const [recordGeneration,setRecordGeneration] = useState(0);
  const [live,setLive] = useState(false);
  const [runs,setRuns] = useState<Run[]>([]);
  const [events,setEvents] = useState<RecordEvent[]>([]);
  const [index,setIndex] = useState(0);
  const [playing,setPlaying] = useState(false);
  const [follow,setFollow] = useState(true);
  const [speed,setSpeed] = useState(1);
  const [pace,setPace] = useState(4);
  const [showCharts,setCharts] = useState(false);
  const [error,setError] = useState('');
  const [pending,setPending] = useState(false);
  const [stream,setStream] = useState('');
  const reportError = (err: unknown) => setError(err instanceof Error ? err.message : String(err));
  const refresh = () => request<Run[]>('/api/runs').then(setRuns).catch(reportError);

  useEffect(() => {
    void Promise.all([request<Scenario[]>('/api/scenarios'),request<Stack[]>('/api/stacks')])
      .then(([scenes,available]) => {setScenarios(scenes);setStacks(available);}).catch(reportError);
    void refresh();
  }, []);
  useEffect(() => {
    if (!scenarios.some(s => s.id === scenarioId)) return;
    const controller = new AbortController();
    void request<Scene>(`/api/scenarios/${encodeURIComponent(scenarioId)}${slot === undefined ? '' : `?slot=${slot}`}`,
      {signal:controller.signal}).then(setPreview).catch(err => { if (!controller.signal.aborted) reportError(err); });
    return () => controller.abort();
  }, [scenarioId,slot,scenarios]);
  useEffect(() => {
    if (!recordId) return;
    let active = true;
    const controller = new AbortController();
    if (!live) {
      void fetch(`/api/runs/${recordId}/trace`, {signal:controller.signal}).then(response => {
        if (!response.ok) throw new Error('No recorded trace is available for this run');
        return response.text();
      }).then(text => {if (active) setEvents(parseTrace(text));}).catch(err => { if (active) reportError(err); });
      return () => { active=false; controller.abort(); };
    }
    let offset = 0;
    let socket: WebSocket;
    let timer: ReturnType<typeof setTimeout>;
    let completed = false;
    const connect = () => {
      const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
      socket = new WebSocket(`${protocol}//${location.host}/api/runs/${recordId}/stream?offset=${offset}`);
      socket.onopen = () => {if (active) setStream('Receiving');};
      socket.onmessage = message => {
        if (!active) return;
        const batch = JSON.parse(message.data) as { events: RecordEvent[]; offset: number; run?: Run; live_status?: string };
        if (batch.events.some(e => e.schema_version !== 1)) { completed=true; socket.close(); reportError('Unsupported telemetry schema'); return; }
        offset = batch.offset;
        if (batch.events.length) setEvents(prior => prior.concat(batch.events));
        if (batch.live_status) setRun(row => row ? { ...row, status:batch.live_status! } : row);
        if (batch.run) { completed=true; setRun(batch.run); setStream('Recorded'); void refresh(); }
      };
      socket.onclose = () => {
        if (!active || completed) return;
        setStream('Reconnecting'); timer = setTimeout(connect,500);
      };
    };
    connect();
    return () => { active=false; clearTimeout(timer); socket.close(); };
  }, [recordId,live,recordGeneration]);

  const replay = useMemo(() => recording(events), [events]);
  const { frames, initial } = replay;
  const last = Math.max(0, frames.length-1);
  const activeRun = live && run && !terminal(run.status) ? run : undefined;
  const cursor = activeRun && follow ? last : Math.min(index,last);
  const frame = frames[cursor];
  useEffect(() => { if (follow && live) setIndex(last); }, [last,follow,live]);
  useEffect(() => {
    if (!playing || !frames.length) return;
    let raf = 0;
    const baseTime = frames[cursor].time;
    const start = performance.now();
    const advance = (now: number) => {
      const next = frameAtTime(frames,baseTime + (now-start)/1000*speed);
      setIndex(next);
      if (next < last) raf=requestAnimationFrame(advance);
      else setPlaying(false);
    };
    raf=requestAnimationFrame(advance);
    return () => cancelAnimationFrame(raf);
    // Keep the playback clock anchored until playback/speed/recording changes.
  }, [playing,frames,speed,last]);
  const inspect = (next: number) => { setFollow(false); setPlaying(false); setIndex(Math.max(0,Math.min(last,next))); };
  const desired = scenarios.find(s => s.id === scenarioId);
  const chosenStack = stacks.find(s => s.id === stackId);
  const scene = recordId ? replay.scene ?? (activeRun ? preview : undefined) : preview;
  const openRun = (row: Run) => {
    setError(''); setRun(row); setEvents([]); setIndex(0); setPlaying(false); setStream('');
    setFollow(!terminal(row.status)); setLive(!terminal(row.status)); setRecordId(row.id);
    setRecordGeneration(n => n+1); setTab('Simulator');
  };
  async function launch() {
    setPending(true); setError('');
    try { openRun(await request<Run>('/api/runs',post({scenario_id:scenarioId,stack_id:stackId,slot:slot ?? null,pace}))); }
    catch (err) { reportError(err); } finally { setPending(false); }
  }
  const go = (page: Tab) => {setTab(page);if (page === 'Run Explorer') void refresh();};
  const previewMode = () => {setRecordId(undefined);setRun(undefined);setLive(false);setEvents([]);setIndex(0);setPlaying(false);};
  const step = frame?.step;
  const planner = events.find(e => e.event === 'reset')?.data.response.planning_diagnostics;
  const speedNow = frame?.state.velocity?.[0];
  const diagnostics = step?.command?.requested?.command_diagnostics;
  const chart = <Telemetry frames={frames} selected={frame} seek={time => inspect(frameAtTime(frames,time))}/>;

  return <div className="app">
    <header className="masthead"><span className="brand-icon">A</span><div className="brand">ADASenv <b>WORKBENCH</b><small>PARKING DEVELOPMENT ENVIRONMENT</small></div>
      <nav aria-label="Workspace">{nav.map(page => <button key={page} className={tab===page?'selected':''} onClick={() => go(page)}>{page}</button>)}</nav>
      <span className="local"><i /> LOCAL WORKSPACE</span></header>
    <main>
      {error && <div role="alert" className="alert">{error}<button onClick={() => setError('')}>Dismiss</button></div>}
      {tab === 'Run Explorer' ? <section className="surface library"><div className="toolbar"><h1>Run Explorer</h1><span className="spacer"/><button onClick={() => void refresh()}>Refresh</button></div>
        {runs.some(row => row.status === 'completed') && <RunComparison runs={runs} stacks={stacks}/>}
        <div className="table-scroll"><table><thead><tr>{['Run','Scenario / Slot','Stack','Status','Started','Parking','Planning','Execution','Reason','Configuration'].map(s=><th key={s}>{s}</th>)}</tr></thead>
        <tbody>{runs.map(row=><tr key={row.id}><td><button onClick={()=>openRun(row)} aria-label={`Open run ${row.id}`}>{row.id.slice(0,8)}</button></td>
          <td>{row.scenario_id} / {row.slot}</td><td>{row.stack_id}</td><td>{row.status}</td><td>{new Date(row.started_at).toLocaleString()}</td>
          <td>{row.success===null?'—':row.success?'Parked':'Not parked'}</td><td>{reading(row.initial_planning_latency_ms)} ms</td>
          <td>{reading(row.execution_duration_s)} s</td><td>{row.failure_reason ?? '—'}</td>
          <td>{row.planner_configuration ? <details><summary>Inspect</summary><pre>{JSON.stringify(row.planner_configuration,null,2)}</pre></details> : '—'}</td></tr>)}</tbody></table></div>
        {!runs.length && <p className="hint">Launch a simulation to create a recording.</p>}</section> : <>
        <div className="title"><div><span className="eyebrow">WORKSPACE / {tab.toUpperCase()}</span><h1>{tab === 'Scenario Explorer' ? 'Scenario library' : tab === 'Engineering Telemetry' ? 'Signal inspection' : 'Parking simulator'}</h1></div>
          <span className={`status ${run?.status ?? ''}`}>{run ? `${run.status.toUpperCase()} · ${run.id.slice(0,8)}` : 'SCENARIO PREVIEW'}</span></div>
        <div className="workspace">
          <aside className="surface setup"><div className="eyebrow">EXPERIMENT SETUP</div>
            <label>Scenario<select value={scenarioId} onChange={e=>{setScenario(e.target.value);setSlot(undefined);if (!activeRun) previewMode();}}>
              {!scenarios.length && <option value={scenarioId}>Loading…</option>}{scenarios.map(s=><option key={s.id} value={s.id}>{s.id.replaceAll('_',' ')}</option>)}</select></label>
            <label>Target slot<select value={slot ?? desired?.default_slot ?? ''} onChange={e=>{setSlot(Number(e.target.value));if (!activeRun) previewMode();}}>
              {desired?.slots.map(i=><option value={i} key={i}>Slot {i}</option>)}</select></label>
            <label>ADAS stack<select value={stackId} onChange={e=>setStack(e.target.value)}>{stacks.map(s=><option key={s.id} value={s.id}>{s.name}{s.available?'':' · not built'}</option>)}</select></label>
            <label>Live pacing<select value={pace} onChange={e=>setPace(Number(e.target.value))}><option value={1}>1× real time</option><option value={2}>2× real time</option><option value={4}>4× real time</option><option value={8}>8× real time</option><option value={0}>Unpaced</option></select></label>
            <button className="primary" disabled={pending || Boolean(activeRun) || !chosenStack?.available || !desired} onClick={()=>void launch()}>▶ Launch simulation</button>
            {activeRun && ['running','paused'].includes(activeRun.status) && <button onClick={() => {
              const action = activeRun.status === 'paused' ? 'resume' : 'pause';
              void request<Run>(`/api/runs/${activeRun.id}/${action}`,post()).then(setRun).catch(reportError);
            }}>{activeRun.status === 'paused' ? 'Resume simulation' : 'Pause simulation'}</button>}
            {activeRun && <button className="danger" onClick={() => void request<Run>(`/api/runs/${activeRun.id}/cancel`,post()).then(setRun).catch(reportError)}>Cancel run</button>}
            {recordId && !activeRun && <button onClick={previewMode}>Back to scenario preview</button>}
            <dl className="stats"><dt>Suite</dt><dd>{desired?.suite ?? '—'}</dd><dt>Obstacles</dt><dd>{desired?.obstacle_count ?? '—'}</dd>
              <dt>Slot type</dt><dd>{preview?.request.slots.find(s=>s.index===preview.request.goal_slot_index)?.orientation ?? '—'}</dd>
              <dt>Start x, y</dt><dd>{preview?.request.initial_state.position.map(x=>reading(x)).join(', ') ?? '—'} m</dd></dl>
          </aside>
          <div className="central"><Simulator scene={scene} frame={frame} trail={frames.slice(0,cursor+1)} initial={initial} color={plannerColor[run?.stack_id ?? stackId] ?? 0x79aaff}/>
            <div className="surface transport"><div className="transport-tools">
              {activeRun ? <button onClick={()=>follow ? inspect(last) : setFollow(true)}>{follow?'Pause view':'Follow live'}</button> : <button disabled={last===0} onClick={()=>{if(!playing && cursor===last)setIndex(0);setPlaying(!playing);}}>{playing?'Pause':'Play'}</button>}
              <button aria-label="Previous step" disabled={!frames.length || cursor===0} onClick={()=>inspect(cursor-1)}>‹</button>
              <button aria-label="Next step" disabled={cursor===last} onClick={()=>inspect(cursor+1)}>›</button>
              <label className="inline">Replay <select aria-label="Replay speed" value={speed} onChange={e=>setSpeed(Number(e.target.value))}>{[.25,.5,1,2,4,8].map(n=><option key={n} value={n}>{n}×</option>)}</select></label>
              <span className="spacer"/><output data-testid="tick">TICK {frame?.tick ?? '—'} / {frames.at(-1)?.tick ?? '—'}</output><output>{reading(frame?.time)} s SIM</output>
            </div><input aria-label="Replay timeline" type="range" min={0} max={last} value={cursor} disabled={last===0} onChange={e=>inspect(Number(e.target.value))}/></div>
            {(showCharts || tab==='Engineering Telemetry') && chart}
          </div>
          <aside className="surface inspector"><div className="eyebrow">VEHICLE INSPECTOR</div><div className="primary-reading" data-testid="speed">{reading(speedNow)} <small>m/s</small></div>
            <div className="hint">SIGNED LONGITUDINAL VELOCITY</div><dl className="stats">
              <dt>Rear axle X</dt><dd>{reading(frame?.state.position[0])} m</dd><dt>Rear axle Y</dt><dd>{reading(frame?.state.position[1])} m</dd>
              <dt>Yaw</dt><dd>{reading(frame ? frame.state.heading*180/Math.PI : undefined)} °</dd>
              <dt>Steering actual</dt><dd>{reading(typeof frame?.state.steering_angle==='number'?frame.state.steering_angle*180/Math.PI:undefined)} °</dd>
              <dt>Goal distance</dt><dd>{reading(step?.info?.position_error)} m</dd><dt>Clearance</dt><dd>{reading(step?.obstacle_clearance_m)} m</dd>
              <dt>Cross-track</dt><dd>{reading(diagnostics?.cross_track_error_m)} m</dd><dt>Command RTT</dt><dd>{reading(step?.command_latency_ms)} ms</dd>
              <dt>Settled</dt><dd>{reading(step?.info?.goal_settled_seconds)} s</dd>
              <dt>Collision</dt><dd>{typeof step?.info?.collision==='boolean'?(step.info.collision?'CONTACT':'No'):'—'}</dd></dl>
            <button onClick={()=>setCharts(!showCharts)}>{showCharts ? 'Hide telemetry charts' : 'Show telemetry charts'}</button>
            <div className="eyebrow separator">RUN DIAGNOSTICS</div><dl className="stats"><dt>Stream</dt><dd>{stream || '—'}</dd>
              <dt>Initial planning</dt><dd>{reading(run?.initial_planning_latency_ms ?? planner?.planning_time_ms)} ms</dd>
              <dt>Expanded nodes</dt><dd>{reading(planner?.expanded_nodes,0)}</dd><dt>Replanned</dt><dd>{typeof diagnostics?.replanned==='boolean'?(diagnostics.replanned?'Yes':'No'):'—'}</dd>
              <dt>Safety override</dt><dd>{typeof diagnostics?.safety_override==='boolean'?(diagnostics.safety_override?'Yes':'No'):'—'}</dd>
              <dt>Parking result</dt><dd>{typeof run?.success==='boolean'?(run.success?'Parked':'Not parked'):'—'}</dd></dl>
            {run?.failure_reason && <p className="failure">{run.failure_reason}</p>}
            {planner && <details><summary>Initial plan JSON</summary><pre>{JSON.stringify(planner,null,2)}</pre></details>}
          </aside>
        </div></>}
    </main>
    <footer><span>ADASenv Motion Lab</span><span>SI UNITS · REAR AXLE REFERENCE · TELEMETRY V1</span></footer>
  </div>;
}

createRoot(document.getElementById('root')!).render(<Workbench/>);