import { useEffect, useMemo, useRef, useState } from 'react';
import { comparisonIssue, comparisonSample, comparisonTimes, indexAtTime, parseTrace, recording,
  type Camera, type Point, type Recording, type Run, type Stack } from './model';
import { Simulator } from './Simulator';
import { reading, Telemetry } from './Telemetry';

type Pair = [Run, Run];
const colors = [0x79aaff, 0xc795ff];
const outcome = (run: Run) => run.success === null ? '—' : run.success ? 'Parked' : 'Not parked';

export function RunComparison({ runs, stacks }: { runs: Run[]; stacks: Stack[] }) {
  const [leftId, setLeft] = useState('');
  const [rightId, setRight] = useState('');
  const [pair, setPair] = useState<Pair>();
  const left = runs.find(r => r.id === leftId && r.status === 'completed');
  const right = runs.find(r => r.id === rightId && r.status === 'completed');
  const issue = left && right ? comparisonIssue(left,right) : undefined;
  const name = (run: Run) => stacks.find(s => s.id === run.stack_id)?.name ?? run.stack_id;
  const options = runs.filter(r => r.status === 'completed');
  const option = (run: Run) => <option key={run.id} value={run.id}>{name(run)} · {run.scenario_id} / Slot {run.slot} · {run.id.slice(0,8)}</option>;
  return <section className="run-comparison" aria-label="Run comparison">
    <div className="compare-picker">
      <label>Run A<select aria-label="Run A" value={leftId} onChange={e => {
        setLeft(e.target.value); if (e.target.value === rightId) setRight(''); setPair(undefined);
      }}>
        <option value="">Choose a completed run</option>{options.map(option)}</select></label>
      <label>Run B<select aria-label="Run B" value={rightId} onChange={e => {setRight(e.target.value); setPair(undefined);}}>
        <option value="">Choose a completed run</option>{options.filter(r => r.id !== leftId).map(option)}</select></label>
      <button className="primary" disabled={!left || !right || !!issue} onClick={() => {if (left && right && !issue) setPair([left,right]);}}>Compare runs</button>
      {pair && <button onClick={() => setPair(undefined)}>Close comparison</button>}
    </div>
    {issue && <p className="hint" role="status">{issue}</p>}
    {pair && <ComparisonLoader key={`${pair[0].id}:${pair[1].id}`} pair={pair} names={pair.map(name)}/>}
  </section>;
}

function ComparisonLoader({ pair, names }: { pair: Pair; names: string[] }) {
  const [data, setData] = useState<[Recording, Recording]>();
  const [error, setError] = useState('');
  useEffect(() => {
    const controller = new AbortController();
    const load = async (run: Run, label: string) => {
      try {
        const response = await fetch(`/api/runs/${encodeURIComponent(run.id)}/trace`, { signal:controller.signal });
        if (!response.ok) throw new Error(`Trace unavailable (HTTP ${response.status})`);
        return recording(parseTrace(await response.text()));
      } catch (err) {
        throw new Error(`Run ${label}: ${err instanceof Error ? err.message : String(err)}`);
      }
    };
    void Promise.all([load(pair[0],'A'),load(pair[1],'B')]).then(result => {
      if (controller.signal.aborted) return;
      const issue = comparisonIssue(...pair, ...result);
      if (issue) setError(issue); else setData(result);
    }).catch(err => { if (!controller.signal.aborted) {setError(err.message); controller.abort();} });
    return () => controller.abort();
  }, [pair]);
  if (error) return <p className="alert" role="alert">{error}</p>;
  if (!data) return <p className="hint" role="status">Loading recorded runs…</p>;
  return <PairedReplay pair={pair} names={names} data={data}/>;
}

function PairedReplay({ pair, names, data }: { pair: Pair; names: string[]; data: [Recording, Recording] }) {
  const times = useMemo(() => comparisonTimes(data[0].frames,data[1].frames), [data]);
  const [cursor, setCursor] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [camera, setCamera] = useState<Camera>();
  const [sizes, setSizes] = useState<[Point?, Point?]>([]);
  const last = times.length - 1;
  const time = times[cursor];
  const current = useRef(time); current.current = time;
  const seek = (index: number) => {setPlaying(false); setCursor(index);};
  useEffect(() => {
    if (!playing) return;
    const start = performance.now(), anchor = current.current;
    let raf = requestAnimationFrame(function advance(now) {
      const next = indexAtTime(times, anchor+(now-start)/1000, t => t);
      setCursor(next);
      if (next < last) raf = requestAnimationFrame(advance);
      else setPlaying(false);
    });
    return () => cancelAnimationFrame(raf);
  }, [playing, times, last]);

  const [a,b] = sizes;
  const fitSize: Point | undefined = a && b ? [Math.min(a[0],b[0]),Math.min(a[1],b[1])] : undefined;
  const samples = data.map(run => comparisonSample(run.frames,time));
  const row = (label: string, values: string[]) => <tr key={label}><th scope="row">{label}</th>{values.map((v,i) => <td key={i}>{v}</td>)}</tr>;
  const signal = (value: unknown, unit: string) => typeof value === 'number' && Number.isFinite(value) ? `${reading(value)} ${unit}` : '—';
  return <div className="paired-replay">
    <h2>Paired replay</h2>
    <div className="surface transport" aria-label="Paired replay controls"><div className="transport-tools">
      <button onClick={() => {if (!playing && cursor === last) {current.current=times[0]; setCursor(0);} setPlaying(!playing);}}>{playing?'Pause comparison':'Play comparison'}</button>
      <button disabled={cursor===0} onClick={() => seek(cursor-1)}>Previous sample</button>
      <button disabled={cursor===last} onClick={() => seek(cursor+1)}>Next sample</button>
      <span className="spacer"/><output>{reading(time,3)} s SIM / {reading(times[last],3)} s</output>
    </div><input aria-label="Comparison timeline" type="range" min={0} max={last} value={cursor} aria-valuetext={`${reading(time,3)} seconds simulated`}
      onChange={e => seek(Number(e.target.value))}/></div>
    <div className="comparison-maps">{data.map((run,i) => {
      const label = i===0 ? 'A' : 'B';
      const { frame, index, ended } = samples[i];
      return <section key={pair[i].id} aria-label={`Run ${label} replay`}>
        <div className="comparison-caption"><h3>{label} · {names[i]}</h3><span>{pair[i].id.slice(0,8)}</span>
          <output data-testid={`comparison-tick-${label}`}>TICK {frame.tick} / {run.frames.at(-1)?.tick}{ended?' · ENDED':''}</output></div>
        <Simulator scene={run.scene} frame={frame} trail={run.frames.slice(0,index+1)} initial={run.initial} color={colors[i]}
          sharedView={{ camera, fitSize, change:setCamera, measure:size => setSizes(prev => {
            if (prev[i]?.[0]===size[0] && prev[i]?.[1]===size[1]) return prev;
            const next: [Point?,Point?] = [...prev]; next[i]=size; return next;
          }) }}/>
      </section>;
    })}</div>
    <Telemetry frames={data[0].frames} comparisonFrames={data[1].frames} selectedTime={time}
      seek={t => seek(indexAtTime(times,t,n => n))}/>
    <div className="table-scroll"><table aria-label="Comparison metrics"><thead><tr><th>Metric</th><th>Run A</th><th>Run B</th></tr></thead><tbody>
      {row('Execution status',pair.map(run => run.status))}
      {row('Parking result',pair.map(outcome))}
      {row('Reason',pair.map(run => run.failure_reason ?? '—'))}
      {row('Initial planning latency',pair.map(run => signal(run.initial_planning_latency_ms,'ms')))}
      {row('Signed speed',samples.map(({frame}) => signal(frame.state.velocity?.[0],'m/s')))}
      {row('Goal distance',samples.map(({frame}) => signal(frame.step?.info?.position_error,'m')))}
      {row('Goal heading error',samples.map(({frame}) => signal(typeof frame.step?.info?.heading_error === 'number' ? frame.step.info.heading_error*180/Math.PI : null,'°')))}
      {row('Obstacle clearance',samples.map(({frame}) => signal(frame.step?.obstacle_clearance_m,'m')))}
    </tbody></table></div>
  </div>;
}