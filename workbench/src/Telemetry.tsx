import { useEffect, useRef, useState } from 'react';
import * as echarts from 'echarts';
import type { Frame } from './model';

const deg = (n: number | undefined) => typeof n === 'number' ? n * 180/Math.PI : null;
const groups = {
  Velocity: { unit: 'm/s', series: {'Actual': (f: Frame) => f.state.velocity?.[0]} },
  Steering: { unit: '°', series: {'Requested': (f: Frame) => deg(f.step?.command?.requested?.front_mid_axle_steering_angle_rad),
    'Limited input': (f: Frame) => deg(f.step?.command?.applied_steering_rad), 'Actual angle': (f: Frame) => deg(f.state.steering_angle)} },
  Acceleration: { unit: 'm/s²', series: {'Requested': (f: Frame) => f.step?.command?.requested?.longitudinal_acceleration_mps2,
    'Limited input': (f: Frame) => f.step?.command?.applied_acceleration_mps2, 'Achieved Δv/Δt': (f: Frame) => f.step?.achieved_acceleration_mps2} },
  Position: { unit: 'm', series: {'Cross-track': (f: Frame) => f.step?.command?.requested?.command_diagnostics?.cross_track_error_m,
    'Goal distance': (f: Frame) => f.step?.info?.position_error, 'Obstacle clearance': (f: Frame) => f.step?.obstacle_clearance_m} },
  Heading: { unit: '°', series: {'Goal heading error': (f: Frame) => deg(f.step?.info?.heading_error)} },
  Latency: { unit: 'ms', series: {'Command round trip': (f: Frame) => f.step?.command_latency_ms} },
};
const comparisonGroups = {
  Velocity: groups.Velocity,
  'Goal distance': { unit:'m', series:{'Goal distance':groups.Position.series['Goal distance']} },
  'Goal heading error': groups.Heading,
  Clearance: { unit:'m', series:{'Obstacle clearance':groups.Position.series['Obstacle clearance']} },
};
type SignalGroup = { unit: string; series: Record<string, (frame: Frame) => number | null | undefined> };

export const reading = (value: unknown, digits = 2) => typeof value === 'number' && Number.isFinite(value) ? value.toFixed(digits) : '—';

export function Telemetry({ frames, selected, seek, comparisonFrames, selectedTime = selected?.time }: {
  frames: Frame[]; selected?: Frame; seek: (time: number) => void; comparisonFrames?: Frame[]; selectedTime?: number;
}) {
  const [mode,setMode] = useState('Velocity');
  const available: Record<string, SignalGroup> = comparisonFrames ? comparisonGroups : groups;
  const host = useRef<HTMLDivElement>(null);
  const plot = useRef<echarts.ECharts | null>(null);
  const onSeek = useRef(seek); onSeek.current = seek;
  useEffect(() => {
    const node = host.current!;
    const chart = echarts.init(node, 'dark', { renderer: 'canvas' });
    plot.current = chart;
    const observer = new ResizeObserver(() => chart.resize()); observer.observe(node);
    chart.getZr().on('click', event => {
      if (!chart.containPixel({ gridIndex: 0 }, [event.offsetX,event.offsetY])) return;
      const time = chart.convertFromPixel({ xAxisIndex:0 }, event.offsetX);
      if (typeof time === 'number' && Number.isFinite(time)) onSeek.current(time);
    });
    return () => { observer.disconnect(); chart.dispose(); plot.current = null; };
  }, []);
  useEffect(() => {
    const config = available[mode] ?? available.Velocity;
    const makeSeries = (name: string, value: (f: Frame) => number | null | undefined, samples: Frame[]): echarts.SeriesOption => ({
      type:'line', name, showSymbol:false, connectNulls:false, animation:false,
      data: samples.map(f => [f.time,value(f) ?? null]),
    });
    const series = Object.entries(config.series).flatMap(([name,value]) => comparisonFrames
      ? [makeSeries(`Run A · ${name}`,value,frames),makeSeries(`Run B · ${name}`,value,comparisonFrames)]
      : [makeSeries(name,value,frames)]);
    let lastDirection = 0;
    const markers: { xAxis: number; lineStyle: {color: string} }[] = [];
    for (const f of comparisonFrames ? [] : frames) {
      const velocity = f.state.velocity?.[0];
      const direction = typeof velocity === 'number' && Math.abs(velocity) > .05 ? Math.sign(velocity) : 0;
      if (f.step?.info?.collision) markers.push({xAxis:f.time,lineStyle:{color:'#ff6d82'}});
      else if (f.step?.command?.requested?.command_diagnostics?.replanned) markers.push({xAxis:f.time,lineStyle:{color:'#83abfc'}});
      else if (direction && lastDirection && direction !== lastDirection) markers.push({xAxis:f.time,lineStyle:{color:'#f9b979'}});
      if (direction) lastDirection = direction;
    }
    if (!comparisonFrames) series.push({ type:'line', name:'Events', data:[], markLine:{ silent:true, symbol:'none', label:{show:false},
      lineStyle:{opacity:.55}, data:markers } });
    plot.current?.setOption({ backgroundColor:'transparent', animation:false,
      color:comparisonFrames ? ['#79aaff','#c795ff'] : ['#76e5d4','#83abfc','#f0b575'], legend:{ top:0 }, tooltip:{trigger:'axis'},
      grid:{left:60,right:20,bottom:29,top:32}, xAxis:{ type:'value', min:0, name:'s', nameLocation:'end', nameGap:3 },
      yAxis:{type:'value', name:config.unit, splitLine:{lineStyle:{color:'#23344a'}}}, series }, { notMerge: true });
  }, [frames,mode,comparisonFrames,available]);
  useEffect(() => {
    const chart = plot.current;
    if (chart && selectedTime !== undefined) chart.dispatchAction({type:'updateAxisPointer', x:chart.convertToPixel({xAxisIndex:0},selectedTime),
      y:50, axesInfo:[{axisDim:'x',axisIndex:0,value:selectedTime}]});
  }, [frames,mode,comparisonFrames,selectedTime]);
  return <section className="surface telemetry"><div className="toolbar"><span className="eyebrow">{comparisonFrames?'PAIRED TELEMETRY':'ENGINEERING TELEMETRY'}</span>
    <span className="spacer"/><select aria-label="Signal group" value={mode} onChange={e => setMode(e.target.value)}>
      {Object.keys(available).map(name => <option key={name}>{name}</option>)}</select></div>
    <div className="plot" ref={host} aria-label="Plot against simulation time"/><div className="hint">{comparisonFrames
      ? 'Click to seek · gaps: unavailable · chart lines stop at the last recorded sample'
      : 'Click to seek · red: contact · blue: replan · amber: motion direction change (measured speed) · gaps: unavailable'}</div></section>;
}