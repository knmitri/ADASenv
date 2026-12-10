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

export const reading = (value: unknown, digits = 2) => typeof value === 'number' && Number.isFinite(value) ? value.toFixed(digits) : '—';

export function Telemetry({ frames, selected, seek }: { frames: Frame[]; selected?: Frame; seek: (time: number) => void }) {
  const [mode,setMode] = useState<keyof typeof groups>('Velocity');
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
    const config = groups[mode];
    const series: echarts.SeriesOption[] = Object.entries(config.series).map(([name,value]) => ({
      type:'line', name, showSymbol:false, connectNulls:false, animation:false,
      data: frames.map(f => [f.time,value(f) ?? null]),
    }));
    let lastDirection = 0;
    const markers: { xAxis: number; lineStyle: {color: string} }[] = [];
    for (const f of frames) {
      const velocity = f.state.velocity?.[0];
      const direction = typeof velocity === 'number' && Math.abs(velocity) > .05 ? Math.sign(velocity) : 0;
      if (f.step?.info?.collision) markers.push({xAxis:f.time,lineStyle:{color:'#ff6d82'}});
      else if (f.step?.command?.requested?.command_diagnostics?.replanned) markers.push({xAxis:f.time,lineStyle:{color:'#83abfc'}});
      else if (direction && lastDirection && direction !== lastDirection) markers.push({xAxis:f.time,lineStyle:{color:'#f9b979'}});
      if (direction) lastDirection = direction;
    }
    series.push({ type:'line', name:'Events', data:[], markLine:{ silent:true, symbol:'none', label:{show:false},
      lineStyle:{opacity:.55}, data:markers } });
    plot.current?.setOption({ backgroundColor:'transparent', animation:false,
      color:['#76e5d4','#83abfc','#f0b575'], legend:{ top:0 }, tooltip:{trigger:'axis'},
      grid:{left:60,right:20,bottom:29,top:32}, xAxis:{ type:'value', min:0, name:'s', nameLocation:'end', nameGap:3 },
      yAxis:{type:'value', name:config.unit, splitLine:{lineStyle:{color:'#23344a'}}}, series }, { notMerge: true });
  }, [frames,mode]);
  useEffect(() => {
    if (selected) plot.current?.dispatchAction({type:'updateAxisPointer', x:plot.current.convertToPixel({xAxisIndex:0},selected.time),
      y:50, axesInfo:[{axisDim:'x',axisIndex:0,value:selected.time}]});
  }, [frames,mode,selected]);
  return <section className="surface telemetry"><div className="toolbar"><span className="eyebrow">ENGINEERING TELEMETRY</span>
    <span className="spacer"/><select aria-label="Signal group" value={mode} onChange={e => setMode(e.target.value as keyof typeof groups)}>
      {Object.keys(groups).map(name => <option key={name}>{name}</option>)}</select></div>
    <div className="plot" ref={host} aria-label="Plot against simulation time"/><div className="hint">Click to seek · red: contact · blue: replan · amber: motion direction change (measured speed) · gaps: unavailable</div></section>;
}