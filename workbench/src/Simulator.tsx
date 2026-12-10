import { useEffect, useRef, useState } from 'react';
import { Application, Graphics, Text } from 'pixi.js';
import { fit, footprint, project, unproject, type Camera, type Frame, type Point, type Scene, type State, type Waypoint } from './model';

const layers = { grid: 'Grid & axes', initial: 'Initial plan', active: 'Active plan', trail: 'Driven trail', footprints: 'Pose footprints' };
type SharedView = { camera?: Camera; fitSize?: Point; change: (camera?: Camera) => void; measure: (size: Point) => void };
type Props = { scene?: Scene; frame?: Frame; trail: Frame[]; initial: Waypoint[]; color: number; sharedView?: SharedView };

export function Simulator(props: Props) {
  const host = useRef<HTMLDivElement>(null);
  const redraw = useRef(() => {});
  const reset = useRef(() => {});
  const latest = useRef(props);
  latest.current = props;
  const [visible, setVisible] = useState({ grid: true, initial: true, active: true, trail: true, footprints: true });
  const visibility = useRef(visible);
  visibility.current = visible;
  const [error, setError] = useState('');
  const [cursor, setCursor] = useState('—');
  const scene = props.scene;

  useEffect(() => {
    const node = host.current!;
    const app = new Application();
    let disposed = false;
    let clean = () => {};
    void app.init({ background: '#0c141f', antialias: true, resizeTo: node, autoDensity: true,
      resolution: Math.min(devicePixelRatio, 2), preference: 'webgl' }).then(() => {
      if (disposed) { app.destroy(true, { children: true }); return; }
      node.appendChild(app.canvas);
      const graphics = new Graphics();
      const label = new Text({ text: '', style: { fill: '#8fa5bc', fontSize: 11, fontFamily: 'monospace' } });
      app.stage.addChild(graphics, label);
      app.stop();
      let view: Camera = { x: 0, y: 0, scale: 20 };
      let autoFit = true;
      let drag: Point | undefined;
      const p = (point: Point) => project(point, view);
      const line = (points: Point[], color: number, width = 1, alpha = 1) => {
        if (points.length < 2) return;
        graphics.moveTo(...p(points[0]));
        for (const point of points.slice(1)) graphics.lineTo(...p(point));
        graphics.stroke({ color, width, alpha });
      };
      const polygon = (points: Point[], color: number, alpha: number, outline = color) => {
        if (points.length < 3) return;
        graphics.poly(points.flatMap(p)).fill({ color, alpha }).stroke({ color: outline, width: 1.4 });
      };
      const draw = () => {
        const { scene, frame, initial, trail, color, sharedView } = latest.current;
        const v = visibility.current;
        const { width, height } = app.screen;
        graphics.clear();
        label.text = '';
        if (!scene) { app.render(); return; }
        if (sharedView) {
          const [w,h] = sharedView.fitSize ?? [width,height];
          const centered = sharedView.camera ?? fit(scene,w,h);
          view = sharedView.camera
            ? { ...centered, x:centered.x+width/2, y:centered.y+height/2 }
            : { ...centered, x:centered.x+(width-w)/2, y:centered.y+(height-h)/2 };
        } else if (autoFit) view = fit(scene, width, height);
        const { simulation: bounds, vehicle, initial_state: start, goal, goal_slot_index } = scene.request;
        if (v.grid) {
          const [xmin, ymax] = unproject([0, 0], view), [xmax, ymin] = unproject([width, height], view);
          const spacing = [0.2, 0.5, 1, 2, 5, 10, 25, 50, 100].find(s => s * view.scale >= 28) ?? 200;
          for (let x = Math.ceil(xmin/spacing)*spacing; x < xmax; x += spacing) line([[x,ymin],[x,ymax]], 0x203044);
          for (let y = Math.ceil(ymin/spacing)*spacing; y < ymax; y += spacing) line([[xmin,y],[xmax,y]], 0x203044);
          line([[xmin,0],[xmax,0]], 0x546d88);
          line([[0,ymin],[0,ymax]], 0x546d88);
          label.text = `${spacing} m grid  /  +X →  +Y ↑`;
          label.position.set(13, height - 23);
        }
        line([[bounds.world_min_x,bounds.world_min_y],[bounds.world_max_x,bounds.world_min_y],
          [bounds.world_max_x,bounds.world_max_y],[bounds.world_min_x,bounds.world_max_y],
          [bounds.world_min_x,bounds.world_min_y]], 0x51637a, 1.25);
        for (const slot of scene.request.slots) {
          const target = slot.index === goal_slot_index;
          polygon(slot.corners, target ? 0x4fe0a4 : 0x557597, target ? .16 : .055, target ? 0x4fe0a4 : 0x4a6179);
        }
        for (const obstacle of scene.obstacles) polygon(obstacle.polygon, 0x465269, .9, 0x8c9ab4);
        const marker = (state: State, col: number) => {
          graphics.circle(...p(state.position), 4).fill(col);
          line([state.position, [state.position[0] + Math.cos(state.heading)*.72,
            state.position[1] + Math.sin(state.heading)*.72]], col, 2);
        };
        const goalState = { position: [goal[0],goal[1]] as Point, heading: goal[2] };
        marker(start, 0x9caec2); marker(goalState, 0x4fe0a4);
        if (v.footprints) {
          polygon(footprint(start, vehicle), 0x8ca1b6, .07);
          polygon(footprint(goalState, vehicle), 0x4fe0a4, .06);
        }
        const xy = (q: Waypoint): Point => [q.x,q.y];
        if (v.initial) line(initial.map(xy), 0x90a7c7, 1.4, .65);
        if (v.active) {
          const plan = frame?.plan ?? initial;
          for (let i=1; i<plan.length; i++) line([xy(plan[i-1]),xy(plan[i])], plan[i].direction === -1 ? 0xf6a95d : color, 2.4);
          for (const point of plan) if (point.gear_change) graphics.circle(...p(xy(point)), 4.5).fill(0xffd57a);
        }
        if (v.trail) line(trail.map(q => q.state.position), 0x60efcf, 2, .9);
        const state = frame?.state ?? start;
        const contact = frame?.step?.info?.collision;
        polygon(footprint(state, vehicle), contact ? 0xff6d82 : 0x8af5df, .35);
        marker(state, contact ? 0xff6d82 : 0x96ffe9);
        app.render();
      };
      redraw.current = draw;
      reset.current = () => {
        if (latest.current.sharedView) latest.current.sharedView.change();
        else { autoFit = true; draw(); }
      };
      const applyView = (next: Camera) => {
        const shared = latest.current.sharedView;
        if (shared) shared.change({ ...next, x:next.x-app.screen.width/2, y:next.y-app.screen.height/2 });
        else { autoFit = false; view = next; draw(); }
      };
      const point = (e: MouseEvent): Point => { const r = node.getBoundingClientRect(); return [e.clientX-r.left,e.clientY-r.top]; };
      const wheel = (e: WheelEvent) => {
        e.preventDefault();
        const at = point(e), world = unproject(at, view);
        const scale = Math.min(280, Math.max(2, view.scale*Math.exp(-e.deltaY*.0015)));
        applyView({ x: at[0]-world[0]*scale, y: at[1]+world[1]*scale, scale });
      };
      const down = (e: PointerEvent) => { if (e.button !== 0) return; node.setPointerCapture(e.pointerId); drag = point(e); };
      const move = (e: PointerEvent) => {
        const at = point(e);
        if (drag) { applyView({ ...view, x:view.x+at[0]-drag[0], y:view.y+at[1]-drag[1] }); drag=at; }
        setCursor(unproject(at, view).map(n => n.toFixed(2)).join(', '));
      };
      const up = () => { drag = undefined; };
      const resized = () => {
        app.resize();
        latest.current.sharedView?.measure([app.screen.width,app.screen.height]);
        draw();
      };
      const resize = new ResizeObserver(resized);
      resize.observe(node);
      node.addEventListener('wheel', wheel, { passive:false }); node.addEventListener('pointerdown', down);
      node.addEventListener('pointermove', move); node.addEventListener('pointerup', up); node.addEventListener('pointercancel', up);
      clean = () => {
        resize.disconnect();
        node.removeEventListener('wheel', wheel); node.removeEventListener('pointerdown', down);
        node.removeEventListener('pointermove', move); node.removeEventListener('pointerup', up); node.removeEventListener('pointercancel', up);
        app.destroy(true, { children: true });
      };
      resized();
    }).catch(err => { if (!disposed) setError(`Renderer unavailable: ${String(err)}`); });
    return () => { disposed = true; redraw.current = reset.current = () => {}; clean(); };
  }, []);
  useEffect(() => { reset.current(); }, [scene]);
  useEffect(() => { redraw.current(); }, [props, visible]);

  return <section className="surface scene">
    <div className="toolbar"><span className="eyebrow">TOP VIEW <i> / </i> WORLD FRAME</span><div className="spacer" />
      <details className="layers"><summary>Layers</summary><div>{Object.entries(layers).map(([key,label]) => {
        const k = key as keyof typeof layers;
        return <label key={k}><input type="checkbox" checked={visible[k]} onChange={event => setVisible({ ...visible,[k]:event.target.checked })}/>{label}</label>;
      })}</div></details><button onClick={() => reset.current()}>Fit scene</button></div>
    <div className="view"><div className="canvas" ref={host} aria-label="Parking lot simulator" />
      {error && <div className="canvas-notice">{error}</div>}{!scene && !error && <div className="canvas-notice">Waiting for scene geometry</div>}</div>
    <div className="map-footer"><span><b className="cyan">●</b> Driven</span><span><b style={{color:`#${props.color.toString(16).padStart(6,'0')}`}}>●</b> Forward</span>
      <span><b className="amber">●</b> Reverse</span><span>◇ Gear change</span><span className="spacer"/><span>XY {cursor} m</span></div>
  </section>;
}