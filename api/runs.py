from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import logging
from threading import Event, RLock
from time import perf_counter
from uuid import uuid4

from simulator.adas_stack_catalog import resolve_adas_executable
from simulator.benchmark import _runner_namespace
from simulator.benchmark_reporting import minimum_clearance
from simulator.experiment_runner import configured_vehicle, run_experiment

from .catalog import simulation_config
from .storage import TERMINAL, TraceWriter

logger = logging.getLogger(__name__)


class BusyError(RuntimeError):
    pass


class Cancelled(RuntimeError):
    pass


class RunManager:
    def __init__(self, catalog, store, runner=run_experiment):
        self.catalog, self.store, self.runner = catalog, store, runner
        self.lock = RLock()
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='adas-run')
        self.active = None
        self.closed = False
        for row in store.list():
            if row['status'] not in TERMINAL:
                store.save(dict(row, status='failed', failure_reason='Workbench shut down before run completed'))

    def get(self, run_id):
        with self.lock:
            return self.store.get(run_id)

    def list(self):
        with self.lock:
            return self.store.list()

    def start(self, scenario_id, stack_id, slot, pace):
        path, _, slot = self.catalog.target(scenario_id, slot)
        stack = self.catalog.stacks[stack_id]
        if not resolve_adas_executable(stack.executable).is_file():
            raise ValueError('Stack executable unavailable. Build the Release C++ bridge first.')
        with self.lock:
            if self.closed or self.active is not None:
                raise BusyError('A simulation is active or the workbench is shutting down')
            row = dict(id=uuid4().hex, scenario_id=scenario_id, stack_id=stack_id, slot=slot,
                       started_at=datetime.now(timezone.utc).isoformat(), status='queued', success=None,
                       failure_reason=None, planner_configuration=None, initial_planning_latency_ms=None,
                       execution_duration_s=None, pace=pace)
            self.store.save(row)
            stop = Event()
            proceed = Event()
            proceed.set()
            self.active = row['id'], stop, proceed
            self.executor.submit(self._run, row.copy(), path, stop, proceed)
            return row

    def cancel(self, run_id):
        with self.lock:
            row = self.get(run_id)
            if self.active is not None and self.active[0] == run_id and row['status'] not in TERMINAL:
                self.active[1].set()
                self.active[2].set()
                row['status'] = 'cancelling'
                self.store.save(row)
            return row

    def set_paused(self, run_id, paused):
        with self.lock:
            row = self.get(run_id)
            if not self.active or self.active[0] != run_id or row['status'] not in {'running', 'paused'}:
                raise BusyError('The run is not executing')
            proceed = self.active[2]
            if paused:
                proceed.clear()
            else:
                proceed.set()
            row['status'] = 'paused' if paused else 'running'
            self.store.save(row)
            return row

    def close(self):
        with self.lock:
            self.closed = True
            if self.active:
                self.active[1].set()
                self.active[2].set()
        self.executor.shutdown(wait=True)

    def _run(self, row, artifact, stop, proceed):
        run_id = row['id']
        result_path = self.store.directory(run_id) / 'result.json'
        started = perf_counter()
        next_tick = started

        def check_cancel():
            if stop.is_set():
                raise Cancelled('Run cancelled')

        def after_tick(_, dt):
            nonlocal next_tick
            if not proceed.is_set():
                proceed.wait()
                next_tick = perf_counter()
            check_cancel()
            if row['pace']:
                next_tick = max(perf_counter(), next_tick + dt / row['pace'])
                stop.wait(max(0, next_tick - perf_counter()))
            check_cancel()

        try:
            with self.store.trace(run_id).open('x', encoding='utf-8', newline='\n') as handle:
                writer = TraceWriter(handle, row)
                polygons = []
                vehicle = configured_vehicle()

                def emit(event, data):
                    nonlocal next_tick
                    if event == 'scene':
                        polygons.extend(obj['polygon'] for obj in data.get('obstacles', []))
                    if event == 'step' and polygons:
                        state = data['state_after']
                        data['obstacle_clearance_m'] = minimum_clearance([{
                            'x': state['position'][0], 'y': state['position'][1], 'heading': state['heading'],
                        }], vehicle, polygons)
                    writer.write(event, data)
                    if event == 'reset':
                        next_tick = perf_counter()
                        diagnostics = data['response'].get('planning_diagnostics', {})
                        with self.lock:
                            row.update(initial_planning_latency_ms=diagnostics.get('planning_time_ms'),
                                       planner_configuration=diagnostics.get('planner_configuration'))
                            self.store.save(dict(row, status=self.get(run_id)['status']))
                    check_cancel()

                with self.lock:
                    check_status = 'cancelling' if stop.is_set() else 'running'
                    self.store.save(dict(row, status=check_status))
                writer.write('lifecycle', {'status': check_status})
                try:
                    check_cancel()
                    args = _runner_namespace(planner_id=row['stack_id'], catalog_path=self.catalog.stack_catalog,
                        artifact=artifact, result_path=result_path, max_steps=None, accept_timeout=8, socket_timeout=8)
                    args.slots, args.benchmark_config = [row['slot']], simulation_config()
                    args.event_sink, args.after_tick = emit, after_tick
                    self.runner(args)
                    result = json.loads(result_path.read_text(encoding='utf-8'))
                    reason = None if result['success'] else ('collision' if result['collision_occurred'] else
                        'episode_limit' if result['timed_out'] else 'not_parked')
                    row.update(status='completed', success=result['success'], failure_reason=reason,
                               execution_duration_s=result.get('episode_wall_clock_seconds'))
                except Exception as exc:
                    if not stop.is_set():
                        logger.exception('Run %s failed', run_id)
                    row.update(status='cancelled' if stop.is_set() else 'failed',
                               failure_reason='Run cancelled' if stop.is_set() else str(exc))
                writer.write('lifecycle', {'status': row['status'], 'failure_reason': row['failure_reason']})
        except Exception as exc:
            logger.exception('Could not write run %s', run_id)
            row.update(status='failed', failure_reason=str(exc))
        finally:
            row['worker_wall_time_s'] = perf_counter() - started
            with self.lock:
                try:
                    self.store.save(row)
                finally:
                    self.active = None