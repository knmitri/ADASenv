"""Prepare two real recordings for the customer demo using an already running Workbench."""

import argparse
import json
import time
from urllib.error import HTTPError, URLError
from urllib.request import ProxyHandler, Request, build_opener


def prepare(port: int, scenario: str, slot: int, stacks: list[str], timeout: float) -> None:
    base = f'http://127.0.0.1:{port}'
    opener = build_opener(ProxyHandler({}))  # Loopback only; do not send demo traffic to a proxy.

    def get(path: str, body: dict | None = None):
        request = Request(base + path, data=json.dumps(body).encode() if body is not None else None,
                          headers={'Content-Type': 'application/json'} if body is not None else {})
        try:
            with opener.open(request, timeout=10) as response:
                return response.read()
        except HTTPError as exc:
            if exc.code == 409 and path == '/api/runs' and body is not None:
                raise RuntimeError('Workbench is busy. Finish or cancel the active run before rehearsing.') from exc
            if exc.code == 503 and path == '/':
                raise RuntimeError('Build the production frontend and restart the API.') from exc
            raise RuntimeError(f'{path}: HTTP {exc.code}') from exc

    def request_json(path: str, body: dict | None = None):
        return json.loads(get(path, body))

    health = request_json('/api/health')
    if health.get('status') != 'ok' or health.get('telemetry_schema_version') != 1:
        raise RuntimeError('Expected a healthy Workbench with telemetry schema 1.')
    if b'id="root"' not in get('/'):
        raise RuntimeError('Expected the production Workbench frontend at /. Build it and restart the API.')
    catalog = {row['id']: row for row in request_json('/api/scenarios')}
    if scenario not in catalog or slot not in catalog[scenario]['slots']:
        raise RuntimeError(f'No scenario/slot in the Workbench catalog: {scenario} / {slot}.')
    available = {row['id']: row for row in request_json('/api/stacks') if row['available']}
    if missing := [stack for stack in stacks if stack not in available]:
        raise RuntimeError(f'Build the Release bridge for these stacks first: {", ".join(missing)}.')

    print(f'Workbench: {base}/\nScenario: {scenario} / Slot {slot}', flush=True)
    for label, stack in zip(('A', 'B'), stacks):
        run = request_json('/api/runs', {'scenario_id': scenario, 'slot': slot, 'stack_id': stack, 'pace': 0})
        run_id = run['id']
        print(f'Preparing Run {label}: {available[stack]["name"]} ({run_id})', flush=True)
        deadline = time.monotonic() + timeout
        while run['status'] not in {'completed', 'failed', 'cancelled'}:
            if time.monotonic() >= deadline:
                raise RuntimeError(f'Run {run_id} is still active; inspect or cancel it in Workbench before retrying.')
            time.sleep(.5)
            run = request_json(f'/api/runs/{run_id}')
        if run['status'] != 'completed':
            raise RuntimeError(f'Run {run_id} {run["status"]}: {run.get("failure_reason") or "no reason reported"}.')

        lines = get(f'/api/runs/{run_id}/trace').split(b'\n')[:-1]
        events = [json.loads(line) for line in lines if line.strip()]
        steps = [e for e in events if e['event'] == 'step']
        if not any(e['event'] == 'scene' for e in events) or not any(
            abs(((e['data']['state_after'].get('velocity') or [0])[0] or 0)) > .05 for e in steps
        ):
            raise RuntimeError(f'Run {run_id} does not contain a scene and observable motion.')
        outcome = {True: 'Parked', False: 'Not parked', None: 'Unknown'}[run['success']]
        reason = f' ({run["failure_reason"]})' if run.get('failure_reason') else ''
        print(f'  Use {run_id[:8]} in Run Explorer | {steps[-1]["sim_time_s"]:.2f} s simulated | '
              f'{len(steps)} steps | {outcome}{reason}', flush=True)
    print('\nOpen Run Explorer. Replay Run A, then select both recordings and click Compare runs.')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8000)
    parser.add_argument('--scenario', default='empty_perpendicular')
    parser.add_argument('--slot', type=int, default=0)
    parser.add_argument('--timeout', type=float, default=60, help='maximum wait per episode, in seconds')
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error('--port must be between 1 and 65535')
    if not 1 <= args.timeout <= 3600:
        parser.error('--timeout must be between 1 and 3600 seconds')
    try:
        prepare(args.port, args.scenario, args.slot, ['hybrid_astar', 'state_lattice'], args.timeout)
    except (RuntimeError, URLError, TimeoutError) as exc:
        parser.exit(1, f'Demo preparation failed: {exc}\n')


if __name__ == '__main__':
    main()