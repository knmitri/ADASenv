import json
from pathlib import Path
import time

import pytest

pytest.importorskip('fastapi')
pytest.importorskip('httpx')
from fastapi.testclient import TestClient

from api.app import create_app
from api.catalog import Catalog
from api.storage import RunStore, TraceWriter


def wait_for(client, run_id):
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        row = client.get(f'/api/runs/{run_id}').json()
        if row['status'] in {'completed', 'failed', 'cancelled'}:
            return row
        time.sleep(.02)
    raise AssertionError('Run did not reach a terminal state')


def test_trace_units_missing_values_and_partial_line(tmp_path):
    store = RunStore(tmp_path)
    row = {'id': '0' * 32, 'scenario_id': 'example'}
    store.directory(row['id']).mkdir()
    with store.trace(row['id']).open('w', encoding='utf-8') as file:
        writer = TraceWriter(file, row)
        writer.write('scene', {'request': {'simulation': {'dt': .05}}})
        writer.write('step', {'step': 0, 'missing': float('nan'), 'zero': 0})
        file.write('{')
    records, offset = store.read_batch(row['id'], 0)
    assert records[1]['tick'] == 1 and records[1]['sim_time_s'] == .05
    assert records[1]['data'] == {'step': 0, 'missing': None, 'zero': 0}
    assert store.read_batch(row['id'], offset) == ([], offset)


def test_catalog_validation_cancel_and_resume(tmp_path, monkeypatch):
    monkeypatch.setattr('api.runs.resolve_adas_executable', lambda _: Path(__file__))

    def fake_episode(args):
        args.event_sink('scene', {'request': {'simulation': {'dt': .05}}})
        for i in range(200):
            args.event_sink('step', {'step': i, 'state_after': {'position': [i, 0]}})
            args.after_tick(i + 1, .05)

    app = create_app(tmp_path, catalog=Catalog(), runner=fake_episode)
    spec = {'scenario_id': 'empty_perpendicular', 'stack_id': 'hybrid_astar'}
    with TestClient(app, base_url='http://localhost') as client:
        assert client.get('/api/health').json()['telemetry_schema_version'] == 1
        assert client.get('/api/scenarios/empty_perpendicular').json()['request']['slots']
        assert client.post('/api/runs', json=dict(spec, slot=999)).status_code == 422
        assert client.post('/api/runs', json=dict(spec, stack_id='unknown')).status_code == 404
        assert client.post('/api/runs', json=spec, headers={'Origin': 'https://example.com'}).status_code == 403
        launch = client.post('/api/runs', json=spec)
        assert launch.status_code == 202
        loc = f"/api/runs/{launch.json()['id']}"
        assert client.post('/api/runs', json=spec).status_code == 409
        with client.websocket_connect('ws://localhost' + loc + '/stream') as ws:
            first = ws.receive_json()
            while not any(e['event'] == 'step' for e in first['events']):
                first = ws.receive_json()
        assert client.post(loc + '/pause').json()['status'] == 'paused'
        trace_file = RunStore(tmp_path).trace(launch.json()['id'])
        time.sleep(.15)  # Allow an already in-flight tick to reach the pause boundary.
        size = trace_file.stat().st_size
        time.sleep(.10)
        assert trace_file.stat().st_size == size
        assert client.post(loc + '/resume').json()['status'] == 'running'
        time.sleep(.12)  # Recording must progress after disconnect.
        assert client.post(loc + '/cancel').status_code == 200
        assert wait_for(client, launch.json()['id'])['status'] == 'cancelled'
        trace = [json.loads(line) for line in client.get(loc + '/trace').text.splitlines()]
        assert trace[-1]['data']['status'] == 'cancelled'
        assert sum(event['event'] == 'step' for event in trace) > 1
        with client.websocket_connect('ws://localhost' + loc + f"/stream?offset={first['offset']}") as ws:
            replay = []
            while 'run' not in (batch := ws.receive_json()):
                replay.extend(batch['events'])
            assert replay == trace[first['events'][-1]['sequence'] + 1:]