import json
import os
import time

import pytest

pytest.importorskip('fastapi')
pytest.importorskip('httpx')
from api.app import create_app
from api.catalog import Catalog
from fastapi.testclient import TestClient


@pytest.mark.integration
def test_real_bridge_recording_and_reopen(tmp_path):
    catalog = Catalog()
    if not any(s['available'] for s in catalog.list_stacks() if s['id'] == 'hybrid_astar'):
        if os.environ.get('ADAS_REQUIRE_BRIDGE') == '1':
            pytest.fail('Release bridge unavailable')
        pytest.skip('Release bridge unavailable')
    app = create_app(tmp_path, catalog=catalog)
    with TestClient(app, base_url='http://localhost') as client:
        response = client.post('/api/runs', json={'scenario_id': 'empty_perpendicular', 'stack_id': 'hybrid_astar', 'pace': 0})
        assert response.status_code == 202, response.text
        run_id = response.json()['id']
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            row = client.get(f'/api/runs/{run_id}').json()
            if row['status'] in {'completed', 'failed', 'cancelled'}:
                break
            time.sleep(.02)
        assert row['status'] == 'completed', row
        original = client.get(f'/api/runs/{run_id}/trace').content
    with TestClient(create_app(tmp_path), base_url='http://localhost') as client:
        assert client.get(f'/api/runs/{run_id}/trace').content == original
    events = [json.loads(line) for line in original.splitlines()]
    assert any(e['event'] == 'reset' and e['data']['response']['planning_diagnostics']['solution_found'] for e in events)
    frames = [e for e in events if e['event'] == 'step']
    assert len(frames) > 10 and frames[0]['data']['state_after'] != frames[-1]['data']['state_after']
    assert [e['tick'] for e in frames] == list(range(1, len(frames) + 1))