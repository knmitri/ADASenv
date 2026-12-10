import json
from pathlib import Path
import re

from simulator.experiment_runner import _strict_jsonable

SCHEMA_VERSION = 1
TERMINAL = {'completed', 'failed', 'cancelled'}


class RunStore:
    def __init__(self, root: Path):
        self.root = root
        root.mkdir(parents=True, exist_ok=True)

    def directory(self, run_id):
        if not re.fullmatch(r'[0-9a-f]{32}', run_id):
            raise KeyError(run_id)
        return self.root / run_id

    def trace(self, run_id):
        return self.directory(run_id) / 'telemetry.jsonl'

    def save(self, data):
        directory = self.directory(data['id'])
        directory.mkdir(exist_ok=True)
        tmp = directory / 'metadata.tmp'
        tmp.write_text(json.dumps(data, allow_nan=False, indent=2), encoding='utf-8')
        tmp.replace(directory / 'metadata.json')

    def get(self, run_id):
        try:
            return json.loads((self.directory(run_id) / 'metadata.json').read_text(encoding='utf-8'))
        except FileNotFoundError as exc:
            raise KeyError(run_id) from exc

    def list(self):
        return sorted((self.get(path.parent.name) for path in self.root.glob('*/metadata.json')
                       if re.fullmatch(r'[0-9a-f]{32}', path.parent.name)), key=lambda row: row['started_at'], reverse=True)

    def read_batch(self, run_id, offset, limit=64):
        records = []
        try:
            with self.trace(run_id).open('rb') as handle:
                handle.seek(offset)
                for _ in range(limit):
                    line = handle.readline()
                    if not line.endswith(b'\n'):
                        break
                    records.append(json.loads(line))
                    offset = handle.tell()
        except FileNotFoundError:
            pass
        return records, offset


class TraceWriter:
    def __init__(self, handle, run):
        self.handle, self.run = handle, run
        self.sequence, self.step, self.dt = 0, 0, None

    def write(self, event, data):
        if event == 'scene':
            self.dt = data['request']['simulation']['dt']
        if event == 'step':
            self.step = data['step'] + 1
        tick = data['step'] if event == 'trajectory_update' else self.step
        row = dict(schema_version=SCHEMA_VERSION, sequence=self.sequence, event=event, run_id=self.run['id'],
                   scenario_id=self.run['scenario_id'], tick=tick,
                   sim_time_s=tick * self.dt if self.dt is not None else None, data=data)
        self.handle.write(json.dumps(_strict_jsonable(row), allow_nan=False, separators=(',', ':')) + '\n')
        self.handle.flush()
        self.sequence += 1