import asyncio
from contextlib import asynccontextmanager
import os
from pathlib import Path
from urllib.parse import urlparse

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from pydantic import BaseModel, ConfigDict, Field
from starlette.middleware.trustedhost import TrustedHostMiddleware
from starlette.staticfiles import StaticFiles

from simulator.adas_stack_catalog import PROJECT_ROOT

from .catalog import Catalog
from .runs import BusyError, RunManager
from .storage import SCHEMA_VERSION, TERMINAL, RunStore

LOCAL = {'localhost', '127.0.0.1'}


def local_origin(origin):
    if origin is None:
        return True
    try:
        parsed = urlparse(origin)
        return parsed.scheme in {'http', 'https'} and parsed.hostname in LOCAL
    except ValueError:
        return False


class Launch(BaseModel):
    model_config = ConfigDict(extra='forbid')
    scenario_id: str
    stack_id: str
    slot: int | None = Field(default=None, ge=0, strict=True)
    pace: float = Field(default=1, ge=0, le=8)


def create_app(root=None, *, catalog=None, runner=None, frontend=None):
    @asynccontextmanager
    async def lifespan(app):
        store = RunStore(Path(root or os.environ.get('ADAS_WORKBENCH_RUNS', PROJECT_ROOT / 'artifacts/workbench')))
        app.state.manager = RunManager(catalog or Catalog(), store, **({'runner': runner} if runner else {}))
        try:
            yield
        finally:
            await asyncio.to_thread(app.state.manager.close)

    app = FastAPI(title='ADASenv Workbench', lifespan=lifespan)
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=sorted(LOCAL))

    @app.middleware('http')
    async def restrict_origin(request, call_next):
        if not local_origin(request.headers.get('origin')):
            return JSONResponse({'detail': 'Local origin required'}, status_code=403)
        return await call_next(request)

    @app.exception_handler(KeyError)
    async def unknown(_, exc):
        return JSONResponse({'detail': f'Unknown catalog entry or run: {exc}'}, status_code=404)

    @app.exception_handler(BusyError)
    async def busy(_, exc):
        return JSONResponse({'detail': str(exc)}, status_code=409)

    @app.exception_handler(ValueError)
    async def invalid(_, exc):
        return JSONResponse({'detail': str(exc)}, status_code=422)

    @app.get('/api/health')
    def health():
        return {'status': 'ok', 'telemetry_schema_version': SCHEMA_VERSION}

    @app.get('/api/scenarios')
    def scenarios(request: Request):
        return request.app.state.manager.catalog.list_scenarios()

    @app.get('/api/scenarios/{scenario_id}')
    def preview(request: Request, scenario_id: str, slot: int | None = None):
        return request.app.state.manager.catalog.preview(scenario_id, slot)

    @app.get('/api/stacks')
    def stacks(request: Request):
        return request.app.state.manager.catalog.list_stacks()

    @app.post('/api/runs', status_code=202)
    def launch(request: Request, spec: Launch):
        return request.app.state.manager.start(**spec.model_dump())

    @app.get('/api/runs')
    def runs(request: Request):
        return request.app.state.manager.list()

    @app.get('/api/runs/{run_id}')
    def run(request: Request, run_id: str):
        return request.app.state.manager.get(run_id)

    @app.post('/api/runs/{run_id}/cancel')
    def cancel(request: Request, run_id: str):
        return request.app.state.manager.cancel(run_id)

    @app.post('/api/runs/{run_id}/pause')
    def pause(request: Request, run_id: str):
        return request.app.state.manager.set_paused(run_id, True)

    @app.post('/api/runs/{run_id}/resume')
    def resume(request: Request, run_id: str):
        return request.app.state.manager.set_paused(run_id, False)

    @app.get('/api/runs/{run_id}/trace')
    def trace(request: Request, run_id: str):
        manager = request.app.state.manager
        if manager.get(run_id)['status'] not in TERMINAL:
            raise HTTPException(409, 'Use the stream while this recording is active')
        path = manager.store.trace(run_id)
        if not path.is_file():
            raise HTTPException(404, 'No trace was written')
        return FileResponse(path, media_type='application/x-ndjson')

    @app.websocket('/api/runs/{run_id}/stream')
    async def stream(socket: WebSocket, run_id: str, offset: int = 0):
        if not local_origin(socket.headers.get('origin')) or offset < 0:
            await socket.close(code=1008)
            return
        manager = socket.app.state.manager
        try:
            await asyncio.to_thread(manager.get, run_id)
        except KeyError:
            await socket.close(code=1008)
            return
        await socket.accept()
        subscribed = asyncio.create_task(socket.receive())
        last_status = None
        try:
            while not subscribed.done():
                row = await asyncio.to_thread(manager.get, run_id)
                batch, offset = await asyncio.to_thread(manager.store.read_batch, run_id, offset)
                if batch:
                    await socket.send_json({'events': batch, 'offset': offset})
                elif row['status'] in TERMINAL:
                    await socket.send_json({'events': [], 'offset': offset, 'run': row})
                    await socket.close()
                    return
                else:
                    if row['status'] != last_status:
                        await socket.send_json({'events': [], 'offset': offset, 'live_status': row['status']})
                        last_status = row['status']
                    await asyncio.wait({subscribed}, timeout=.05)
        except (WebSocketDisconnect, OSError):
            pass
        except (ValueError, UnicodeError):
            await socket.close(code=1008)
        finally:
            subscribed.cancel()
            await asyncio.gather(subscribed, return_exceptions=True)

    dist = Path(frontend or PROJECT_ROOT / 'workbench/dist')
    if dist.is_dir():
        app.mount('/', StaticFiles(directory=dist, html=True), name='workbench')
    else:
        @app.get('/', include_in_schema=False)
        def frontend_missing():
            return JSONResponse({'detail': 'Frontend assets are not built. Run npm install and npm run build in workbench.'},
                                status_code=503)
    return app


app = create_app()