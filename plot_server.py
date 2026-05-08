"""plot_server.py — FastAPI web server replacing Node.js web-server.js + OSC server.

Architecture:
    Browser ←─WebSocket──→ plot_server.py
    Browser ←─HTTP REST──→ plot_server.py
    plot_server.py ──────→ DrawEngine ──→ EBB (serial)
    plot_server.py ──────→ svg_parser, stroke_optimizer, motion_planner

Endpoints:
    POST /api/upload         – upload SVG file
    POST /api/bbox           – compute bounding box + warnings
    POST /api/preview        – fast preview strokes (2mm min_dist)
    POST /api/draw           – start drawing (async, background)
    POST /api/draw/stop      – cancel drawing
    POST /api/move           – jog pen to position (pen up)
    POST /api/pen            – set pen height / delay buffer / state
    GET  /api/status         – current status JSON
    WS   /ws                 – real-time log + draw progress

Static:
    GET / → public/index.html (and other static files)

Run:
    .venv/bin/uvicorn plot_server:app --host 127.0.0.1 --port 3000 --reload
"""

import asyncio
import glob
import json
import logging
import os
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Optional

from fastapi import FastAPI, File, Form, HTTPException, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse
from fastapi.responses import FileResponse
from pydantic import BaseModel

from draw_engine import DrawEngine
from ebb import EBB
from plotter import Plotter
from svg_parser import PAPER_SIZES, compute_bbox, parse_svg
from stroke_optimizer import optimize_strokes

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)
logger = logging.getLogger(__name__)

# ─── Config ───────────────────────────────────────────────────────────────────

SERIAL_BAUDRATE = 9600
SERIAL_TIMEOUT  = 1.0
WEB_PORT        = int(os.environ.get('WEB_PORT', '3000'))
DEFAULT_SPEED   = 80.0     # mm/s
DEFAULT_MAX_ACCEL = 500.0  # mm/s²
DEFAULT_MERGE_THRESHOLD_MM = 1.5


def _find_serial_port(preferred: str = '') -> Optional[str]:
    """Resolve serial port.
    Priority: saved config → auto-detect /dev/tty.usbmodem* → None.
    """
    # 1. Config-specified port
    if preferred:
        if Path(preferred).exists():
            logger.info("Using configured serial port: %s", preferred)
            return preferred
        logger.warning("Configured port %s not found, falling back to auto-detect", preferred)
    # 2. Auto-detect
    candidates = sorted(glob.glob('/dev/tty.usbmodem*'))
    if candidates:
        logger.info("Auto-detected serial port: %s", candidates[0])
        return candidates[0]
    # 3. Nothing found
    logger.error("No serial port found (config: %r, usbmodem: none)", preferred)
    return None


# ─── App state ────────────────────────────────────────────────────────────────

_DATA_DIR = Path(__file__).parent / 'data'
_DATA_DIR.mkdir(exist_ok=True)
_SVG_CACHE_PATH    = str(_DATA_DIR / 'upload.svg')
_PARAMS_CACHE_PATH = str(_DATA_DIR / 'params.json')

DEFAULT_UI_PARAMS = {
    'paper': 'a3',
    'margin': 20.0,
    'speed': DEFAULT_SPEED,
    'max_accel': DEFAULT_MAX_ACCEL,
    'merge_threshold': DEFAULT_MERGE_THRESHOLD_MM,
    'no_optimize': False,
    'no_merge': False,
    # Pen positions (mm from top of travel; 0=pen fully lifted, PEN_TRAVEL_MM=fully down)
    'pen_up_mm': 1.0,
    'pen_down_mm': 3.5,
    'pen_delay_buffer_ms': 50,
    # Serial port (empty = auto-detect)
    'serial_port': '',
}


class AppState:
    def __init__(self):
        self.ebb: Optional[EBB] = None
        self.plotter: Optional[Plotter] = None
        self.engine: Optional[DrawEngine] = None
        self.svg_string: Optional[str] = None
        self.svg_path: Optional[str] = None
        self.draw_task: Optional[asyncio.Task] = None
        self.cancel_event = asyncio.Event()
        self.draw_active = False
        self.ws_clients: list[WebSocket] = []
        self.ebb_connected = False
        self.ebb_port: str = ''        # resolved port path (empty if not found)
        self.ebb_error: str = ''       # human-readable error (empty if OK)
        self.ui_params: dict = dict(DEFAULT_UI_PARAMS)

    def reset_cancel(self):
        self.cancel_event = asyncio.Event()

    def save_params(self):
        try:
            with open(_PARAMS_CACHE_PATH, 'w') as f:
                json.dump(self.ui_params, f)
        except OSError:
            pass

    def load_params(self):
        try:
            with open(_PARAMS_CACHE_PATH) as f:
                saved = json.load(f)
            self.ui_params.update(saved)
        except (OSError, json.JSONDecodeError):
            pass


state = AppState()


# ─── Lifespan ─────────────────────────────────────────────────────────────────

@asynccontextmanager
async def lifespan(app: FastAPI):
    # Restore cached SVG and params
    state.load_params()
    svg_cache = Path(_SVG_CACHE_PATH)
    if svg_cache.exists():
        state.svg_string = svg_cache.read_text()
        state.svg_path = str(svg_cache)
        logger.info("Restored cached SVG (%d bytes)", len(state.svg_string))

    # Startup: connect to EBB
    port = _find_serial_port(state.ui_params.get('serial_port', ''))
    if port is None:
        state.ebb_connected = False
        state.ebb_port = ''
        state.ebb_error = 'device not found'
        logger.error("No serial device found — running in mock mode")
    else:
        state.ebb = EBB(port, SERIAL_BAUDRATE, SERIAL_TIMEOUT)
        try:
            state.ebb.connect()
            state.ebb.enable_motors()
            # Apply saved (or default) pen config to EBB before first SP command
            p = state.ui_params
            state.ebb.pen_delay_buffer_ms = int(p['pen_delay_buffer_ms'])
            state.ebb.set_pen_positions(p['pen_down_mm'], p['pen_up_mm'])
            state.ebb.pen_up()
            state.plotter = Plotter(state.ebb)
            state.plotter.motors_enabled = True  # enable_motors() was called above
            state.plotter.start()
            # Apply saved speed to plotter
            state.plotter.enqueue_speed(p['speed'])
            state.engine = DrawEngine(state.ebb, p['max_accel'])
            state.ebb_connected = True
            state.ebb_port = port
            state.ebb_error = ''
            logger.info("EBB connected on %s", port)
        except Exception as e:
            logger.error("EBB connection failed: %s — running in mock mode", e)
            state.ebb_connected = False
            state.ebb_port = port
            state.ebb_error = str(e)

    yield

    # Shutdown
    if state.draw_task and not state.draw_task.done():
        state.cancel_event.set()
        try:
            await asyncio.wait_for(state.draw_task, timeout=3.0)
        except asyncio.TimeoutError:
            state.draw_task.cancel()

    if state.plotter:
        state.plotter.stop()
    if state.ebb_connected and state.ebb:
        try:
            state.ebb.pen_up()
            state.ebb.disable_motors()
            state.ebb.disconnect()
        except Exception:
            pass


app = FastAPI(lifespan=lifespan)


# ─── WebSocket broadcast ──────────────────────────────────────────────────────

async def broadcast(msg: dict):
    dead = []
    for ws in state.ws_clients:
        try:
            await ws.send_text(json.dumps(msg))
        except Exception:
            dead.append(ws)
    for ws in dead:
        state.ws_clients.remove(ws)


def broadcast_sync(msg: dict):
    """Fire-and-forget broadcast from sync context."""
    try:
        loop = asyncio.get_event_loop()
        if loop.is_running():
            asyncio.ensure_future(broadcast(msg))
    except RuntimeError:
        pass


# ─── WebSocket endpoint ───────────────────────────────────────────────────────

@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws.accept()
    state.ws_clients.append(ws)
    try:
        # Send current status on connect
        await ws.send_text(json.dumps(_status_dict()))
        while True:
            # Keep alive; clients can send pings
            data = await ws.receive_text()
    except WebSocketDisconnect:
        pass
    finally:
        if ws in state.ws_clients:
            state.ws_clients.remove(ws)


# ─── Request / response models ────────────────────────────────────────────────

class ParseOptions(BaseModel):
    paper: Optional[str] = None
    width: Optional[float] = None
    height: Optional[float] = None
    margin: float = 0.0
    margin_x: Optional[float] = None
    margin_y: Optional[float] = None
    no_min_dist: bool = False

    def to_svg_opts(self, min_dist_override: Optional[float] = None):
        paper = PAPER_SIZES.get(self.paper.lower()) if self.paper else None
        target_w = self.width or (paper['w'] if paper else None)
        target_h = self.height or (paper['h'] if paper else None)
        mx = self.margin_x if self.margin_x is not None else self.margin
        my = self.margin_y if self.margin_y is not None else self.margin
        opts = {
            'target_w': target_w,
            'target_h': target_h,
            'ml': mx, 'mr': mx,
            'mt': my, 'mb': my,
        }
        if min_dist_override is not None:
            opts['min_dist'] = min_dist_override
        elif self.no_min_dist:
            opts['min_dist'] = 0.0
        return opts, paper


class DrawOptions(ParseOptions):
    speed: float = DEFAULT_SPEED
    max_accel: float = DEFAULT_MAX_ACCEL
    merge_threshold: float = DEFAULT_MERGE_THRESHOLD_MM
    no_optimize: bool = False
    no_merge: bool = False
    resume: bool = False


class MoveRequest(BaseModel):
    x: float
    y: float


class PenRequest(BaseModel):
    up: Optional[float] = None        # pen-up position from top of travel (mm)
    down: Optional[float] = None      # pen-down position from top of travel (mm)
    delay_buffer: Optional[int] = None
    state: Optional[int] = None


class ParamsRequest(BaseModel):
    speed: Optional[float] = None
    max_accel: Optional[float] = None
    merge_threshold: Optional[float] = None
    no_optimize: Optional[bool] = None
    no_merge: Optional[bool] = None
    paper: Optional[str] = None
    margin: Optional[float] = None
    serial_port: Optional[str] = None


# ─── Helpers ──────────────────────────────────────────────────────────────────

def _require_svg():
    if not state.svg_string:
        raise HTTPException(400, "No SVG loaded")


def _status_dict():
    plotter_status = state.plotter.get_status() if state.plotter else {}
    return {
        'type': 'status',
        'ebb_connected': state.ebb_connected,
        'ebb_port': state.ebb_port,
        'ebb_error': state.ebb_error,
        'drawing': state.draw_active,
        'has_svg': bool(state.svg_string),
        'svg_name': Path(state.svg_path).name if state.svg_path else None,
        'ui_params': state.ui_params,
        **plotter_status,
    }


def _load_progress():
    if state.svg_path:
        p = state.svg_path + '.progress'
        try:
            return int(Path(p).read_text().strip())
        except Exception:
            pass
    return 0


# ─── API Routes ───────────────────────────────────────────────────────────────

@app.post("/api/upload")
async def upload(svg: UploadFile = File(...)):
    content = await svg.read()
    state.svg_string = content.decode('utf-8')
    state.svg_path = _SVG_CACHE_PATH
    Path(state.svg_path).write_text(state.svg_string)
    # clear stale progress
    Path(state.svg_path + '.progress').unlink(missing_ok=True)
    return {'ok': True, 'name': svg.filename, 'size': len(state.svg_string)}


@app.post("/api/bbox")
async def bbox(opts: ParseOptions):
    _require_svg()
    parse_opts, paper = opts.to_svg_opts()
    strokes, warnings = parse_svg(state.svg_string, parse_opts)
    if not strokes:
        raise HTTPException(400, "No drawable elements found")
    bb = compute_bbox(strokes)
    return {'ok': True, 'bbox': bb, 'stroke_count': len(strokes), 'warnings': warnings}


@app.post("/api/preview")
async def preview(opts: ParseOptions):
    _require_svg()
    parse_opts, paper = opts.to_svg_opts(min_dist_override=2.0)
    strokes, _ = parse_svg(state.svg_string, parse_opts)
    # Persist layout params
    state.ui_params.update({k: v for k, v in {
        'paper': opts.paper, 'margin': opts.margin,
    }.items() if v is not None})
    state.save_params()
    paper_info = paper or PAPER_SIZES.get('a3')

    # Compact format: [[x, y, x, y, ...], ...]
    compact = []
    for s in strokes:
        row = []
        for p in s:
            row.append(round(p['x'], 1))
            row.append(round(p['y'], 1))
        compact.append(row)

    return {'ok': True, 'paper': paper_info, 'strokes': compact, 'stroke_count': len(strokes)}


@app.post("/api/draw")
async def draw(opts: DrawOptions):
    _require_svg()
    if state.draw_active:
        raise HTTPException(409, "Already drawing")

    parse_opts, paper = opts.to_svg_opts()
    strokes, _ = parse_svg(state.svg_string, parse_opts)
    if not strokes:
        raise HTTPException(400, "No drawable elements found")

    start_from = _load_progress() if opts.resume else 0

    # Optimize
    optimized = optimize_strokes(
        strokes,
        merge_threshold_mm=opts.merge_threshold,
        do_order=not opts.no_optimize,
        do_merge=not opts.no_merge,
    )

    # Persist UI params
    state.ui_params.update({
        'paper': opts.paper,
        'margin': opts.margin,
        'speed': opts.speed,
        'max_accel': opts.max_accel,
        'merge_threshold': opts.merge_threshold,
        'no_optimize': opts.no_optimize,
        'no_merge': opts.no_merge,
    })
    state.save_params()

    state.reset_cancel()
    state.draw_active = True

    async def _run():
        try:
            await broadcast({'type': 'draw', 'active': True,
                             'total': len(optimized), 'current': start_from})

            async def on_progress(current, total):
                await broadcast({'type': 'draw', 'active': True,
                                 'current': current, 'total': total})

            if state.engine and state.ebb_connected:
                start_x = state.plotter.x if state.plotter else 0.0
                start_y = state.plotter.y if state.plotter else 0.0
                final_x, final_y = await state.engine.draw_with_pos(
                    optimized,
                    v_max=opts.speed,
                    on_progress=on_progress,
                    cancel_event=state.cancel_event,
                    start_from=start_from,
                    save_progress_path=state.svg_path,
                    pos_x=start_x,
                    pos_y=start_y,
                )
                # Sync plotter's position tracker to where draw engine left off
                if state.plotter:
                    with state.plotter._lock:
                        state.plotter.x = final_x
                        state.plotter.y = final_y
            else:
                # Mock mode: simulate timing
                for i in range(start_from, len(optimized)):
                    if state.cancel_event.is_set():
                        break
                    await asyncio.sleep(0.05)
                    await on_progress(i + 1, len(optimized))

            msg = 'Cancelled.' if state.cancel_event.is_set() else 'Drawing complete.'
            await broadcast({'type': 'log', 'src': 'draw', 'line': msg})
        except Exception as e:
            logger.exception("Draw error")
            await broadcast({'type': 'log', 'src': 'draw', 'line': f'Error: {e}'})
        finally:
            state.draw_active = False
            motors_on = state.plotter.motors_enabled if state.plotter else True
            px = state.plotter.x if state.plotter else 0.0
            py = state.plotter.y if state.plotter else 0.0
            logger.info("Draw task ended: motors_enabled=%s x=%.1f y=%.1f",
                        motors_on, px, py)
            await broadcast({'type': 'draw', 'active': False,
                             'motors_enabled': motors_on,
                             'x': px, 'y': py})

    state.draw_task = asyncio.create_task(_run())

    return {'ok': True, 'stroke_count': len(optimized), 'start_from': start_from}


@app.post("/api/draw/stop")
async def draw_stop():
    state.cancel_event.set()
    if state.ebb_connected and state.ebb:
        state.ebb.pen_up()
    return {'ok': True}


@app.post("/api/motors")
async def motors():
    """Toggle motors on/off and return new state."""
    if not state.plotter:
        return {'ok': True, 'motors_enabled': False}
    new_state = not state.plotter.motors_enabled
    state.plotter.enqueue_motors(new_state)
    # motors_enabled is updated by the worker thread when command is processed.
    # Return the *requested* state so the UI can optimistically update.
    return {'ok': True, 'motors_enabled': new_state}


@app.post("/api/home")
async def home():
    """Pen up and move to origin (0, 0)."""
    if state.plotter:
        state.plotter.enqueue_pen(False)
        state.plotter.enqueue_home()
    motors_on = state.plotter.motors_enabled if state.plotter else True
    return {'ok': True, 'motors_enabled': motors_on}


@app.post("/api/calibrate")
async def calibrate():
    """Set current pen position as origin (0, 0) without moving."""
    if state.plotter:
        state.plotter.enqueue_set_origin()
    return {'ok': True}


@app.post("/api/move")
async def move(req: MoveRequest):
    if state.ebb_connected and state.plotter:
        state.plotter.enqueue_pen(False)
        state.plotter.enqueue_move(req.x, req.y)
    return {'ok': True}


@app.post("/api/pen")
async def pen(req: PenRequest):
    if not state.plotter:
        return {'ok': True}
    if req.up is not None or req.down is not None:
        # Read current values, then apply whichever changed
        cur = state.plotter.get_status()
        new_up   = req.up   if req.up   is not None else cur['pen_up_mm']
        new_down = req.down if req.down is not None else cur['pen_down_mm']
        state.plotter.enqueue_pen_positions(new_down, new_up)
        state.ui_params['pen_up_mm']   = new_up
        state.ui_params['pen_down_mm'] = new_down
        state.save_params()
    if req.delay_buffer is not None:
        state.plotter.enqueue_pen_delay_buffer(req.delay_buffer)
        state.ui_params['pen_delay_buffer_ms'] = req.delay_buffer
        state.save_params()
    if req.state is not None:
        state.plotter.enqueue_pen(bool(req.state))
    # Return current pen config so the UI can show confirmed values
    s = state.plotter.get_status()
    return {
        'ok': True,
        'pen_up_mm': s['pen_up_mm'],
        'pen_down_mm': s['pen_down_mm'],
        'pen_travel_mm': s['pen_travel_mm'],
        'pen_delay_buffer_ms': s['pen_delay_buffer_ms'],
        'pen_delay_ms': s['pen_delay_ms'],
        'pen_down': s['pen_down'],
    }


@app.post("/api/params")
async def params(req: ParamsRequest):
    """Persist motion/optimization params immediately; apply to plotter/engine where relevant."""
    changed = req.model_dump(exclude_none=True)
    state.ui_params.update(changed)
    state.save_params()
    # Apply live to plotter / engine
    if req.speed is not None and state.plotter:
        state.plotter.enqueue_speed(req.speed)
    if req.max_accel is not None and state.engine:
        state.engine.max_accel = req.max_accel
    return {'ok': True}


@app.get("/api/status")
async def status():
    return _status_dict()


@app.get("/api/ports")
async def list_ports():
    """Return available serial port candidates."""
    found = (
        sorted(glob.glob('/dev/tty.usbmodem*')) +
        sorted(glob.glob('/dev/ttyUSB*')) +
        sorted(glob.glob('/dev/ttyACM*'))
    )
    # Deduplicate while preserving order
    seen = set()
    ports = [p for p in found if not (p in seen or seen.add(p))]
    return {'ports': ports}


@app.post("/api/connect")
async def connect():
    """(Re)connect to EBB using the currently saved serial_port config."""
    if state.draw_active:
        raise HTTPException(409, "Cannot reconnect while drawing")

    # Tear down existing connection
    if state.plotter:
        state.plotter.stop()
        state.plotter = None
    if state.ebb_connected and state.ebb:
        try:
            state.ebb.pen_up()
            state.ebb.disable_motors()
            state.ebb.disconnect()
        except Exception:
            pass
    state.ebb = None
    state.engine = None
    state.ebb_connected = False
    state.ebb_port = ''
    state.ebb_error = ''

    port = _find_serial_port(state.ui_params.get('serial_port', ''))
    if port is None:
        state.ebb_error = 'device not found'
        await broadcast(_status_dict())
        return _status_dict()

    state.ebb = EBB(port, SERIAL_BAUDRATE, SERIAL_TIMEOUT)
    try:
        state.ebb.connect()
        state.ebb.enable_motors()
        p = state.ui_params
        state.ebb.pen_delay_buffer_ms = int(p['pen_delay_buffer_ms'])
        state.ebb.set_pen_positions(p['pen_down_mm'], p['pen_up_mm'])
        state.ebb.pen_up()
        state.plotter = Plotter(state.ebb)
        state.plotter.motors_enabled = True
        state.plotter.start()
        state.plotter.enqueue_speed(p['speed'])
        state.engine = DrawEngine(state.ebb, p['max_accel'])
        state.ebb_connected = True
        state.ebb_port = port
        state.ebb_error = ''
        logger.info("EBB reconnected on %s", port)
    except Exception as e:
        logger.error("EBB reconnect failed: %s", e)
        state.ebb_connected = False
        state.ebb_port = port
        state.ebb_error = str(e)

    await broadcast(_status_dict())
    return _status_dict()


# ─── Static files ─────────────────────────────────────────────────────────────

_static_dir = Path(__file__).parent / "public"

# Serve static files via explicit HTTP GET catch-all.
# app.mount("/", StaticFiles(...)) would intercept WebSocket upgrade requests
# because Mount captures all ASGI scopes, not just HTTP.
if _static_dir.exists():
    @app.get("/{full_path:path}")
    async def serve_static(full_path: str):
        target = (_static_dir / full_path).resolve()
        # Prevent path traversal outside public/
        if _static_dir.resolve() not in target.parents and target != _static_dir.resolve():
            from fastapi import HTTPException
            raise HTTPException(404)
        if target.is_file():
            return FileResponse(str(target))
        return FileResponse(str(_static_dir / "index.html"))


# ─── Entry point ──────────────────────────────────────────────────────────────

if __name__ == "__main__":
    import uvicorn
    uvicorn.run(
        "plot_server:app",
        host="127.0.0.1",
        port=WEB_PORT,
        log_level="info",
    )
