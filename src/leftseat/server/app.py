"""FastAPI 60 Hz Simulation & WebSocket Telemetry Server for LeftSeat Web Console."""

from __future__ import annotations

import asyncio
import contextlib
import math
import time
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from leftseat.server.session import SimulationSession


class ScenarioRequest(BaseModel):
    scenario_id: str = Field(..., description="Scenario identifier from /api/scenarios")


class ControlModeRequest(BaseModel):
    mode: str = Field(..., description="'AUTONOMOUS' or 'MANUAL'")


class TimeControlRequest(BaseModel):
    time_warp: float | None = Field(default=None, ge=0.25, le=20.0)
    paused: bool | None = None


class ChaosRequest(BaseModel):
    chaos_type: str = Field(
        ...,
        description=(
            "carb_ice | block_pitot | block_static | fail_vacuum | fail_alternator | "
            "fail_oil_pump | jam_flaps | kill_engine | coastal_fog | microburst | "
            "crosswind_gale | runway_incursion | fail_gps | degrade_waas | deny_bravo | "
            "airframe_ice | fuel_leak_left | wet_runway | clear_faults"
        ),
    )


class StepRequest(BaseModel):
    steps: int = Field(default=1, ge=1, le=3600)


class ManualInputRequest(BaseModel):
    takeover: bool = False
    aileron: float | None = None
    elevator: float | None = None
    rudder: float | None = None
    elevator_trim: float | None = None
    left_brake: float | None = None
    right_brake: float | None = None
    parking_brake: bool | None = None
    flaps_detent_deg: int | None = None
    throttle: float | None = None
    mixture: float | None = None
    carb_heat: bool | None = None
    primer_stroke: bool | None = None
    primer_locked: bool | None = None
    fuel_selector: str | None = None
    magneto_switch: str | None = None
    master_bat: bool | None = None
    master_alt: bool | None = None
    avionics_master: bool | None = None
    pitot_heat: bool | None = None
    beacon_light: bool | None = None
    nav_lights: bool | None = None
    strobe_lights: bool | None = None
    taxi_light: bool | None = None
    landing_light: bool | None = None
    kollsman_inhg: float | None = None
    com_freq_mhz: float | None = None
    nav_freq_mhz: float | None = None
    obs_deg: float | None = None


class ConnectionManager:
    """Tracks active WebSocket clients and broadcasts deterministic JSON frames."""

    def __init__(self) -> None:
        self._clients: set[WebSocket] = set()

    async def connect(self, ws: WebSocket) -> None:
        await ws.accept()
        self._clients.add(ws)

    def disconnect(self, ws: WebSocket) -> None:
        self._clients.discard(ws)

    @property
    def count(self) -> int:
        return len(self._clients)

    async def broadcast_text(self, payload: str) -> None:
        if not self._clients:
            return
        dead: list[WebSocket] = []
        for ws in list(self._clients):
            try:
                await ws.send_text(payload)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self._clients.discard(ws)


def create_app(
    initial_scenario: str = "airborne_bay_cruise",
    auto_run: bool = True,
    broadcast_hz: float = 30.0,
) -> FastAPI:
    """Create a configured FastAPI application hosting a live `SimulationSession`."""
    session = SimulationSession(initial_scenario=initial_scenario)
    ws_manager = ConnectionManager()
    broadcast_dt = 1.0 / max(10.0, min(60.0, broadcast_hz))
    sim_tick_dt = 1.0 / 60.0

    async def _sim_loop() -> None:
        loop = asyncio.get_running_loop()
        last_wall = time.perf_counter()
        sim_accum = 0.0
        bcast_accum = 0.0

        while True:
            now = time.perf_counter()
            wall_dt = min(0.10, max(0.0, now - last_wall))
            last_wall = now

            if not session.paused:
                sim_accum += wall_dt * session.time_warp
                steps = int(sim_accum / sim_tick_dt)
                # Cap per-iteration batch to keep event loop responsive even at 20x warp
                max_batch = max(4, int(math.ceil(session.time_warp * 3.0)))
                if steps > max_batch:
                    steps = max_batch
                    sim_accum = 0.0
                else:
                    sim_accum -= steps * sim_tick_dt

                if steps > 0:
                    await loop.run_in_executor(None, session.step_n, steps)
            else:
                sim_accum = 0.0

            bcast_accum += wall_dt
            if bcast_accum >= broadcast_dt:
                bcast_accum = 0.0
                if ws_manager.count > 0:
                    frame = session.telemetry_frame()
                    await ws_manager.broadcast_text(frame.model_dump_json())

            await asyncio.sleep(0.008)

    @contextlib.asynccontextmanager
    async def lifespan(_app: FastAPI):
        task: asyncio.Task[None] | None = None
        if auto_run:
            task = asyncio.create_task(_sim_loop())
        try:
            yield
        finally:
            if task is not None:
                task.cancel()
                with contextlib.suppress(asyncio.CancelledError):
                    await task

    app = FastAPI(
        title="LeftSeat Autonomous C172P Console Server",
        version="0.6.0",
        lifespan=lifespan,
    )
    app.state.session = session
    app.state.ws_manager = ws_manager

    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=False,
        allow_methods=["*"],
        allow_headers=["*"],
    )

    @app.get("/api/health")
    async def get_health() -> dict[str, Any]:
        return {
            "status": "ok",
            "scenario_id": session.scenario_id,
            "control_mode": session.control_mode,
            "sim_time_s": round(session.sim.truth.sim_time_s, 3),
            "paused": session.paused,
            "time_warp": session.time_warp,
            "ws_clients": ws_manager.count,
        }

    @app.get("/api/scenarios")
    async def get_scenarios() -> dict[str, Any]:
        return {
            "active_scenario_id": session.scenario_id,
            "scenarios": session.list_scenarios(),
        }

    @app.get("/api/world")
    async def get_world() -> dict[str, Any]:
        return session.world_data()

    @app.get("/api/state")
    async def get_state() -> dict[str, Any]:
        return session.telemetry_frame().model_dump()

    @app.get("/api/checkride")
    async def get_checkride() -> dict[str, Any]:
        return session.telemetry_frame().checkride.model_dump()

    @app.post("/api/scenario")
    async def post_scenario(req: ScenarioRequest) -> dict[str, Any]:
        try:
            res = session.load_scenario(req.scenario_id)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        if ws_manager.count > 0:
            await ws_manager.broadcast_text(session.telemetry_frame().model_dump_json())
        return res

    @app.post("/api/control/mode")
    async def post_control_mode(req: ControlModeRequest) -> dict[str, Any]:
        try:
            res = session.set_control_mode(req.mode)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        if ws_manager.count > 0:
            await ws_manager.broadcast_text(session.telemetry_frame().model_dump_json())
        return res

    @app.post("/api/control/time")
    async def post_control_time(req: TimeControlRequest) -> dict[str, Any]:
        if req.time_warp is not None:
            session.set_time_warp(req.time_warp)
        if req.paused is not None:
            session.set_paused(req.paused)
        if ws_manager.count > 0:
            await ws_manager.broadcast_text(session.telemetry_frame().model_dump_json())
        return {
            "time_warp": session.time_warp,
            "paused": session.paused,
        }

    @app.post("/api/control/manual")
    async def post_control_manual(req: ManualInputRequest) -> dict[str, Any]:
        payload = req.model_dump(exclude_none=True)
        try:
            return session.apply_manual_input(payload)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/chaos")
    async def post_chaos(req: ChaosRequest) -> dict[str, Any]:
        try:
            res = session.inject_chaos(req.chaos_type)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        if ws_manager.count > 0:
            await ws_manager.broadcast_text(session.telemetry_frame().model_dump_json())
        return res

    @app.post("/api/step")
    async def post_step(req: StepRequest) -> dict[str, Any]:
        session.step_n(req.steps, force=True)
        frame = session.telemetry_frame()
        if ws_manager.count > 0:
            await ws_manager.broadcast_text(frame.model_dump_json())
        return frame.model_dump()

    def _dispatch_ws_command(msg: dict[str, Any]) -> bool:
        """Dispatch a WebSocket client command. Returns True if all clients should be broadcast."""
        cmd = str(msg.get("type", "")).strip().lower()
        if cmd == "manual_input" or cmd == "cockpit_switch":
            session.apply_manual_input(msg.get("payload", msg))
            return False
        elif cmd == "set_mode":
            session.set_control_mode(str(msg.get("mode", "AUTONOMOUS")))
            return True
        elif cmd == "set_time_warp":
            if "time_warp" in msg:
                session.set_time_warp(float(msg["time_warp"]))
            return True
        elif cmd == "set_paused":
            if "paused" in msg:
                session.set_paused(bool(msg["paused"]))
            return True
        elif cmd == "inject_chaos":
            session.inject_chaos(str(msg.get("chaos_type", "")))
            return True
        elif cmd == "load_scenario":
            session.load_scenario(str(msg.get("scenario_id", "")))
            return True
        elif cmd == "step":
            n = max(1, min(600, int(msg.get("steps", 1))))
            session.step_n(n, force=True)
            return True
        return False

    @app.websocket("/ws/telemetry")
    async def websocket_telemetry(ws: WebSocket) -> None:
        await ws_manager.connect(ws)
        try:
            # Emit initial frame immediately upon connection
            await ws.send_text(session.telemetry_frame().model_dump_json())
            while True:
                data = await ws.receive_json()
                if isinstance(data, dict):
                    try:
                        should_broadcast = _dispatch_ws_command(data)
                    except ValueError as exc:
                        await ws.send_json({"type": "error", "message": str(exc)})
                        continue
                    payload = session.telemetry_frame().model_dump_json()
                    if should_broadcast:
                        await ws_manager.broadcast_text(payload)
                    else:
                        await ws.send_text(payload)
        except WebSocketDisconnect:
            ws_manager.disconnect(ws)
        except Exception:
            ws_manager.disconnect(ws)

    # Optionally serve static `.flightreplay.json.gz` archive directory for Replay Mode
    repo_root = Path(__file__).resolve().parents[3]
    web_dist = repo_root / "web" / "dist"
    public_replays = repo_root / "web" / "public" / "replays"
    replays_dir = public_replays if public_replays.is_dir() else web_dist / "replays"
    if replays_dir.is_dir():
        app.mount("/replays", StaticFiles(directory=str(replays_dir)), name="replays")

    # Optionally serve built React/Three.js frontend from `web/dist`
    if web_dist.is_dir():
        assets_dir = web_dist / "assets"
        if assets_dir.is_dir():
            app.mount("/assets", StaticFiles(directory=str(assets_dir)), name="assets")

        @app.get("/")
        async def serve_index() -> FileResponse:
            return FileResponse(str(web_dist / "index.html"))

    return app


app = create_app()
