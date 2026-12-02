"""
API + gemelo digital de la celda MyCobot.

Este proceso es un **cliente** del servidor Modbus (proceso `plc.server`):
- sondea el bloque RX a 10 Hz con una conexión persistente,
- cachea el estado (no bloquea el event loop con Modbus),
- expone REST (`/api/state`, `/healthz`) y WebSocket (`/ws`),
- sirve el frontend compilado en `digital_twin/frontend/dist` si existe.

    python -m plc.server --driver sim        # terminal 1
    python main.py                           # terminal 2 -> http://IP:8000
    cd digital_twin/frontend && npm run dev  # desarrollo del gemelo (5173)

Variables: MODBUS_HOST, MODBUS_PORT, API_HOST, API_PORT, MODBUS_UNIT.
"""

from __future__ import annotations

import asyncio
import contextlib
import threading
import time
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse
from fastapi.staticfiles import StaticFiles
from pymodbus.client import ModbusTcpClient

from config import modbus_map as m
from config.modbus_map import (
    CMD_NAMES,
    ERROR_NAMES,
    JOINT_MAX,
    JOINT_MIN,
    RX_ACTUALS,
    RX_ACK_SEQUENCE,
    RX_COUNT,
    RX_ERROR_CODE,
    RX_FIRST,
    RX_LAST_COMMAND,
    RX_ROBOT_HEARTBEAT,
    RX_ROBOT_STATUS,
    STATUS_NAMES,
    TX_COUNT,
    TX_FIRST,
    TX_LAST,
    register_to_int16,
    registers_to_real,
)
from config.settings import Settings

BASE_DIR = Path(__file__).resolve().parent
FRONTEND_DIST = BASE_DIR / "digital_twin" / "frontend" / "dist"

settings = Settings.from_env()


def _offline_state(reason: str) -> dict:
    return {
        "ts": time.time(),
        "connected": False,
        "error_detail": reason,
        "status": "DISCONNECTED",
        "status_code": m.STATUS_DISCONNECTED,
        "error": "NONE",
        "error_code": m.ERROR_NONE,
        "joints": [0.0] * 6,
        "ack_sequence": 0,
        "last_command": "NONE",
        "last_command_code": m.CMD_NONE,
        "plc_alive": False,
        "heartbeat_age_s": None,
        "robot_heartbeat": None,
        "robot_heartbeat_age_s": None,
    }


class StatePoller:
    """Sondea RX con una conexión persistente y publica un snapshot inmutable."""

    def __init__(self, settings: Settings) -> None:
        self.settings = settings
        self._client: ModbusTcpClient | None = None
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._snapshot = _offline_state("arrancando")
        self._last_hb: int | None = None
        self._last_hb_at = 0.0
        self._last_rhb: int | None = None
        self._last_rhb_at = 0.0
        self._next_retry = 0.0

    # ---------------------------------------------------------------- ciclo
    def start(self) -> None:
        self._thread = threading.Thread(
            target=self._run, name="modbus-poller", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._client is not None:
            with contextlib.suppress(Exception):
                self._client.close()

    def _run(self) -> None:
        while not self._stop.wait(0.1):
            try:
                self.poll()
            except Exception as exc:  # pragma: no cover - salvaguarda
                self._fail(f"poller: {exc}")

    def poll(self) -> dict:
        if self._client is None:
            if time.monotonic() < self._next_retry:
                return self.get()
            self._client = ModbusTcpClient(
                self.settings.modbus_client_host,
                port=self.settings.modbus_port,
                timeout=2,
                retries=0,
            )
            if not self._client.connect():
                self._fail("servidor Modbus no disponible")
                self._drop_client()
                return self.get()

        response = self._client.read_holding_registers(
            address=RX_FIRST, count=RX_COUNT, slave=self.settings.modbus_unit
        )
        if response.isError():
            raise ConnectionError(str(response))
        if len(response.registers) < RX_COUNT:
            raise ConnectionError(f"respuesta corta: {len(response.registers)}")

        snapshot = self.decode(response.registers)
        with self._lock:
            self._snapshot = snapshot
        return snapshot

    def decode(self, registers: list[int]) -> dict:
        now = time.monotonic()
        status = register_to_int16(registers[RX_ROBOT_STATUS - RX_FIRST])
        ack = register_to_int16(registers[RX_ACK_SEQUENCE - RX_FIRST])
        error = register_to_int16(registers[RX_ERROR_CODE - RX_FIRST])
        joints = [
            registers_to_real(
                registers[a - RX_FIRST:a - RX_FIRST + 2]
            )
            for a in RX_ACTUALS
        ]
        robot_hb = register_to_int16(
            registers[RX_ROBOT_HEARTBEAT - RX_FIRST]
        )
        last_cmd = register_to_int16(
            registers[RX_LAST_COMMAND - RX_FIRST]
        )

        if robot_hb != self._last_rhb:
            self._last_rhb = robot_hb
            self._last_rhb_at = now
        age = now - self._last_rhb_at if self._last_rhb_at else None

        return {
            "ts": time.time(),
            "connected": True,
            "error_detail": "",
            "status": STATUS_NAMES.get(status, str(status)),
            "status_code": status,
            "error": ERROR_NAMES.get(error, str(error)),
            "error_code": error,
            "joints": [round(v, 3) for v in joints],
            "ack_sequence": ack,
            "last_command": CMD_NAMES.get(last_cmd, str(last_cmd)),
            "last_command_code": last_cmd,
            # El PLC es el maestro: su heartbeat se valida en el proceso de la
            # celda; aquí solo se publica que el enlace Modbus responde.
            "plc_alive": status not in (m.STATUS_DISCONNECTED,),
            "heartbeat_age_s": None,
            "robot_heartbeat": robot_hb,
            "robot_heartbeat_age_s": round(age, 2) if age is not None else None,
            "poll_hz": 10,
        }

    def get(self) -> dict:
        with self._lock:
            return dict(self._snapshot)

    # ---------------------------------------------------------------- fallos
    def _fail(self, reason: str) -> None:
        with self._lock:
            self._snapshot = _offline_state(reason)
        self._drop_client()

    def _drop_client(self) -> None:
        if self._client is not None:
            with contextlib.suppress(Exception):
                self._client.close()
            self._client = None
        self._next_retry = time.monotonic() + 1.0


poller = StatePoller(settings)


@contextlib.asynccontextmanager
async def lifespan(_app: FastAPI):
    poller.start()
    try:
        yield
    finally:
        poller.stop()


app = FastAPI(title="MyCobot 280 M5 · Digital Twin", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.get("/healthz")
def healthz():
    state = poller.get()
    healthy = bool(state.get("connected"))
    body = {
        "ok": healthy,
        "modbus": f"{settings.modbus_client_host}:{settings.modbus_port}",
        "status": state.get("status"),
        "robot_heartbeat_age_s": state.get("robot_heartbeat_age_s"),
    }
    if not healthy:
        body["error"] = state.get("error_detail")
    return JSONResponse(body, status_code=200 if healthy else 503)


@app.get("/api/state")
def api_state() -> dict:
    return poller.get()


@app.get("/api/map")
def api_map() -> dict:
    return {
        "unit": settings.modbus_unit,
        "tx": {"first": TX_FIRST, "last": TX_LAST, "count": TX_COUNT},
        "rx": {"first": RX_FIRST, "last": m.RX_LAST, "count": RX_COUNT},
        "commands": CMD_NAMES,
        "statuses": STATUS_NAMES,
        "errors": ERROR_NAMES,
        "joint_limits": {"min": JOINT_MIN, "max": JOINT_MAX},
        "heartbeat_timeout_s": settings.heartbeat_timeout,
        "notes": "direcciones 0-based; en TIA Portal, referencia = 40001 + offset",
    }


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket) -> None:
    await websocket.accept()
    try:
        while True:
            await websocket.send_json(poller.get())
            await asyncio.sleep(0.1)
    except WebSocketDisconnect:
        return
    except Exception:
        return


if FRONTEND_DIST.is_dir():
    app.mount("/", StaticFiles(directory=FRONTEND_DIST, html=True), name="twin")


def main() -> None:
    import uvicorn

    uvicorn.run(
        "main:app",
        host=settings.api_host,
        port=settings.api_port,
        log_level="info",
    )


if __name__ == "__main__":
    main()
