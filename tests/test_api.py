import time

from fastapi.testclient import TestClient

import main
from config.modbus_map import (
    ERROR_NONE,
    RX_ACK_SEQUENCE,
    RX_ACTUALS,
    RX_COUNT,
    RX_ERROR_CODE,
    RX_FIRST,
    RX_LAST_COMMAND,
    RX_ROBOT_HEARTBEAT,
    RX_ROBOT_STATUS,
    STATUS_DONE,
    real_to_registers,
)
from main import StatePoller, app


def decode_block():
    registers = [0] * RX_COUNT

    registers[RX_ROBOT_STATUS - RX_FIRST] = STATUS_DONE
    registers[RX_ACK_SEQUENCE - RX_FIRST] = 42
    registers[RX_ERROR_CODE - RX_FIRST] = ERROR_NONE
    for i, address in enumerate(RX_ACTUALS):
        high, low = real_to_registers(10.0 * (i + 1))
        registers[address - RX_FIRST] = high
        registers[address - RX_FIRST + 1] = low
    registers[RX_ROBOT_HEARTBEAT - RX_FIRST] = 7
    registers[RX_LAST_COMMAND - RX_FIRST] = 2
    return registers


def test_decode_rx_block():
    poller = StatePoller(main.settings)
    poller._last_rhb_at = time.monotonic()
    state = poller.decode(decode_block())
    assert state["connected"] is True
    assert state["status"] == "DONE"
    assert state["ack_sequence"] == 42
    assert state["joints"] == [10.0, 20.0, 30.0, 40.0, 50.0, 60.0]
    assert state["robot_heartbeat"] == 7
    assert state["last_command"] == "JOINT_MOVE"


def test_map_endpoint_and_offline_health():
    with TestClient(app) as client:
        mapping = client.get("/api/map").json()
        assert mapping["tx"]["count"] == 18
        assert mapping["rx"]["count"] == 18
        assert mapping["commands"]["2"] == "JOINT_MOVE"

        health = client.get("/healthz")
        # Sin servidor Modbus en el puerto configurado: debe degradar, no romper.
        assert health.status_code in (200, 503)
        assert "modbus" in health.json()

        state = client.get("/api/state").json()
        assert "status" in state and "joints" in state


def test_websocket_pushes_state():
    with TestClient(app) as client:
        with client.websocket_connect("/ws") as ws:
            message = ws.receive_json()
            assert "status" in message
            assert len(message["joints"]) == 6
