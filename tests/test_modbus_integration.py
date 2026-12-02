import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest
from pymodbus.client import ModbusTcpClient

from config.modbus_map import (
    CMD_JOINT_MOVE,
    CMD_RESET,
    ERROR_HEARTBEAT_LOST,
    ERROR_NONE,
    FLAG_ENABLE_MASK,
    RX_ACK_SEQUENCE,
    RX_ACTUALS,
    RX_COUNT,
    RX_ERROR_CODE,
    RX_FIRST,
    RX_ROBOT_STATUS,
    STATUS_DISCONNECTED,
    STATUS_DONE,
    STATUS_READY,
    register_to_int16,
    registers_to_real,
)
from tests.helpers import tx_block

ROOT = Path(__file__).resolve().parents[1]


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def wait_ready(port: int, timeout: float = 10.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.5):
                return
        except OSError:
            time.sleep(0.1)
    raise TimeoutError(f"el servidor no abrió el puerto {port}")


@pytest.fixture
def server(tmp_path):
    port = free_port()
    log = open(tmp_path / "server.log", "w", encoding="utf-8")
    env = {
        **os.environ,
        "PYTHONPATH": str(ROOT),
        "PYTHONUNBUFFERED": "1",
        "MYCOBOT_DRIVER": "sim",
        "CELL_POLL_INTERVAL": "0.02",
        "CELL_HEARTBEAT_TIMEOUT": "1.0",
    }
    proc = subprocess.Popen(
        [sys.executable, "-m", "plc.server", "--port", str(port)],
        cwd=ROOT,
        env=env,
        stdout=log,
        stderr=subprocess.STDOUT,
    )
    try:
        wait_ready(port)
        yield port, proc
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:  # pragma: no cover
            proc.kill()
        log.close()


def read_rx(client, unit=1, address=RX_FIRST, count=RX_COUNT):
    response = client.read_holding_registers(
        address=address, count=count, slave=unit
    )
    assert not response.isError(), response
    return response.registers


def wait_status(client, wanted, timeout=10.0, unit=1):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        last = register_to_int16(read_rx(client, unit)[RX_ROBOT_STATUS - RX_FIRST])
        if last == wanted:
            return last
        time.sleep(0.05)
    raise AssertionError(f"estado {last} != {wanted} tras {timeout}s")


def test_modbus_roundtrip_and_safety(server):
    port, proc = server
    client = ModbusTcpClient("127.0.0.1", port=port, timeout=1, retries=0)
    try:
        assert client.connect()
        wait_status(client, STATUS_READY)

        targets = [12.0, -5.0, 3.0, 0.0, 0.0, 0.0]
        response = client.write_registers(
            0,
            tx_block(heartbeat=1, flags=FLAG_ENABLE_MASK,
                     command=CMD_JOINT_MOVE, sequence=1, speed=100,
                     targets=targets),
            slave=1,
        )
        assert not response.isError(), response

        wait_status(client, STATUS_DONE, timeout=15)

        registers = read_rx(client)
        assert register_to_int16(registers[RX_ACK_SEQUENCE - RX_FIRST]) == 1
        assert register_to_int16(registers[RX_ERROR_CODE - RX_FIRST]) == ERROR_NONE
        for i, address in enumerate(RX_ACTUALS):
            value = registers_to_real(
                registers[address - RX_FIRST:address - RX_FIRST + 2]
            )
            assert value == pytest.approx(targets[i], abs=0.05)

        # El PLC deja de refrescar el heartbeat -> parada de seguridad.
        wait_status(client, STATUS_DISCONNECTED, timeout=4)
        registers = read_rx(client)
        assert register_to_int16(
            registers[RX_ERROR_CODE - RX_FIRST]
        ) == ERROR_HEARTBEAT_LOST

        # Reset y heartbeat nuevo -> READY.
        response = client.write_registers(
            0, tx_block(heartbeat=2, command=CMD_RESET, sequence=2), slave=1
        )
        assert not response.isError(), response
        wait_status(client, STATUS_READY, timeout=3)

        # El PLC puede usar unit id 255 en algunas configuraciones.
        assert read_rx(client, unit=255)[0] == STATUS_READY
    finally:
        client.close()


def test_server_process_stays_up(server):
    _port, proc = server
    assert proc.poll() is None
