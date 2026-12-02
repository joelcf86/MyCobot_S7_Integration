import time

import pytest

from config.modbus_map import (
    CMD_CARTESIAN_MOVE,
    CMD_HOME,
    CMD_JOINT_MOVE,
    CMD_RESET,
    CMD_STOP,
    ERROR_DRIVER,
    ERROR_HEARTBEAT_LOST,
    ERROR_INVALID_TARGET,
    ERROR_MOTION_TIMEOUT,
    ERROR_NONE,
    ERROR_NOT_ENABLED,
    ERROR_OUT_OF_RANGE,
    ERROR_UNSUPPORTED,
    FLAG_ENABLE_MASK,
    FLAG_RESET_MASK,
    RX_ACTUALS,
    RX_ACK_SEQUENCE,
    RX_ERROR_CODE,
    RX_LAST_COMMAND,
    RX_ROBOT_STATUS,
    STATUS_BUSY,
    STATUS_DISCONNECTED,
    STATUS_DONE,
    STATUS_ERROR,
    STATUS_INITIALIZING,
    STATUS_READY,
    STATUS_STOPPED,
    register_to_int16,
    registers_to_real,
)
from tests.helpers import write_tx


def rx(cell, address):
    return register_to_int16(cell.block.values[address])


def joint_move(cell, targets, seq=1, speed=100, heartbeat=1,
               flags=FLAG_ENABLE_MASK, dt=0.01):
    write_tx(cell, heartbeat=heartbeat, flags=flags, command=CMD_JOINT_MOVE,
             sequence=seq, speed=speed, targets=targets)
    cell.step(dt=dt)


def run_until_done(cell, steps=400, dt=0.05):
    for _ in range(steps):
        cell.step(dt=dt)
        if cell.status in (STATUS_DONE, STATUS_ERROR):
            return
    raise AssertionError(f"la celda no terminó: {cell.snapshot()}")


def test_initializes_to_ready(cell):
    write_tx(cell)
    cell.step(dt=0.01)
    assert cell.status == STATUS_READY
    assert cell.error == ERROR_NONE
    assert rx(cell, RX_ROBOT_STATUS) == STATUS_READY


def test_no_heartbeat_at_startup_is_disconnected(cell):
    """Sin latido del PLC la celda queda DISCONNECTED, no INITIALIZING."""
    cell._heartbeat_at = time.monotonic()          # arranque reciente (start())
    write_tx(cell, heartbeat=0)                    # TX en su valor inicial
    cell.step(dt=0.01)
    assert cell.status == STATUS_INITIALIZING      # aún dentro del timeout

    cell._heartbeat_at -= cell.settings.heartbeat_timeout + 0.1
    cell.step(dt=0.01)
    assert cell.status == STATUS_DISCONNECTED
    assert cell.error == ERROR_HEARTBEAT_LOST
    assert rx(cell, RX_ROBOT_STATUS) == STATUS_DISCONNECTED

    write_tx(cell, heartbeat=1)                    # llega el primer latido
    cell.step(dt=0.01)
    assert cell.status == STATUS_READY
    assert cell.error == ERROR_NONE


def test_motion_requires_enable(cell):
    joint_move(cell, [10.0, 0, 0, 0, 0, 0], flags=0)
    assert cell.error == ERROR_NOT_ENABLED
    assert cell.status == STATUS_ERROR
    assert cell.joints == pytest.approx([0.0] * 6)
    assert rx(cell, RX_ERROR_CODE) == ERROR_NOT_ENABLED
    assert rx(cell, RX_ACK_SEQUENCE) == 1


def test_joint_move_reaches_target_and_reports_actuals(cell):
    targets = [10.0, -10.0, 5.0, 0.0, 15.0, -20.0]
    joint_move(cell, targets, seq=7)
    assert cell.status == STATUS_BUSY
    assert rx(cell, RX_ACK_SEQUENCE) == 7
    assert rx(cell, RX_LAST_COMMAND) == CMD_JOINT_MOVE

    run_until_done(cell)

    assert cell.status == STATUS_DONE
    assert cell.error == ERROR_NONE
    for i, address in enumerate(RX_ACTUALS):
        published = registers_to_real(cell.block.values[address:address + 2])
        assert published == pytest.approx(targets[i], abs=0.02)


def test_same_sequence_is_not_executed_twice(cell):
    joint_move(cell, [5.0, 0, 0, 0, 0, 0], seq=3)
    run_until_done(cell)
    before = list(cell.joints)

    joint_move(cell, [40.0, 0, 0, 0, 0, 0], seq=3)
    cell.step(dt=0.05)
    assert cell.joints == pytest.approx(before)


def test_out_of_range_latches_until_reset(cell):
    joint_move(cell, [200.0, 0, 0, 0, 0, 0], seq=1)
    assert cell.error == ERROR_OUT_OF_RANGE
    assert cell.status == STATUS_ERROR

    # Con el error enclavado, un comando válido no mueve el robot.
    joint_move(cell, [10.0, 0, 0, 0, 0, 0], seq=2)
    assert cell.error == ERROR_OUT_OF_RANGE
    assert cell.joints == pytest.approx([0.0] * 6)

    write_tx(cell, command=CMD_RESET, sequence=3)
    cell.step(dt=0.01)
    assert cell.error == ERROR_NONE
    assert cell.status == STATUS_READY

    joint_move(cell, [10.0, 0, 0, 0, 0, 0], seq=4)
    assert cell.status == STATUS_BUSY


def test_non_finite_target_is_rejected(cell):
    joint_move(cell, [float("nan"), 0, 0, 0, 0, 0], seq=1)
    assert cell.error == ERROR_INVALID_TARGET


def test_command_ignored_while_heartbeat_lost(cell):
    """Un comando enviado sin heartbeat vivo no se ejecuta ni se confirma."""
    write_tx(cell, heartbeat=1)
    cell.step(dt=0.01)                      # el PLC está vivo
    assert cell.status == STATUS_READY

    cell._heartbeat_at -= 10                # el PLC deja de refrescar
    cell.step(dt=0.01)
    assert cell.status == STATUS_DISCONNECTED

    # El PLC (o su caché de registros) sigue ofreciendo el comando con el
    # mismo heartbeat: no debe ejecutarse ni confirmarse.
    joint_move(cell, [25.0, 0, 0, 0, 0, 0], seq=9, heartbeat=1)
    assert cell.status == STATUS_DISCONNECTED
    assert cell.ack_sequence == 0
    assert cell.joints == pytest.approx([0.0] * 6)

    # Vuelve el heartbeat -> se ejecuta el comando pendiente y se confirma.
    write_tx(cell, heartbeat=2, command=CMD_JOINT_MOVE, sequence=9,
             speed=60, targets=[25.0, 0, 0, 0, 0, 0])
    cell.step(dt=0.01)
    assert cell.status == STATUS_BUSY
    assert cell.ack_sequence == 9
    assert rx(cell, RX_ACK_SEQUENCE) == 9
    run_until_done(cell)
    assert cell.joints[0] == pytest.approx(25.0, abs=0.05)


def test_heartbeat_loss_stops_and_recovers(cell):
    joint_move(cell, [30.0, 0, 0, 0, 0, 0], seq=1, speed=10)
    assert cell.status == STATUS_BUSY

    cell._heartbeat_at -= 10  # el PLC lleva más de heartbeat_timeout parado
    cell.step(dt=0.01)
    assert cell.status == STATUS_DISCONNECTED
    assert cell.error == ERROR_HEARTBEAT_LOST
    assert cell.driver.is_moving() is False

    write_tx(cell, heartbeat=2, sequence=1)
    cell.step(dt=0.01)
    assert cell.status == STATUS_READY
    assert cell.error == ERROR_NONE


def test_stop_command(cell):
    joint_move(cell, [60.0, 0, 0, 0, 0, 0], seq=1, speed=20)
    assert cell.status == STATUS_BUSY
    write_tx(cell, command=CMD_STOP, sequence=2)
    cell.step(dt=0.01)
    assert cell.status == STATUS_STOPPED
    assert cell.driver.is_moving() is False


def test_home_command(cell):
    joint_move(cell, [20.0, 0, 0, 0, 0, 0], seq=1)
    run_until_done(cell)

    write_tx(cell, command=CMD_HOME, sequence=2)
    cell.step(dt=0.01)
    assert cell.status == STATUS_BUSY
    run_until_done(cell)
    assert cell.joints == pytest.approx([0.0] * 6, abs=0.02)


def test_cartesian_is_unsupported_by_simulator(cell):
    write_tx(cell, command=CMD_CARTESIAN_MOVE, sequence=1,
             targets=[200.0, 0.0, 300.0, 0.0, 0.0, 0.0])
    cell.step(dt=0.01)
    assert cell.error == ERROR_UNSUPPORTED
    assert cell.status == STATUS_ERROR


def test_motion_timeout(cell):
    cell.settings = cell.settings.__class__(
        **{**cell.settings.__dict__, "motion_timeout": 0.01}
    )
    joint_move(cell, [90.0, 0, 0, 0, 0, 0], seq=1, speed=5)
    assert cell.status == STATUS_BUSY
    cell._motion_deadline = time.monotonic() - 1
    cell.step(dt=0.001)
    assert cell.error == ERROR_MOTION_TIMEOUT
    assert cell.status == STATUS_ERROR


def test_flag_reset_clears_latched_error(cell):
    joint_move(cell, [999.0, 0, 0, 0, 0, 0], seq=1)
    assert cell.error == ERROR_OUT_OF_RANGE

    write_tx(cell, flags=FLAG_ENABLE_MASK | FLAG_RESET_MASK, sequence=1)
    cell.step(dt=0.01)
    assert cell.error == ERROR_NONE
    assert cell.status == STATUS_READY


def test_driver_failure_is_reported(cell):
    def boom():
        raise RuntimeError("serial caído")

    cell.driver.get_angles = boom
    cell.step(dt=0.01)
    assert cell.error == ERROR_DRIVER
    assert cell.status == STATUS_ERROR


def test_snapshot_is_json_ready(cell):
    import json

    write_tx(cell)
    cell.step(dt=0.01)
    snap = cell.snapshot()
    json.dumps(snap)
    assert snap["status"] == "READY"
    assert snap["driver"] == "sim"
    assert len(snap["joints"]) == 6
