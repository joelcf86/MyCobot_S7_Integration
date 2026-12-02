"""Utilidades compartidas por los tests (sin hardware)."""

from config.modbus_map import (
    CMD_NONE,
    FLAG_ENABLE_MASK,
    TX_COMMAND,
    TX_CONTROL_FLAGS,
    TX_PLC_HEARTBEAT,
    TX_SEQUENCE_ID,
    TX_SPEED,
    TX_TARGETS,
    int16_to_register,
    real_to_registers,
)


def tx_block(heartbeat=1, flags=FLAG_ENABLE_MASK, command=CMD_NONE,
             sequence=0, speed=50, targets=None) -> list[int]:
    """Construye los 18 registros TX (0..17) que escribiría el PLC."""
    values = [0] * 18
    values[TX_COMMAND] = int16_to_register(command)
    values[TX_SEQUENCE_ID] = int16_to_register(sequence)
    values[TX_SPEED] = int16_to_register(speed)
    for i, address in enumerate(TX_TARGETS):
        values[address], values[address + 1] = real_to_registers(
            (targets or [0.0] * 6)[i]
        )
    values[TX_PLC_HEARTBEAT] = int16_to_register(heartbeat)
    values[TX_CONTROL_FLAGS] = int16_to_register(flags)
    return values


def write_tx(robot_cell, **kwargs) -> None:
    """Escribe el bloque TX en el datastore de una RobotCell."""
    robot_cell.block.values[:18] = tx_block(**kwargs)
