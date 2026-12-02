"""
Diagnóstico de bajo nivel del servidor Modbus de la celda.

Lee los bloques TX (0..17, lo que escribe el PLC) y RX (100..117, lo que publica
el servidor) y los decodifica. No escribe nada: para comandar el robot usa
`plc/plc_simulator.py`.

    python -m plc.modbus_client_test [host] [puerto] [unit]
"""

from __future__ import annotations

import sys

from pymodbus.client import ModbusTcpClient

from config import modbus_map as m


def main(argv: list[str] | None = None) -> int:
    argv = argv if argv is not None else sys.argv[1:]
    host = argv[0] if len(argv) > 0 else "127.0.0.1"
    port = int(argv[1]) if len(argv) > 1 else m.MODBUS_PORT
    unit = int(argv[2]) if len(argv) > 2 else m.MODBUS_DEVICE_ID

    client = ModbusTcpClient(host, port=port, timeout=2, retries=0)
    if not client.connect():
        print(f"no se pudo conectar a {host}:{port}", file=sys.stderr)
        return 1

    try:
        tx = client.read_holding_registers(m.TX_FIRST, count=m.TX_COUNT, slave=unit)
        rx = client.read_holding_registers(m.RX_FIRST, count=m.RX_COUNT, slave=unit)
        for name, response in (("TX", tx), ("RX", rx)):
            if response.isError():
                print(f"{name}: {response}", file=sys.stderr)
                return 1

        print(f"TX 0..17 (PLC -> servidor)   unit={unit}")
        print(f"  comando      {m.CMD_NAMES.get(m.register_to_int16(tx.registers[m.TX_COMMAND]), '?'):<16}"
              f" (código {m.register_to_int16(tx.registers[m.TX_COMMAND])})")
        print(f"  secuencia    {m.register_to_int16(tx.registers[m.TX_SEQUENCE_ID])}")
        print(f"  velocidad    {m.register_to_int16(tx.registers[m.TX_SPEED])} %")
        print(f"  heartbeat    {m.register_to_int16(tx.registers[m.TX_PLC_HEARTBEAT])}")
        flags = m.register_to_int16(tx.registers[m.TX_CONTROL_FLAGS])
        print(f"  flags        0x{flags & 0xFFFF:04X} "
              f"(enable={bool(flags & m.FLAG_ENABLE_MASK)}, "
              f"reset={bool(flags & m.FLAG_RESET_MASK)})")
        for i, address in enumerate(m.TX_TARGETS):
            value = m.registers_to_real(
                tx.registers[address:address + 2]
            )
            print(f"  objetivo J{i + 1} {value:9.3f}")

        print(f"\nRX 100..117 (servidor -> PLC) unit={unit}")
        status = m.register_to_int16(rx.registers[m.RX_ROBOT_STATUS - m.RX_FIRST])
        error = m.register_to_int16(rx.registers[m.RX_ERROR_CODE - m.RX_FIRST])
        print(f"  estado       {m.STATUS_NAMES.get(status, status)} ({status})")
        print(f"  error        {m.ERROR_NAMES.get(error, error)} ({error})")
        print(f"  ACK seq      {m.register_to_int16(rx.registers[m.RX_ACK_SEQUENCE - m.RX_FIRST])}")
        last = m.register_to_int16(rx.registers[m.RX_LAST_COMMAND - m.RX_FIRST])
        print(f"  último cmd   {m.CMD_NAMES.get(last, last)} ({last})")
        print(f"  heartbeat    {m.register_to_int16(rx.registers[m.RX_ROBOT_HEARTBEAT - m.RX_FIRST])}")
        for i, address in enumerate(m.RX_ACTUALS):
            value = m.registers_to_real(
                rx.registers[address - m.RX_FIRST:address - m.RX_FIRST + 2]
            )
            print(f"  real J{i + 1}     {value:9.3f}")
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
