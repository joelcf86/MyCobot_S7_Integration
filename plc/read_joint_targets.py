"""
Lee los objetivos articulares que el PLC escribe en el bloque TX.

    python -m plc.read_joint_targets [host] [puerto] [unit]

Es el equivalente exacto de la lectura que hace la celda: 6 REAL big-endian
en las direcciones 3, 5, 7, 9, 11 y 13.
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
        response = client.read_holding_registers(
            address=m.TX_TARGETS[0],
            count=m.TX_TARGETS[-1] - m.TX_TARGETS[0] + 2,
            slave=unit,
        )
        if response.isError():
            print(f"error de lectura: {response}", file=sys.stderr)
            return 1

        base = m.TX_TARGETS[0]
        print("OBJETIVOS ARTICULARES ESCRITOS POR EL PLC")
        for index, address in enumerate(m.TX_TARGETS):
            offset = address - base
            angle = m.registers_to_real(response.registers[offset:offset + 2])
            print(f"  J{index + 1}: {angle:9.3f} grados")
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
