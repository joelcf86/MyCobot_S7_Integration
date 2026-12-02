"""
Mapa de registros Modbus TCP de la celda MyCobot 280 M5 <-> S7-1200.

Todo el mapa vive en *holding registers* (FC 3 lectura, FC 16 escritura) y se
direcciona en **0-based**: el registro 0 es el primer registro del bloque.
En TIA Portal, con `MB_CLIENT`, se direcciona con referencias 4xxxx:

    referencia TIA = 40001 + offset

    TX_COMMAND      offset 0    -> 40001
    TX_SEQUENCE_ID  offset 1    -> 40002
    ...
    RX_ROBOT_STATUS offset 100  -> 40101

El PLC es el **cliente** (maestro): escribe el bloque TX (0..17) y lee el bloque
RX (100..117). El servidor Python solo publica RX y nunca escribe TX.

Tipos:
  * INT      -> 1 registro, con signo (se codifica en complemento a dos)
  * REAL     -> 2 registros, IEEE-754 big-endian (palabra alta primero)
  * DINT     -> 2 registros, entero 32 bits big-endian
"""

# =====================================================
# CONFIGURACIÓN GENERAL
# =====================================================

MODBUS_HOST = "0.0.0.0"
MODBUS_PORT = 5020
MODBUS_DEVICE_ID = 1

# 132 registros cubren TX (0..17), hueco de diagnóstico y RX (100..117).
TOTAL_REGISTERS = 132

# Rango que el PLC escribe (FC 16) y que el servidor ignora como RX.
TX_FIRST = 0
TX_LAST = 17
TX_COUNT = TX_LAST - TX_FIRST + 1

# Rango que el PLC lee (FC 3).
RX_FIRST = 100
RX_LAST = 117
RX_COUNT = RX_LAST - RX_FIRST + 1

# =====================================================
# REGISTROS PLC -> PYTHON (ESCRITURA DEL PLC)
# =====================================================

TX_COMMAND = 0            # INT   código de comando (CMD_*)
TX_SEQUENCE_ID = 1        # INT   0..32767, incrementa en cada comando nuevo
TX_SPEED = 2              # INT   1..100 (% de velocidad)
TX_TARGET_1 = 3           # REAL  articulación 1 (grados) / X (mm)
TX_TARGET_2 = 5           # REAL  articulación 2 (grados) / Y (mm)
TX_TARGET_3 = 7           # REAL  articulación 3 (grados) / Z (mm)
TX_TARGET_4 = 9           # REAL  articulación 4 (grados) / RX (grados)
TX_TARGET_5 = 11          # REAL  articulación 5 (grados) / RY (grados)
TX_TARGET_6 = 13          # REAL  articulación 6 (grados) / RZ (grados)
TX_PLC_HEARTBEAT = 15     # INT   0..32767, el PLC lo incrementa cada segundo
TX_CONTROL_FLAGS = 17     # INT   bits FLAG_* (habilitación, reset)

TX_TARGETS = (TX_TARGET_1, TX_TARGET_2, TX_TARGET_3,
              TX_TARGET_4, TX_TARGET_5, TX_TARGET_6)

# =====================================================
# REGISTROS PYTHON -> PLC (LECTURA DEL PLC)
# =====================================================

RX_ROBOT_STATUS = 100     # INT   STATUS_*
RX_ACK_SEQUENCE = 101     # INT   último TX_SEQUENCE_ID aceptado
RX_ERROR_CODE = 102       # INT   ERROR_*
RX_ACTUAL_1 = 103         # REAL  articulación real 1 (grados)
RX_ACTUAL_2 = 105         # REAL  articulación real 2
RX_ACTUAL_3 = 107         # REAL  articulación real 3
RX_ACTUAL_4 = 109         # REAL  articulación real 4
RX_ACTUAL_5 = 111         # REAL  articulación real 5
RX_ACTUAL_6 = 113         # REAL  articulación real 6
RX_ROBOT_HEARTBEAT = 115  # INT   0..32767, el servidor lo incrementa cada segundo
RX_LAST_COMMAND = 117     # INT   último CMD_* aceptado

RX_ACTUALS = (RX_ACTUAL_1, RX_ACTUAL_2, RX_ACTUAL_3,
              RX_ACTUAL_4, RX_ACTUAL_5, RX_ACTUAL_6)

# =====================================================
# COMANDOS DEL ROBOT
# =====================================================

CMD_NONE = 0
CMD_HOME = 1
CMD_JOINT_MOVE = 2
CMD_CARTESIAN_MOVE = 3
CMD_STOP = 4
CMD_RESET = 5

CMD_NAMES = {
    CMD_NONE: "NONE",
    CMD_HOME: "HOME",
    CMD_JOINT_MOVE: "JOINT_MOVE",
    CMD_CARTESIAN_MOVE: "CARTESIAN_MOVE",
    CMD_STOP: "STOP",
    CMD_RESET: "RESET",
}

# =====================================================
# ESTADOS DEL ROBOT
# =====================================================

STATUS_INITIALIZING = 0
STATUS_READY = 1
STATUS_BUSY = 2
STATUS_DONE = 3
STATUS_ERROR = 4
STATUS_STOPPED = 5
STATUS_DISCONNECTED = 6

STATUS_NAMES = {
    STATUS_INITIALIZING: "INITIALIZING",
    STATUS_READY: "READY",
    STATUS_BUSY: "BUSY",
    STATUS_DONE: "DONE",
    STATUS_ERROR: "ERROR",
    STATUS_STOPPED: "STOPPED",
    STATUS_DISCONNECTED: "DISCONNECTED",
}

# =====================================================
# CÓDIGOS DE ERROR
# =====================================================

ERROR_NONE = 0
ERROR_NOT_ENABLED = 1        # comando de movimiento con FLAG_ENABLE a 0
ERROR_INVALID_TARGET = 2     # NaN/inf, o menos de 6 valores válidos
ERROR_OUT_OF_RANGE = 3       # fuera de los límites articulares
ERROR_DRIVER = 4             # fallo del driver (serial, robot apagado)
ERROR_MOTION_TIMEOUT = 5     # el robot no terminó el movimiento a tiempo
ERROR_UNSUPPORTED = 6        # comando no soportado por el driver
ERROR_HEARTBEAT_LOST = 7     # el PLC dejó de refrescar el heartbeat

ERROR_NAMES = {
    ERROR_NONE: "NONE",
    ERROR_NOT_ENABLED: "NOT_ENABLED",
    ERROR_INVALID_TARGET: "INVALID_TARGET",
    ERROR_OUT_OF_RANGE: "OUT_OF_RANGE",
    ERROR_DRIVER: "DRIVER",
    ERROR_MOTION_TIMEOUT: "MOTION_TIMEOUT",
    ERROR_UNSUPPORTED: "UNSUPPORTED",
    ERROR_HEARTBEAT_LOST: "HEARTBEAT_LOST",
}

# =====================================================
# FLAGS DE CONTROL (bitfield en TX_CONTROL_FLAGS)
# =====================================================

FLAG_ENABLE = 0       # bit 0: habilita movimiento
FLAG_RESET = 1        # bit 1: limpia error/estado
FLAG_RESERVED_2 = 2
FLAG_RESERVED_3 = 3

FLAG_ENABLE_MASK = 1 << FLAG_ENABLE
FLAG_RESET_MASK = 1 << FLAG_RESET

# =====================================================
# CONFIGURACIÓN DE COMUNICACIÓN
# =====================================================

POLL_INTERVAL = 0.1          # s, periodo del bucle de la celda
COMMUNICATION_TIMEOUT = 2.0  # s, timeout de socket Modbus (cliente)
HEARTBEAT_TIMEOUT = 3.0      # s, sin cambio de heartbeat -> parada
MOTION_TIMEOUT = 60.0        # s, movimiento colgado -> error

# =====================================================
# CONVERSIÓN DE DATOS
# =====================================================

REGISTER_SIZE = 16
REAL_REGISTER_SIZE = 2
DINT_REGISTER_SIZE = 2

INT16_MIN = -32768
INT16_MAX = 32767
INT16_MOD = 1 << 16

JOINT_MIN = (-170.0, -135.0, -150.0, -145.0, -170.0, -180.0)
JOINT_MAX = (170.0, 135.0, 150.0, 145.0, 170.0, 180.0)


# =====================================================
# CODECS (INT16 / REAL / DINT)
# =====================================================

def int16_to_register(value: int) -> int:
    """Convierte un entero con signo al patrón de 16 bits sin signo."""
    value = int(value)
    if not INT16_MIN <= value <= INT16_MAX:
        raise ValueError(f"INT16 fuera de rango: {value}")
    return value & 0xFFFF


def register_to_int16(register: int) -> int:
    """Interpreta un registro (0..65535) como entero con signo."""
    register = int(register) & 0xFFFF
    return register - INT16_MOD if register >= 0x8000 else register


def real_to_registers(value: float) -> list[int]:
    """REAL IEEE-754 big-endian -> [palabra alta, palabra baja]."""
    import struct

    high, low = struct.unpack(">HH", struct.pack(">f", float(value)))
    return [high, low]


def registers_to_real(registers: list[int]) -> float:
    """[palabra alta, palabra baja] big-endian -> REAL."""
    import struct

    if len(registers) != 2:
        raise ValueError("un REAL ocupa exactamente 2 registros")
    return struct.unpack(">f", struct.pack(">HH", int(registers[0]) & 0xFFFF,
                                           int(registers[1]) & 0xFFFF))[0]


def dint_to_registers(value: int) -> list[int]:
    """DINT big-endian -> [palabra alta, palabra baja]."""
    import struct

    high, low = struct.unpack(">HH", struct.pack(">i", int(value)))
    return [high, low]


def registers_to_dint(registers: list[int]) -> int:
    """[palabra alta, palabra baja] big-endian -> DINT."""
    import struct

    if len(registers) != 2:
        raise ValueError("un DINT ocupa exactamente 2 registros")
    return struct.unpack(">i", struct.pack(">HH", int(registers[0]) & 0xFFFF,
                                           int(registers[1]) & 0xFFFF))[0]
