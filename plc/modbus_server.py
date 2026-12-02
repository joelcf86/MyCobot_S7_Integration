

"""
Servidor Modbus TCP
S7-1200 <-> Python <-> myCobot 280-MS
"""

import logging

from pymodbus.server import StartTcpServer
from pymodbus.datastore import (
    ModbusSequentialDataBlock,
    ModbusDeviceContext,
    ModbusServerContext,
)

from config.modbus_map import (
    MODBUS_HOST,
    MODBUS_PORT,
    TOTAL_REGISTERS,
    MODBUS_DEVICE_ID,
)

# =====================================================
# CONFIGURACIÓN
# =====================================================

# Puerto temporal para pruebas locales.
# Después utilizaremos el puerto 502 para el PLC.
SERVER_PORT = MODBUS_PORT

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s | %(levelname)s | %(message)s",
)

logger = logging.getLogger("MyCobot_Modbus")


# =====================================================
# CREACIÓN DEL MAPA DE REGISTROS
# =====================================================

def create_modbus_context():

    # Se inicia en dirección 1 porque ModbusDeviceContext
    # aplica un desplazamiento interno de una dirección.
    holding_registers = ModbusSequentialDataBlock(
        1,
        [0] * TOTAL_REGISTERS
    )

    device = ModbusDeviceContext(
        hr=holding_registers
    )

    context = ModbusServerContext(
        devices={
            1: device,
            255: device
        },
    single=False
)

    return context


# =====================================================
# INICIALIZACIÓN DEL SERVIDOR
# =====================================================

def main():

    context = create_modbus_context()

    logger.info("--------------------------------------")
    logger.info("       MYCOBOT MODBUS TCP SERVER")
    logger.info("--------------------------------------")
    logger.info("Host: %s", MODBUS_HOST)
    logger.info("Puerto: %s", SERVER_PORT)
    logger.info("Device ID: %s", MODBUS_DEVICE_ID)
    logger.info("Registros: %s", TOTAL_REGISTERS)
    logger.info("--------------------------------------")

    try:
        StartTcpServer(
            context=context,
            address=(MODBUS_HOST, SERVER_PORT)
        )

    except KeyboardInterrupt:
        logger.info("Servidor detenido por el usuario.")

    except Exception:
        logger.exception("Error al iniciar el servidor Modbus.")


if __name__ == "__main__":
    main()
