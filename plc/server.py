"""
Servidor Modbus TCP de la celda MyCobot (proceso de planta).

    python -m plc.server                     # simulado, 0.0.0.0:5020
    python -m plc.server --driver real --port 5020

El PLC (S7-1200 + MB_CLIENT) es el cliente: escribe TX y lee RX.
El servidor ejecuta los comandos sobre el robot y actualiza RX.

Puerto 502: en Linux requiere privilegios (< 1024). En la placa se resuelve con
`AmbientCapabilities=CAP_NET_BIND_SERVICE` en la unidad systemd, o usando 5020.
"""

from __future__ import annotations

import argparse
import logging
import signal
import sys

from pymodbus.server import StartTcpServer

from config.modbus_map import CMD_NAMES, ERROR_NAMES, STATUS_NAMES
from config.settings import Settings
from service.cell import RobotCell

log = logging.getLogger("cell.server")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=None, help="interfaz de escucha")
    parser.add_argument("--port", type=int, default=None, help="puerto Modbus")
    parser.add_argument("--driver", choices=("sim", "real"), default=None)
    parser.add_argument("--serial-port", default=None)
    return parser.parse_args(argv)


def build_settings(args: argparse.Namespace) -> Settings:
    # Settings.from_env ya valida el modo real; los argumentos mandan.
    import os

    if args.driver:
        os.environ["MYCOBOT_DRIVER"] = args.driver
    if args.serial_port:
        os.environ["MYCOBOT_SERIAL_PORT"] = args.serial_port
    settings = Settings.from_env()
    if args.host:
        settings = Settings(**{**settings.__dict__, "modbus_host": args.host})
    if args.port:
        settings = Settings(**{**settings.__dict__, "modbus_port": args.port})
    return settings


def main(argv: list[str] | None = None) -> int:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s | %(levelname)-7s | %(name)s | %(message)s",
    )
    args = parse_args(argv)
    settings = build_settings(args)

    if settings.driver == "real":
        log.warning(
            "MODO REAL: %s a %d baudios. Zona despejada y parada de "
            "emergencia accesible.",
            settings.serial_port,
            settings.baudrate,
        )

    cell = RobotCell(settings)
    cell.start()

    def _shutdown(signum, _frame):
        log.info("señal %s: parando celda", signum)
        cell.stop()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    snap = cell.snapshot()
    log.info(
        "celda %s | Modbus %s:%d | driver=%s | estado=%s",
        "REAL" if settings.driver == "real" else "SIMULADA",
        settings.modbus_host,
        settings.modbus_port,
        snap["driver"],
        snap["status"],
    )
    log.info(
        "mapa: TX 0..17 (CMD=%s), RX 100..117 (estado=%s, error=%s)",
        CMD_NAMES,
        STATUS_NAMES,
        ERROR_NAMES,
    )

    try:
        StartTcpServer(
            context=cell.context,
            address=(settings.modbus_host, settings.modbus_port),
        )
    except OSError as exc:
        log.error("no se pudo abrir %s:%d: %s",
                  settings.modbus_host, settings.modbus_port, exc)
        return 1
    finally:
        cell.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
