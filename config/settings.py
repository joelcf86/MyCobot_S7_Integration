"""
Configuración de la celda, tomada del entorno con valores por defecto seguros.

Regla de seguridad: el driver real (mover el robot de verdad) exige
`MYCOBOT_DRIVER=real` **y** `MYCOBOT_ALLOW_REAL=1`. Sin ambas, arranca simulado.
"""

from __future__ import annotations

import os
from dataclasses import dataclass


def _env_int(name: str, default: int) -> int:
    raw = os.environ.get(name)
    return int(raw) if raw not in (None, "") else default


def _env_float(name: str, default: float) -> float:
    raw = os.environ.get(name)
    return float(raw) if raw not in (None, "") else default


@dataclass(frozen=True)
class Settings:
    # Modbus
    modbus_host: str = "0.0.0.0"        # escucha del servidor
    modbus_port: int = 5020
    modbus_client_host: str = "127.0.0.1"  # a dónde conecta la API
    modbus_unit: int = 1

    # Robot
    driver: str = "sim"                 # "sim" | "real"
    serial_port: str = "/dev/ttyUSB0"
    baudrate: int = 115200
    max_speed: int = 60                 # % máximo permitido por seguridad

    # Bucle de control
    poll_interval: float = 0.1
    heartbeat_timeout: float = 3.0
    motion_timeout: float = 60.0

    # API / gemelo digital
    api_host: str = "0.0.0.0"
    api_port: int = 8000

    @property
    def joint_limits_source(self) -> tuple[tuple[float, float], ...]:
        from config.modbus_map import JOINT_MIN, JOINT_MAX

        return tuple(zip(JOINT_MIN, JOINT_MAX))

    @classmethod
    def from_env(cls) -> "Settings":
        driver = os.environ.get("MYCOBOT_DRIVER", "sim").strip().lower()
        if driver not in ("sim", "real"):
            raise ValueError("MYCOBOT_DRIVER debe ser 'sim' o 'real'")
        if driver == "real" and os.environ.get("MYCOBOT_ALLOW_REAL") != "1":
            raise RuntimeError(
                "Driver real bloqueado: define MYCOBOT_ALLOW_REAL=1 de forma "
                "explícita y comprueba la zona de trabajo y la parada de "
                "emergencia antes de mover el robot."
            )
        return cls(
            modbus_host=os.environ.get("MODBUS_HOST", "0.0.0.0"),
            modbus_port=_env_int("MODBUS_PORT", 5020),
            modbus_client_host=os.environ.get("MODBUS_CLIENT_HOST", "127.0.0.1"),
            modbus_unit=_env_int("MODBUS_UNIT", 1),
            driver=driver,
            serial_port=os.environ.get("MYCOBOT_SERIAL_PORT", "/dev/ttyUSB0"),
            baudrate=_env_int("MYCOBOT_BAUDRATE", 115200),
            max_speed=_env_int("MYCOBOT_MAX_SPEED", 60),
            poll_interval=_env_float("CELL_POLL_INTERVAL", 0.1),
            heartbeat_timeout=_env_float("CELL_HEARTBEAT_TIMEOUT", 3.0),
            motion_timeout=_env_float("CELL_MOTION_TIMEOUT", 60.0),
            api_host=os.environ.get("API_HOST", "0.0.0.0"),
            api_port=_env_int("API_PORT", 8000),
        )
