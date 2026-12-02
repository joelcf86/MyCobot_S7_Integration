"""
Drivers del MyCobot 280 M5.

`SimulatedRobotDriver` reproduce la cinemática articular (interpolación a
velocidad limitada) para desarrollo, tests y gemelo digital sin hardware.

`PymycobotDriver` habla con el robot real por USB-serial usando `pymycobot`.
Nunca se instancia si `Settings.from_env()` no autoriza el modo real.
"""

from __future__ import annotations

import math
import threading
import time
from abc import ABC, abstractmethod

from config.modbus_map import JOINT_MAX, JOINT_MIN


class RobotError(RuntimeError):
    """Fallo de comunicación o del firmware del robot."""


class RobotDriver(ABC):
    name = "abstract"

    @abstractmethod
    def connect(self) -> None: ...

    @abstractmethod
    def close(self) -> None: ...

    @property
    @abstractmethod
    def connected(self) -> bool: ...

    @abstractmethod
    def get_angles(self) -> list[float]: ...

    @abstractmethod
    def move_joints(self, angles: list[float], speed: int) -> None: ...

    def move_coords(self, coords: list[float], speed: int) -> None:
        raise NotImplementedError("movimiento cartesiano no soportado")

    @abstractmethod
    def stop(self) -> None: ...

    @abstractmethod
    def is_moving(self) -> bool: ...

    def home(self, speed: int) -> None:
        self.move_joints([0.0] * 6, speed)

    def tick(self, _dt: float) -> None:  # solo el simulador lo necesita
        return None


class SimulatedRobotDriver(RobotDriver):
    name = "sim"

    def __init__(self, angles: list[float] | None = None,
                 deg_per_s_at_100: float = 120.0) -> None:
        self._angles = [float(a) for a in (angles or [0.0] * 6)]
        self._target = list(self._angles)
        self._deg_per_s_at_100 = deg_per_s_at_100
        self._speed = 50
        self._moving = False
        self._connected = False
        self._lock = threading.RLock()
        self._last_tick = time.monotonic()

    def connect(self) -> None:
        self._connected = True
        self._last_tick = time.monotonic()

    def close(self) -> None:
        self._connected = False
        self._moving = False

    @property
    def connected(self) -> bool:
        return self._connected

    def get_angles(self) -> list[float]:
        with self._lock:
            return [round(a, 4) for a in self._angles]

    def move_joints(self, angles: list[float], speed: int) -> None:
        with self._lock:
            self._target = [float(a) for a in angles]
            self._speed = max(1, min(100, int(speed)))
            self._moving = self._target != self._angles

    def move_coords(self, coords: list[float], speed: int) -> None:
        raise NotImplementedError(
            "el simulador solo reproduce control articular"
        )

    def stop(self) -> None:
        with self._lock:
            self._target = list(self._angles)
            self._moving = False

    def is_moving(self) -> bool:
        with self._lock:
            return self._moving

    def tick(self, dt: float) -> None:
        with self._lock:
            if not self._moving:
                return
            step = self._deg_per_s_at_100 * (self._speed / 100.0) * max(dt, 0.0)
            moving = False
            for i in range(6):
                diff = self._target[i] - self._angles[i]
                if abs(diff) <= step:
                    self._angles[i] = self._target[i]
                else:
                    self._angles[i] += math.copysign(step, diff)
                    moving = True
            self._moving = moving


class PymycobotDriver(RobotDriver):
    name = "real"

    def __init__(self, port: str, baudrate: int = 115200) -> None:
        self._port = port
        self._baudrate = int(baudrate)
        self._robot = None
        self._lock = threading.RLock()
        self._moving_until = 0.0

    def connect(self) -> None:
        try:
            from pymycobot.mycobot import MyCobot
        except ImportError as exc:  # pragma: no cover
            raise RobotError(f"pymycobot no instalado: {exc}") from exc

        try:
            robot = MyCobot(self._port, self._baudrate)
            if not robot.is_power_on():
                robot.power_on()
                time.sleep(0.5)
            self._robot = robot
        except Exception as exc:  # pragma: no cover - hardware
            raise RobotError(f"no se pudo abrir {self._port}: {exc}") from exc

    def close(self) -> None:
        with self._lock:
            if self._robot is not None:
                try:
                    self._robot.stop()
                except Exception:  # pragma: no cover
                    pass
            self._robot = None

    @property
    def connected(self) -> bool:
        return self._robot is not None

    def _require(self):
        if self._robot is None:
            raise RobotError("robot no conectado")
        return self._robot

    def get_angles(self) -> list[float]:
        with self._lock:
            robot = self._require()
            try:
                angles = robot.get_angles()
            except Exception as exc:  # pragma: no cover - hardware
                raise RobotError(f"get_angles: {exc}") from exc
        if not angles or len(angles) != 6 or any(a is None for a in angles):
            raise RobotError(f"get_angles devolvió {angles!r}")
        return [float(a) for a in angles]

    def move_joints(self, angles: list[float], speed: int) -> None:
        with self._lock:
            robot = self._require()
            try:
                robot.send_angles([float(a) for a in angles], int(speed))
            except Exception as exc:  # pragma: no cover - hardware
                raise RobotError(f"send_angles: {exc}") from exc
            # Margen para que el firmware empiece a moverse antes de consultar.
            self._moving_until = time.monotonic() + 1.0

    def move_coords(self, coords: list[float], speed: int) -> None:
        with self._lock:
            robot = self._require()
            try:
                robot.send_coords([float(c) for c in coords], int(speed), 1)
            except Exception as exc:  # pragma: no cover - hardware
                raise RobotError(f"send_coords: {exc}") from exc
            self._moving_until = time.monotonic() + 1.0

    def stop(self) -> None:
        with self._lock:
            if self._robot is None:
                return
            try:
                self._robot.stop()
            except Exception as exc:  # pragma: no cover - hardware
                raise RobotError(f"stop: {exc}") from exc

    def is_moving(self) -> bool:
        with self._lock:
            robot = self._require()
            try:
                state = robot.is_moving()
            except Exception:
                return time.monotonic() < self._moving_until
            if state in (0, 1):
                return bool(state)
            return time.monotonic() < self._moving_until


def build_driver(settings) -> RobotDriver:
    if settings.driver == "real":
        return PymycobotDriver(settings.serial_port, settings.baudrate)
    return SimulatedRobotDriver()


def clamp_joint(index: int, value: float) -> float:
    return max(JOINT_MIN[index], min(JOINT_MAX[index], value))
