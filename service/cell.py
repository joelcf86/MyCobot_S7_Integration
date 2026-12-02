"""
Lógica de la celda: puente entre los registros Modbus y el robot.

- El PLC escribe el bloque TX (comandos) y lee el bloque RX (estado).
- Este bucle es el **único** escritor de RX: evita carreras y refleja siempre
  el estado real del driver.
- Seguridad: si el heartbeat del PLC deja de cambiar durante
  `heartbeat_timeout`, se para el robot y se publica `DISCONNECTED`.
- Los errores quedan enclavados hasta `CMD_RESET` o `FLAG_RESET`.

Se puede usar de dos formas:
  * `RobotCell(settings).start()`  -> hilo propio (producción)
  * `cell.step()`                  -> avance manual (tests, sin dormir)
"""

from __future__ import annotations

import math
import threading
import time

from pymodbus.datastore import (
    ModbusSequentialDataBlock,
    ModbusServerContext,
    ModbusSlaveContext,
)

from config.modbus_map import (
    CMD_CARTESIAN_MOVE,
    CMD_HOME,
    CMD_JOINT_MOVE,
    CMD_NAMES,
    CMD_NONE,
    CMD_RESET,
    CMD_STOP,
    ERROR_DRIVER,
    ERROR_HEARTBEAT_LOST,
    ERROR_INVALID_TARGET,
    ERROR_MOTION_TIMEOUT,
    ERROR_NAMES,
    ERROR_NONE,
    ERROR_NOT_ENABLED,
    ERROR_OUT_OF_RANGE,
    ERROR_UNSUPPORTED,
    FLAG_ENABLE_MASK,
    FLAG_RESET_MASK,
    JOINT_MAX,
    JOINT_MIN,
    RX_ACK_SEQUENCE,
    RX_ACTUALS,
    RX_ERROR_CODE,
    RX_LAST_COMMAND,
    RX_ROBOT_HEARTBEAT,
    RX_ROBOT_STATUS,
    STATUS_BUSY,
    STATUS_DISCONNECTED,
    STATUS_DONE,
    STATUS_ERROR,
    STATUS_INITIALIZING,
    STATUS_NAMES,
    STATUS_READY,
    STATUS_STOPPED,
    TOTAL_REGISTERS,
    TX_COMMAND,
    TX_CONTROL_FLAGS,
    TX_FIRST,
    TX_LAST,
    TX_PLC_HEARTBEAT,
    TX_SEQUENCE_ID,
    TX_SPEED,
    TX_TARGETS,
    int16_to_register,
    real_to_registers,
    register_to_int16,
    registers_to_real,
)
from robot.driver import RobotDriver, RobotError, build_driver


class RobotCell:
    def __init__(self, settings, driver: RobotDriver | None = None) -> None:
        self.settings = settings
        self.driver = driver or build_driver(settings)

        # pymodbus >= 3.8 numera el datastore desde 1: con el bloque en 1, la
        # dirección Modbus 0 cae en values[0] y la 100 en values[100].
        self.block = ModbusSequentialDataBlock(1, [0] * TOTAL_REGISTERS)
        slave = ModbusSlaveContext(hr=self.block)
        self.context = ModbusServerContext(
            slaves={1: slave, 255: slave}, single=False
        )

        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

        self.status = STATUS_INITIALIZING
        self.error = ERROR_NONE
        self.ack_sequence = 0
        self.last_command = CMD_NONE
        self.joints = [0.0] * 6
        self.speed = 0

        self._last_seq = 0
        # El registro TX arranca a 0; un 0 leído no es un latido del PLC, por
        # eso el valor inicial ya es 0 y solo un cambio posterior (0 -> n) pone
        # el enlace como vivo. Sin PLC conectado la celda queda DISCONNECTED.
        self._last_heartbeat = 0
        self._heartbeat_at = 0.0
        self._plc_alive = False
        self._motion_deadline = 0.0
        self._robot_heartbeat = 0
        self._heartbeat_emitted_at = 0.0
        self._last_step = 0.0

    # ------------------------------------------------------------------ ciclo
    def start(self) -> None:
        try:
            self.driver.connect()
        except RobotError as exc:
            self._latch(ERROR_DRIVER, f"driver: {exc}")
        self._last_step = time.monotonic()
        self._heartbeat_at = time.monotonic()
        self._heartbeat_emitted_at = time.monotonic()
        self._thread = threading.Thread(
            target=self._run, name="robot-cell", daemon=True
        )
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.wait(self.settings.poll_interval):
            try:
                self.step()
            except Exception as exc:  # pragma: no cover - salvaguarda
                self._latch(ERROR_DRIVER, f"bucle: {exc}")

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        try:
            self.driver.close()
        finally:
            with self._lock:
                self.status = STATUS_DISCONNECTED
                self._write_rx()

    # ------------------------------------------------------------------ paso
    def step(self, dt: float | None = None) -> None:
        now = time.monotonic()
        if dt is None:
            dt = max(0.0, now - self._last_step)
        self._last_step = now

        self.driver.tick(dt)

        tx = list(self.block.values[TX_FIRST:TX_LAST + 1])

        self._update_heartbeat(tx, now)

        flags = register_to_int16(tx[TX_CONTROL_FLAGS])
        command = register_to_int16(tx[TX_COMMAND])
        sequence = register_to_int16(tx[TX_SEQUENCE_ID])
        speed = register_to_int16(tx[TX_SPEED])
        raw_targets = [registers_to_real(tx[a:a + 2]) for a in TX_TARGETS]

        if flags & FLAG_RESET_MASK:
            self._clear_error()

        # Sin heartbeat vivo no se ejecutan ni se confirman comandos: el PLC
        # ve DISCONNECTED y debe esperar a que el enlace vuelva. El comando
        # pendiente se ejecuta en el primer paso con heartbeat (los registros TX
        # son vivos: el PLC los refresca en cada ciclo).
        if self._plc_alive:
            if command == CMD_RESET:
                if sequence != self._last_seq:
                    self._last_seq = sequence
                    self.ack_sequence = sequence
                    self.last_command = CMD_RESET
                    self._clear_error()
            elif command != CMD_NONE and sequence != self._last_seq:
                self._last_seq = sequence
                self.ack_sequence = sequence
                self.last_command = command
                self._dispatch(command, speed, raw_targets, flags)

        self._refresh_motion(now)
        self._refresh_joints()

        if now - self._heartbeat_emitted_at >= 1.0:
            self._heartbeat_emitted_at = now
            self._robot_heartbeat = (self._robot_heartbeat + 1) % 32768

        with self._lock:
            self._write_rx()

    # ------------------------------------------------------------- heartbeat
    def _update_heartbeat(self, tx: list[int], now: float) -> None:
        heartbeat = register_to_int16(tx[TX_PLC_HEARTBEAT])

        if heartbeat != self._last_heartbeat:
            self._last_heartbeat = heartbeat
            self._heartbeat_at = now
            if not self._plc_alive:
                self._plc_alive = True
                if self.status in (STATUS_INITIALIZING, STATUS_DISCONNECTED):
                    self.status = STATUS_READY
                if self.error == ERROR_HEARTBEAT_LOST:
                    self.error = ERROR_NONE
            return

        if self._plc_alive and (now - self._heartbeat_at) > self.settings.heartbeat_timeout:
            self._plc_alive = False
            try:
                self.driver.stop()
            except RobotError:
                pass
            self.status = STATUS_DISCONNECTED
            self.error = ERROR_HEARTBEAT_LOST
            return

        # Nunca hubo latido (el registro TX sigue en su valor inicial): con el
        # enlace caído desde el arranque la celda queda DISCONNECTED y no en
        # INITIALIZING.
        if (not self._plc_alive and self._heartbeat_at
                and self.status == STATUS_INITIALIZING
                and now - self._heartbeat_at > self.settings.heartbeat_timeout):
            self.status = STATUS_DISCONNECTED
            self.error = ERROR_HEARTBEAT_LOST

    # --------------------------------------------------------------- comandos
    def _dispatch(self, command: int, speed: int, targets: list[float],
                  flags: int) -> None:
        if not self._plc_alive:
            return

        if command == CMD_STOP:
            try:
                self.driver.stop()
                self.status = STATUS_STOPPED
            except RobotError as exc:
                self._latch(ERROR_DRIVER, str(exc))
            return

        if command not in (CMD_HOME, CMD_JOINT_MOVE, CMD_CARTESIAN_MOVE):
            self._latch(ERROR_UNSUPPORTED, f"comando {command}")
            return

        if self.error not in (ERROR_NONE, ERROR_HEARTBEAT_LOST):
            # Error enclavado: el PLC debe enviar RESET antes de moverse.
            self.status = STATUS_ERROR
            return

        if not flags & FLAG_ENABLE_MASK:
            self._latch(ERROR_NOT_ENABLED, "FLAG_ENABLE=0")
            return

        speed = max(1, min(int(speed), self.settings.max_speed, 100))
        self.speed = speed

        if command == CMD_HOME:
            targets = [0.0] * 6
        elif command == CMD_JOINT_MOVE:
            if not self._valid_targets(targets):
                return

        try:
            if command == CMD_CARTESIAN_MOVE:
                self.driver.move_coords(targets, speed)
            else:
                self.driver.move_joints(targets, speed)
        except NotImplementedError as exc:
            self._latch(ERROR_UNSUPPORTED, str(exc))
            return
        except RobotError as exc:
            self._latch(ERROR_DRIVER, str(exc))
            return
        except ValueError as exc:
            self._latch(ERROR_INVALID_TARGET, str(exc))
            return

        self.error = ERROR_NONE
        self.status = STATUS_BUSY
        self._motion_deadline = time.monotonic() + self.settings.motion_timeout

    def _valid_targets(self, targets: list[float]) -> bool:
        if len(targets) != 6:
            self._latch(ERROR_INVALID_TARGET, "se requieren 6 objetivos")
            return False
        for i, value in enumerate(targets):
            if not math.isfinite(value):
                self._latch(ERROR_INVALID_TARGET, f"J{i + 1} no finito")
                return False
            if not (JOINT_MIN[i] - 1e-3) <= value <= (JOINT_MAX[i] + 1e-3):
                self._latch(
                    ERROR_OUT_OF_RANGE,
                    f"J{i + 1}={value:.2f} fuera de "
                    f"[{JOINT_MIN[i]}, {JOINT_MAX[i]}]",
                )
                return False
        return True

    # ---------------------------------------------------------------- estados
    def _refresh_motion(self, now: float) -> None:
        if self.status != STATUS_BUSY:
            return
        try:
            moving = self.driver.is_moving()
        except RobotError as exc:
            self._latch(ERROR_DRIVER, str(exc))
            return

        if not moving:
            self.status = STATUS_DONE
        elif now > self._motion_deadline:
            try:
                self.driver.stop()
            except RobotError:
                pass
            self._latch(ERROR_MOTION_TIMEOUT, "movimiento sin terminar")

    def _refresh_joints(self) -> None:
        try:
            angles = self.driver.get_angles()
        except RobotError as exc:
            self._latch(ERROR_DRIVER, str(exc))
            return
        except Exception as exc:  # pragma: no cover - salvaguarda
            self._latch(ERROR_DRIVER, str(exc))
            return

        if len(angles) == 6:
            self.joints = [float(a) for a in angles]
        # Solo sale de INITIALIZING cuando el driver está conectado y el PLC
        # está latiendo: sin latido la celda queda DISCONNECTED.
        if (self.status == STATUS_INITIALIZING and self.driver.connected
                and self._plc_alive):
            self.status = STATUS_READY

    def _latch(self, code: int, message: str = "") -> None:
        with self._lock:
            self.error = code
            self.status = STATUS_ERROR
            self.speed = 0
            self._message = message

    def _clear_error(self) -> None:
        self.error = ERROR_NONE
        self._message = ""
        if self._plc_alive:
            self.status = STATUS_READY

    # ------------------------------------------------------------------ RX
    def _write_rx(self) -> None:
        values = self.block.values
        values[RX_ROBOT_STATUS] = int16_to_register(self.status)
        values[RX_ACK_SEQUENCE] = int16_to_register(self.ack_sequence & 0x7FFF)
        values[RX_ERROR_CODE] = int16_to_register(self.error)
        for i, address in enumerate(RX_ACTUALS):
            high, low = real_to_registers(self.joints[i])
            values[address] = high
            values[address + 1] = low
        values[RX_ROBOT_HEARTBEAT] = int16_to_register(self._robot_heartbeat)
        values[RX_LAST_COMMAND] = int16_to_register(self.last_command)

    # -------------------------------------------------------------- snapshot
    def snapshot(self) -> dict:
        with self._lock:
            now = time.monotonic()
            return {
                "ts": time.time(),
                "status": STATUS_NAMES.get(self.status, str(self.status)),
                "status_code": self.status,
                "error": ERROR_NAMES.get(self.error, str(self.error)),
                "error_code": self.error,
                "message": getattr(self, "_message", ""),
                "joints": list(self.joints),
                "ack_sequence": self.ack_sequence,
                "last_command": CMD_NAMES.get(self.last_command, str(self.last_command)),
                "last_command_code": self.last_command,
                "speed": self.speed,
                "plc_alive": self._plc_alive,
                "heartbeat_age_s": round(now - self._heartbeat_at, 3),
                "robot_heartbeat": self._robot_heartbeat,
                "driver": self.driver.name,
                "driver_connected": self.driver.connected,
                "moving": self.status == STATUS_BUSY,
            }
