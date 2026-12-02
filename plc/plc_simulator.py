"""
Simulador del PLC S7-1200 (cliente Modbus TCP) para probar la celda sin PLC.

Hace exactamente lo que hará el PLC con MB_CLIENT:

  * escribe el bloque TX (0..17) a 5 Hz, incrementando el heartbeat cada segundo;
  * lee el bloque RX (100..117) y muestra los cambios de estado;
  * opcionalmente envía un comando con un `sequence_id` nuevo.

Ejemplos:

    # solo heartbeat + vigilancia (equivale al PLC en reposo)
    python -m plc.plc_simulator --watch

    # mover a una pose articular
    python -m plc.plc_simulator --command joint \
        --targets 10 -20 15 0 30 0 --speed 40

    # secuencia de proceso completa: agarre y transporte de pieza
    python -m plc.plc_simulator --sequence picking

    # la misma secuencia en bucle (ciclo continuo de producción)
    python -m plc.plc_simulator --sequence picking --loop

    # ciclo de inspección de caras de la pieza
    python -m plc.plc_simulator --sequence inspection

    # probar la parada por pérdida de heartbeat (deja de refrescarlo)
    python -m plc.plc_simulator --command home --hold 2 --no-heartbeat

Cada paso de la secuencia espera el DONE del servidor antes de pasar al
siguiente, exactamente como lo haría el PLC real con MB_CLIENT: un comando,
su `sequence_id`, el ACK y el estado en DONE.

El PLC real hace lo mismo desde TIA Portal con MB_CLIENT; ver docs/plc-tia.md.
"""

from __future__ import annotations

import argparse
import sys
import time

from pymodbus.client import ModbusTcpClient

from config import modbus_map as m


def build_tx(heartbeat: int, command: int, sequence: int, speed: int,
             targets: list[float], flags: int) -> list[int]:
    """Construye los 18 registros del bloque TX tal como los escribe el PLC."""
    values = [0] * m.TX_COUNT
    values[m.TX_COMMAND] = m.int16_to_register(command)
    values[m.TX_SEQUENCE_ID] = m.int16_to_register(sequence & 0x7FFF)
    values[m.TX_SPEED] = m.int16_to_register(speed)
    for i, address in enumerate(m.TX_TARGETS):
        high, low = m.real_to_registers(targets[i])
        values[address] = high
        values[address + 1] = low
    values[m.TX_PLC_HEARTBEAT] = m.int16_to_register(heartbeat)
    values[m.TX_CONTROL_FLAGS] = m.int16_to_register(flags)
    return values


def decode_rx(registers: list[int]) -> dict:
    offset = m.RX_FIRST
    return {
        "status": m.register_to_int16(registers[m.RX_ROBOT_STATUS - offset]),
        "ack": m.register_to_int16(registers[m.RX_ACK_SEQUENCE - offset]),
        "error": m.register_to_int16(registers[m.RX_ERROR_CODE - offset]),
        "joints": [
            m.registers_to_real(registers[a - offset:a - offset + 2])
            for a in m.RX_ACTUALS
        ],
        "heartbeat": m.register_to_int16(
            registers[m.RX_ROBOT_HEARTBEAT - offset]
        ),
        "last_command": m.register_to_int16(
            registers[m.RX_LAST_COMMAND - offset]
        ),
    }


def print_state(rx: dict) -> None:
    status = m.STATUS_NAMES.get(rx["status"], str(rx["status"]))
    error = m.ERROR_NAMES.get(rx["error"], str(rx["error"]))
    command = m.CMD_NAMES.get(rx["last_command"], str(rx["last_command"]))
    joints = " ".join(f"{value:7.2f}" for value in rx["joints"])
    print(
        f"[{time.strftime('%H:%M:%S')}] {status:<12} error={error:<14} "
        f"cmd={command:<12} ack={rx['ack']:<4} robot_hb={rx['heartbeat']:<5} "
        f"J=[{joints}]"
    )


def parse_targets(raw: list[str] | None) -> list[float]:
    if not raw:
        return [0.0] * 6
    if len(raw) != 6:
        raise SystemExit("--targets requiere exactamente 6 valores (grados)")
    return [float(value) for value in raw]


# Secuencias de proceso predefinidas: cada paso es una orden que el PLC mantiene
# en TX hasta que el servidor confirma con AckSequence y llega a DONE. Las
# pausas (dwell) simulan el tiempo de la herramienta (pinza, inspección, etc.).
SEQUENCES: dict[str, list[dict]] = {
    # Ciclo completo de agarre y transporte de una pieza
    "picking": [
        {"label": "home / referencia", "command": m.CMD_HOME, "speed": 40,
         "dwell": 1.0},
        {"label": "aproximar sobre la pieza", "command": m.CMD_JOINT_MOVE,
         "targets": [0, -45, 50, 0, 40, 0], "speed": 40, "dwell": 0.8},
        {"label": "descender y cerrar pinza", "command": m.CMD_JOINT_MOVE,
         "targets": [0, -30, 30, 0, 55, 0], "speed": 25, "dwell": 2.0},
        {"label": "elevar con la pieza", "command": m.CMD_JOINT_MOVE,
         "targets": [0, -45, 50, 0, 40, 0], "speed": 30, "dwell": 0.8},
        {"label": "transportar a la zona de destino",
         "command": m.CMD_JOINT_MOVE, "targets": [90, -45, 50, 0, 40, 0],
         "speed": 40, "dwell": 0.8},
        {"label": "descender y soltar", "command": m.CMD_JOINT_MOVE,
         "targets": [90, -30, 30, 0, 55, 0], "speed": 25, "dwell": 2.0},
        {"label": "elevar sin carga", "command": m.CMD_JOINT_MOVE,
         "targets": [90, -45, 50, 0, 40, 0], "speed": 30, "dwell": 0.8},
        {"label": "regreso a la zona de partida",
         "command": m.CMD_JOINT_MOVE, "targets": [0, -45, 50, 0, 40, 0],
         "speed": 40, "dwell": 0.8},
        {"label": "home / fin de ciclo", "command": m.CMD_HOME, "speed": 40,
         "dwell": 1.5},
    ],
    # Inspección de las caras de la pieza (visita puntos de la trayectoria)
    "inspection": [
        {"label": "home / referencia", "command": m.CMD_HOME, "speed": 40,
         "dwell": 1.0},
        {"label": "cara frontal", "command": m.CMD_JOINT_MOVE,
         "targets": [0, -40, 45, 0, 35, 0], "speed": 30, "dwell": 2.0},
        {"label": "cara derecha", "command": m.CMD_JOINT_MOVE,
         "targets": [60, -40, 45, 0, 35, 0], "speed": 30, "dwell": 2.0},
        {"label": "cara izquierda", "command": m.CMD_JOINT_MOVE,
         "targets": [-60, -40, 45, 0, 35, 0], "speed": 30, "dwell": 2.0},
        {"label": "vista cenital", "command": m.CMD_JOINT_MOVE,
         "targets": [0, -55, 60, 0, 45, 0], "speed": 30, "dwell": 2.0},
        {"label": "home / fin de inspección", "command": m.CMD_HOME,
         "speed": 40, "dwell": 1.5},
    ],
}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=m.MODBUS_PORT)
    parser.add_argument("--unit", type=int, default=m.MODBUS_DEVICE_ID)
    parser.add_argument("--command", default="none",
                        choices=("none", "home", "joint", "stop", "reset"))
    parser.add_argument("--sequence", default="none",
                        choices=("none", *SEQUENCES),
                        help="ejecuta una secuencia de proceso completa en vez "
                             "de un único comando")
    parser.add_argument("--loop", action="store_true",
                        help="reinicia la secuencia al terminar (ciclo "
                             "continuo); con Ctrl+C se detiene")
    parser.add_argument("--targets", nargs=6, metavar=("J1", "J2", "J3", "J4", "J5", "J6"),
                        help="objetivos articulares en grados")
    parser.add_argument("--speed", type=int, default=40, help="%% 1..100")
    parser.add_argument("--hold", type=float, default=None,
                        help="segundos manteniendo el heartbeat tras el comando "
                             "(por defecto 10, o 300 con --sequence)")
    parser.add_argument("--no-heartbeat", action="store_true",
                        help="no incrementa el heartbeat (prueba de parada segura)")
    parser.add_argument("--watch", action="store_true",
                        help="solo heartbeat y vigilancia, sin comando")
    parser.add_argument("--rate", type=float, default=5.0,
                        help="ciclos por segundo (5 = cada 200 ms)")
    args = parser.parse_args(argv)

    steps = SEQUENCES[args.sequence] if args.sequence != "none" else None
    if steps and args.command != "none":
        raise SystemExit("--sequence y --command son excluyentes")
    hold = args.hold if args.hold is not None else (300.0 if steps else 10.0)

    command = m.CMD_NONE if args.watch else {
        "none": m.CMD_NONE,
        "home": m.CMD_HOME,
        "joint": m.CMD_JOINT_MOVE,
        "stop": m.CMD_STOP,
        "reset": m.CMD_RESET,
    }[args.command]
    targets = parse_targets(args.targets)

    client = ModbusTcpClient(args.host, port=args.port, timeout=1, retries=0)
    if not client.connect():
        print(f"no se pudo conectar a {args.host}:{args.port}", file=sys.stderr)
        return 1

    print(f"PLC simulado -> {args.host}:{args.port} unit={args.unit}")
    if steps:
        modo = f"secuencia {args.sequence} ({len(steps)} pasos)"
        if args.loop:
            modo += " en bucle"
        print(f"Proceso: {modo}")
    print("Ctrl+C para terminar\n")

    # El primer latido es 1 (no 0): así la celda distingue de inmediato un
    # registro recién escrito por el PLC de un bloque TX sin tocar.
    heartbeat = 1
    sequence = 0
    active_command = m.CMD_NONE
    awaiting_ack = False
    requested = command
    current_targets = targets
    current_speed = max(1, min(100, args.speed))
    phase = "send" if steps else "idle"
    step_index = 0
    dwell_until = 0.0
    last_heartbeat_at = time.monotonic()
    deadline = time.monotonic() + hold
    last_signature = None

    try:
        while time.monotonic() < deadline:
            now = time.monotonic()
            if not args.no_heartbeat and now - last_heartbeat_at >= 1.0:
                heartbeat = (heartbeat + 1) % 32768
                last_heartbeat_at = now

            # Como hace el PLC real: el comando se mantiene en el registro
            # hasta que el servidor confirma con AckSequence.
            if requested != m.CMD_NONE and not awaiting_ack:
                sequence = (sequence + 1) % 32768
                if sequence == 0:
                    sequence = 1
                active_command = requested
                requested = m.CMD_NONE
                awaiting_ack = True

            current = active_command if awaiting_ack else m.CMD_NONE

            block = build_tx(
                heartbeat=heartbeat,
                command=current,
                sequence=sequence,
                speed=current_speed,
                targets=current_targets,
                flags=m.FLAG_ENABLE_MASK,
            )
            response = client.write_registers(m.TX_FIRST, block, slave=args.unit)
            if response.isError():
                print(f"escritura TX: {response}", file=sys.stderr)
                return 1

            response = client.read_holding_registers(
                address=m.RX_FIRST, count=m.RX_COUNT, slave=args.unit
            )
            if response.isError():
                print(f"lectura RX: {response}", file=sys.stderr)
                return 1

            rx = decode_rx(response.registers)

            if awaiting_ack and rx["ack"] == sequence:
                awaiting_ack = False
                print(f"  ACK: comando {m.CMD_NAMES.get(active_command)} "
                      f"secuencia {sequence} aceptado")
                active_command = m.CMD_NONE

            # Máquina de pasos de la secuencia: un paso se considera terminado
            # cuando el servidor lo confirma y llega a DONE; después espera el
            # dwell antes de lanzar el siguiente comando.
            if steps is not None:
                if phase == "send":
                    step = steps[step_index]
                    requested = step["command"]
                    if step.get("targets"):
                        current_targets = [float(v) for v in step["targets"]]
                    current_speed = max(1, min(100, step.get("speed", current_speed)))
                    phase = "wait_done"
                    print(f"\npaso {step_index + 1}/{len(steps)}: {step['label']}")
                elif phase == "wait_done":
                    if rx["status"] == m.STATUS_ERROR:
                        detail = m.ERROR_NAMES.get(rx["error"], rx["error"])
                        print(f"secuencia '{args.sequence}' abortada en el paso "
                              f"{step_index + 1} ({steps[step_index]['label']}): "
                              f"error={detail}",
                              file=sys.stderr)
                        steps = None
                        phase = "idle"
                    elif rx["status"] == m.STATUS_DONE and not awaiting_ack:
                        dwell_until = now + steps[step_index].get("dwell", 1.0)
                        phase = "dwell"
                elif phase == "dwell" and now >= dwell_until:
                    step_index += 1
                    if step_index >= len(steps):
                        if args.loop:
                            step_index = 0
                            phase = "send"
                            print(f"\n--- fin de ciclo: se reinicia "
                                  f"'{args.sequence}' ---")
                        else:
                            print(f"\nsecuencia '{args.sequence}' completada "
                                  f"({len(steps)} pasos). Ctrl+C para terminar.")
                            steps = None
                            phase = "idle"
                    else:
                        phase = "send"

            signature = (
                rx["status"], rx["error"], rx["ack"], rx["last_command"],
                tuple(round(value, 2) for value in rx["joints"]),
            )
            if signature != last_signature:
                print_state(rx)
                last_signature = signature

            time.sleep(1.0 / max(args.rate, 0.2))
    except KeyboardInterrupt:
        pass
    finally:
        client.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
