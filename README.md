# Celda robotizada MyCobot 280 M5 ↔ S7-1200 ↔ gemelo digital

Servidor Modbus TCP y gemelo 3D para una celda industrial formada por:

- **PLC Siemens S7-1200 1211 AC/DC/RLY** (maestro Modbus TCP),
- **MyCobot 280 M5** (6 ejes, USB-serial, 115200 8N1),
- **Python** como servidor Modbus TCP y puente con el robot,
- **gemelo digital WebGL** (Three.js + URDF) servido por la misma API,
- **NanoPi NEO3** como nodo de planta (misma placa del gateway NEXO-3).

```
┌──────────────┐  Modbus TCP :5020  ┌──────────────────────────────┐
│ S7-1200      │  MB_CLIENT         │  plc.server  (Python)        │
│ 1211 AC/DC   │ ─────────────────► │  TX 0..17  ──► RobotCell     │
│ /RLY         │ ◄───────────────── │  RX 100..117 ◄── driver      │
└──────────────┘   FC3 / FC16       └───────┬──────────────┬───────┘
                                            │ USB 115200   │ loopback
                                     ┌──────▼──────┐  ┌────▼──────────┐
                                     │ MyCobot M5  │  │ main.py :8000 │
                                     │ (o simulador)│  │ REST + WS + 3D│
                                     └─────────────┘  └───────────────┘
```

## 1. Estado del proyecto

| Elemento | Estado |
|---|---|
| Mapa Modbus (TX/RX, REAL big-endian, INT16) | Implementado y probado |
| Máquina de estados, heartbeat, enclavamientos | Implementado y probado (simulador) |
| Servidor Modbus TCP (`plc.server`) | Implementado; probado por proceso y por socket |
| API REST + WebSocket + frontend 3D | Implementado; `dist/` compilado |
| Tests | **28 passed** (mapa, celda, integración Modbus real, API/WS) |
| Secuencias de proceso (`--sequence picking/inspection`) | Implementado y probado (simulador) |
| Despliegue en NanoPi NEO3 | Script y unidades listos; validado en la placa |
| **PLC real y robot real** | **Pendiente**: no hay acceso físico desde el equipo de desarrollo |
| Integración TIA (IP, DB, puerto) | Documentada; requiere confirmar IP/puerto del NEO3 y compilar los DB |

> Regla de seguridad: mover el robot real exige `MYCOBOT_DRIVER=real` **y**
> `MYCOBOT_ALLOW_REAL=1`. Sin las dos variables el proceso arranca en
> simulación. No se puede activar por accidente con una sola variable.

## 2. Arranque rápido (simulación, sin hardware)

Requisitos: Python ≥ 3.10 y Node ≥ 18 solo para recompilar el frontend.

```bash
python -m venv .venv
# Windows: .venv\Scripts\activate      Linux: source .venv/bin/activate
pip install -r requirements-dev.txt

# terminal 1: servidor Modbus + celda simulada en :5020
python -m plc.server

# terminal 2: API/gemelo en :8000
python main.py
```

Abrir `http://127.0.0.1:8000/` y pulsar **PLC**: el gemelo se conecta al
WebSocket y refleja el estado real del servidor.

Simular al PLC desde una tercera terminal:

```bash
# heartbeat + movimiento articular
python -m plc.plc_simulator --command joint \
    --targets 10 -20 15 0 30 0 --speed 40

# secuencia de proceso completa (agarre y transporte de pieza):
# 9 pasos que se encadenan solos esperando el DONE de cada movimiento
python -m plc.plc_simulator --sequence picking

# la misma secuencia en ciclo continuo (producción); Ctrl+C la detiene
python -m plc.plc_simulator --sequence picking --loop

# ciclo de inspección de las caras de la pieza
python -m plc.plc_simulator --sequence inspection

# solo heartbeat y vigilancia
python -m plc.plc_simulator --watch

# prueba de parada por pérdida de heartbeat
python -m plc.plc_simulator --watch --no-heartbeat --hold 6
```

Cada paso de la secuencia imprime `paso N/M`, espera el ACK del servidor y el
`DONE` del movimiento antes de lanzar el siguiente comando, con una pausa
(`dwell`) entre pasos para simular la herramienta. Las secuencias están
definidas en `SEQUENCES` (`plc/plc_simulator.py`) y se pueden añadir las que
haga falta para tu proceso.

## 3. Modo real

```bash
# Linux: el usuario debe poder abrir el puerto serial (grupo dialout)
MYCOBOT_DRIVER=real MYCOBOT_ALLOW_REAL=1 \
MYCOBOT_SERIAL_PORT=/dev/ttyUSB0 \
python -m plc.server --driver real --serial-port /dev/ttyUSB0
```

Antes de arrancarlo:

1. Robot sobre una superficie estable, zona de trabajo despejada.
2. Parada de emergencia accesible (la del robot o la alimentación).
3. Verificar `/dev/ttyUSB0` y que el firmware responde:
   `python -c "from pymycobot.mycobot import MyCobot; print(MyCobot('/dev/ttyUSB0').get_angles())"`.
4. Límites articulares y velocidad máxima (`MYCOBOT_MAX_SPEED`, 60 % por
   defecto) revisados para la célula real.

## 4. Mapa de registros (resumen)

El PLC escribe **TX** (0..17) y lee **RX** (100..117). Direcciones 0-based; en
TIA la referencia es `40001 + offset`. Detalle completo, DB y SCL de ejemplo en
[`docs/plc-tia.md`](docs/plc-tia.md).

| TX | Tipo | Campo |
|---:|---|---|
| 0 | INT | Comando (0 NONE, 1 HOME, 2 JOINT, 3 CARTESIAN, 4 STOP, 5 RESET) |
| 1 | INT | Secuencia (cambia en cada comando) |
| 2 | INT | Velocidad 1..100 % |
| 3..14 | 6×REAL | Objetivos J1..J6 (grados) |
| 15 | INT | Heartbeat del PLC |
| 17 | INT | Flags (bit0 ENABLE, bit1 RESET) |

| RX | Tipo | Campo |
|---:|---|---|
| 100 | INT | Estado (0 INIT … 3 DONE, 4 ERROR, 6 DISCONNECTED) |
| 101 | INT | Secuencia ACK |
| 102 | INT | Código de error |
| 103..114 | 6×REAL | Posición real J1..J6 |
| 115 | INT | Heartbeat del robot |
| 117 | INT | Último comando |

REAL = IEEE-754 big-endian, palabra alta primero (1.0 → `0x3F80 0x0000`).

## 5. Seguridad y máquina de estados

- **Heartbeat**: el PLC debe cambiar `TX[15]` al menos cada segundo. Si pasan
  `CELL_HEARTBEAT_TIMEOUT` (3 s) sin cambio, el servidor **para el robot**, pone
  `DISCONNECTED` y enclava `HEARTBEAT_LOST`. No se reanuda hasta que el
  heartbeat vuelva y se haga RESET si procede.
- **ENABLE**: sin `FLAG_ENABLE` cualquier movimiento se rechaza con
  `NOT_ENABLED` y queda enclavado.
- **Deduplicación**: un comando solo se ejecuta si `Sequence` es distinta de la
  última aceptada. Reenviar la misma secuencia no repite el movimiento.
- **Errores enclavados**: `OUT_OF_RANGE`, `DRIVER`, `MOTION_TIMEOUT`, etc. no se
  borran solos; requieren `Command=RESET` o `FLAG_RESET`.
- **Límites**: objetivos fuera de los límites articulares se rechazan antes de
  tocar el robot.
- **Timeout de movimiento**: si el robot no termina en `CELL_MOTION_TIMEOUT`, se
  envía `stop()` y se enclava el error.
- **Driver real bloqueado** sin `MYCOBOT_ALLOW_REAL=1`.

## 6. Tests

```bash
pytest                 # 26 tests
pytest -v              # detalle
```

Cobertura:

| Archivo | Qué valida |
|---|---|
| `tests/test_map.py` | codecs INT16/REAL/DINT, layout sin solapes, tablas de códigos |
| `tests/test_cell.py` | estados, ENABLE, deduplicación, límites, heartbeat, STOP, HOME, timeout, reset |
| `tests/test_modbus_integration.py` | servidor real en un puerto libre: FC3/FC16, unit 1 y 255, parada por heartbeat |
| `tests/test_api.py` | decodificación RX, `/api/map`, `/healthz`, WebSocket |

Los tests de integración arrancan `python -m plc.server` como subproceso y usan
un cliente Modbus real, no mocks del transporte.

## 7. Despliegue en el NanoPi NEO3

La placa ya tiene el gateway NEXO-3; esta celda convive con él. Puertos:

| Servicio | Puerto | Notas |
|---|---:|---|
| `nexo-cell` (Modbus) | 5020 | el PLC se conecta aquí |
| `nexo-twin` (HTTP/WS) | 8000 | gemelo y API |
| gateway NEXO-3 | 9101 (métricas) | proyecto independiente |

```bash
# desde el PC de desarrollo
scp -r . pi@10.1.12.49:/tmp/cell

# en la placa
cd /tmp/cell
sudo bash tools/deploy-cell.sh            # instala en /opt/nexo-cell
sudo nano /etc/nexo/cell.env              # driver, puerto, timeout
sudo systemctl start nexo-cell nexo-twin
bash tools/hil-cell.sh                    # prueba completa en la placa
```

`deploy-cell.sh` crea el usuario `nexo` si no existe, el venv, `/etc/nexo/cell.env`
(0640 root:nexo), instala las dos unidades y las habilita sin arrancar.
`hil-cell.sh` levanta una instancia aparte en los puertos 15020/18000 y valida
comando, heartbeat, REST, WebSocket y servido del frontend.

```bash
systemctl status nexo-cell nexo-twin
journalctl -u nexo-cell -u nexo-twin -f
curl -s http://127.0.0.1:8000/api/state
curl -s http://127.0.0.1:8000/healthz
python -m plc.modbus_client_test 127.0.0.1 5020 1
```

## 8. Configuración (variables de entorno)

| Variable | Defecto | Uso |
|---|---|---|
| `MYCOBOT_DRIVER` | `sim` | `sim` o `real` |
| `MYCOBOT_ALLOW_REAL` | — | debe ser `1` para permitir `real` |
| `MYCOBOT_SERIAL_PORT` | `/dev/ttyUSB0` | puerto del robot |
| `MYCOBOT_BAUDRATE` | `115200` | baudios del robot |
| `MYCOBOT_MAX_SPEED` | `60` | límite duro de velocidad (%) |
| `MODBUS_HOST` | `0.0.0.0` | interfaz de escucha |
| `MODBUS_PORT` | `5020` | puerto Modbus |
| `MODBUS_CLIENT_HOST` | `127.0.0.1` | host que usa la API para leer RX |
| `MODBUS_UNIT` | `1` | unit id que usa la API |
| `CELL_POLL_INTERVAL` | `0.1` | periodo del bucle de la celda (s) |
| `CELL_HEARTBEAT_TIMEOUT` | `3.0` | timeout del heartbeat (s) |
| `CELL_MOTION_TIMEOUT` | `60.0` | timeout de movimiento (s) |
| `API_HOST` | `0.0.0.0` | interfaz de la API |
| `API_PORT` | `8000` | puerto HTTP/WS |

En la placa se configuran en `/etc/nexo/cell.env` (ver `cell.env.example`).

## 9. Frontend

El gemelo vive en `digital_twin/frontend/`. El `dist/` **no se versiona**: se
genera antes de desplegar y la placa no necesita Node.

```bash
cd digital_twin/frontend
npm install
npm run dev      # desarrollo en :5173 con proxy a :8000
npm run build    # genera dist/ (servido por main.py en /)
```

`tools/deploy-cell.sh` exige que `dist/` exista; si falta, ejecuta antes
`npm run build` en el PC.

El WebSocket usa **el mismo origen** (`ws://<host>/ws`), así funciona igual
detrás de la IP de la placa, en `localhost` o con proxy inverso. El panel
«ESTADO DE LA CELDA» muestra enlace, estado, error, último comando, ACK y edad
del heartbeat. Si el servidor cae, reconecta cada 2 s.

## 10. Estructura

```
.
├─ main.py                  API FastAPI + poller Modbus + WS + estático
├─ config/
│  ├─ modbus_map.py         mapa, códigos y codecs (fuente de verdad)
│  └─ settings.py           configuración por entorno (bloqueo modo real)
├─ plc/
│  ├─ server.py             entrypoint de planta (Modbus TCP + celda)
│  ├─ plc_simulator.py      simula al S7-1200 (heartbeat + comandos)
│  ├─ modbus_client_test.py diagnóstico de TX/RX
│  └─ read_joint_targets.py lectura de objetivos
├─ robot/driver.py          drivers simulado y pymycobot
├─ service/cell.py          máquina de estados, heartbeat, enclavamientos
├─ digital_twin/frontend/   Three.js + URDF + panel de estado
├─ tests/                   26 tests (unitarios, integración, API)
├─ systemd/                 nexo-cell.service, nexo-twin.service
├─ tools/                   deploy-cell.sh, hil-cell.sh
├─ docs/plc-tia.md          DB, MB_CLIENT y SCL para TIA Portal
├─ cell.env.example         plantilla de /etc/nexo/cell.env
├─ requirements.txt         runtime
└─ requirements-dev.txt     runtime + pytest/httpx
```

## 11. Problemas conocidos y límites

- **No validado con PLC ni robot reales**: falta confirmar IP/puerto del NEO3,
  compilar los DB en TIA y conectar el MyCobot por USB. El mapa y el
  procedimiento están cerrados; la puesta en marcha es la de `docs/plc-tia.md`.
- **`pymodbus==3.8.6`**: 3.7.4 tiene un fallo de recepción en el cliente
  síncrono con Python 3.14 (respuesta Modbus partida). 3.8.6 mantiene la API
  `ModbusSlaveContext`/`slave=` y funciona en 3.13 y 3.14. El datastore numera
  desde 1, por eso el bloque se crea en la dirección 1 y la dirección Modbus 0
  cae en `values[0]`.
- **Movimiento cartesiano**: el simulador no lo soporta (devuelve
  `UNSUPPORTED`); con el driver real usa `send_coords`. Requiere validar la
  cinemática y el sistema de referencia del robot.
- **Sin autenticación en Modbus TCP**: es el protocolo de planta. La API y el
  gemelo deben quedar en una VLAN industrial o detrás de firewall; no exponer
  el puerto 8000 a Internet.
- **Sin parada de emergencia por software**: la parada real es física. El
  servidor solo implementa parada lógica (STOP/heartbeat/timeout).

## 12. Puesta en marcha con hardware (checklist)

1. **Red**: fijar IP del NEO3, confirmar que el PLC la alcanza (`ping`).
2. **DB**: crear `CellTx`/`CellRx` sin acceso optimizado; `MB_DATA_LEN=18`.
3. **MB_CLIENT**: puerto 5020, unit 1, `MB_MODE=1` a offset 0 y `MB_MODE=0` a
   offset 100.
4. **Heartbeat**: verificar que `TX[15]` cambia cada segundo y que
   `/api/state` muestra `plc_alive=true`.
5. **Primer movimiento**: `HOME` a velocidad 10 % con el robot despejado.
6. **Verificación REAL**: comparar `RX[103..114]` con la posición física y con
   el gemelo.
7. **Prueba de seguridad**: desconectar el PLC (o parar el heartbeat) y
   comprobar que el robot se para y `Status=DISCONNECTED`.
8. **Registro**: anotar IP, puerto, versión de firmware del PLC y del robot,
   fecha y firmante en el plan de pruebas.

## 13. Referencias

- Mapa y protocolo: [`config/modbus_map.py`](config/modbus_map.py)
- TIA Portal: [`docs/plc-tia.md`](docs/plc-tia.md)
- Gateway NEXO-3 (placa y sistema): repo `nanopi-neo3`
- pymodbus 3.8.6, pymycobot 4.0.7, Three.js 0.187, urdf-loader 0.13
