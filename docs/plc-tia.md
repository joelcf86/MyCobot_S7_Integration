# Integración con el S7-1200 (TIA Portal)

El PLC es el **maestro Modbus TCP** (cliente); el servidor Python de la celda es
el **esclavo** (servidor). El PLC no habla nunca con el robot: solo escribe
comandos y lee estado.

```
┌──────────────┐   Modbus TCP    ┌────────────────────┐   USB-serial   ┌──────────┐
│ S7-1200      │  MB_CLIENT      │ plc.server (Python)│  pymycobot     │ MyCobot  │
│ 1211 AC/DC/RLY│ ──────────────► │  TX 0..17          │ ─────────────► │ 280 M5   │
│              │ ◄────────────── │  RX 100..117       │ ◄───────────── │          │
└──────────────┘                 └────────┬───────────┘                └──────────┘
                                          │ Modbus (loopback)
                                 ┌────────▼───────────┐
                                 │ main.py + gemelo 3D│  HTTP/WS :8000
                                 └────────────────────┘
```

## 1. Mapa de registros

Direcciones **0-based** en el servidor. En TIA Portal la referencia Modbus se
escribe `40001 + offset`, porque `MB_CLIENT` usa `MB_DATA_ADDR = 0` para 40001.

### TX — el PLC escribe (FC 16), el servidor lee

| Offset | Referencia TIA | Tipo | Campo | Notas |
|---:|---:|---|---|---|
| 0 | 40001 | INT16 | `Command` | 0 NONE, 1 HOME, 2 JOINT_MOVE, 3 CARTESIAN_MOVE, 4 STOP, 5 RESET |
| 1 | 40002 | INT16 | `Sequence` | 1..32767; **debe cambiar** para ejecutar un comando nuevo |
| 2 | 40003 | INT16 | `Speed` | 1..100 %; el servidor lo limita a `MYCOBOT_MAX_SPEED` |
| 3–4 | 40004–40005 | REAL | `Target[1]` | grados (J1) |
| 5–6 | 40006–40007 | REAL | `Target[2]` | grados (J2) |
| 7–8 | 40008–40009 | REAL | `Target[3]` | grados (J3) |
| 9–10 | 40010–40011 | REAL | `Target[4]` | grados (J4) |
| 11–12 | 40012–40013 | REAL | `Target[5]` | grados (J5) |
| 13–14 | 40014–40015 | REAL | `Target[6]` | grados (J6) |
| 15 | 40016 | INT16 | `Heartbeat` | el PLC lo incrementa cada 0,5–1 s |
| 16 | 40017 | INT16 | `Reserved` | reservado, escribir 0 |
| 17 | 40018 | INT16 | `ControlFlags` | bit0 = ENABLE, bit1 = RESET |

### RX — el PLC lee (FC 3), el servidor escribe

| Offset | Referencia TIA | Tipo | Campo | Notas |
|---:|---:|---|---|---|
| 100 | 40101 | INT16 | `Status` | 0 INIT, 1 READY, 2 BUSY, 3 DONE, 4 ERROR, 5 STOPPED, 6 DISCONNECTED |
| 101 | 40102 | INT16 | `AckSequence` | `Sequence` aceptada |
| 102 | 40103 | INT16 | `ErrorCode` | ver tabla de errores |
| 103–104 | 40104–40105 | REAL | `Actual[1]` | posición real J1 |
| 105–106 | 40106–40107 | REAL | `Actual[2]` | J2 |
| 107–108 | 40108–40109 | REAL | `Actual[3]` | J3 |
| 109–110 | 40110–40111 | REAL | `Actual[4]` | J4 |
| 111–112 | 40112–40113 | REAL | `Actual[5]` | J5 |
| 113–114 | 40114–40115 | REAL | `Actual[6]` | J6 |
| 115 | 40116 | INT16 | `RobotHeartbeat` | el servidor lo incrementa cada segundo |
| 116 | 40117 | INT16 | `Reserved` | 0 |
| 117 | 40118 | INT16 | `LastCommand` | último comando aceptado |

> El hueco 18..99 no se usa. Se reserva para diagnóstico futuro y para que TX y
> RX no compartan bloque.

## 2. Códigos

Comandos (`Command`):

| Código | Nombre | Efecto |
|---:|---|---|
| 0 | NONE | nada; el heartbeat sigue |
| 1 | HOME | todas las articulaciones a 0° |
| 2 | JOINT_MOVE | mover a `Target[1..6]` |
| 3 | CARTESIAN_MOVE | solo driver real (`send_coords`); el simulador devuelve `UNSUPPORTED` |
| 4 | STOP | parada inmediata, estado STOPPED |
| 5 | RESET | limpia el error enclavado |

Estados (`Status`): `INITIALIZING=0`, `READY=1`, `BUSY=2`, `DONE=3`, `ERROR=4`,
`STOPPED=5`, `DISCONNECTED=6`.

Errores (`ErrorCode`):

| Código | Nombre | Causa |
|---:|---|---|
| 0 | NONE | sin error |
| 1 | NOT_ENABLED | comando de movimiento con `ENABLE=0` |
| 2 | INVALID_TARGET | NaN/inf o menos de 6 objetivos |
| 3 | OUT_OF_RANGE | fuera de los límites articulares |
| 4 | DRIVER | fallo serial / robot apagado |
| 5 | MOTION_TIMEOUT | el robot no terminó en `CELL_MOTION_TIMEOUT` |
| 6 | UNSUPPORTED | comando no soportado por el driver |
| 7 | HEARTBEAT_LOST | el PLC dejó de refrescar el heartbeat |

Límites articulares (grados): J1 ±170, J2 ±135, J3 ±150, J4 ±145, J5 ±170,
J6 ±180. El servidor rechaza cualquier objetivo fuera de rango.

## 3. DBs en TIA Portal

Crear **dos DB globales** con *acceso optimizado desactivado* (clic derecho →
Propiedades → Atributos → desmarcar «Bloques con acceso optimizado»). Si están
optimizados, `MB_CLIENT` no puede direccionarlos.

**DB `CellTx`** (36 bytes = 18 palabras):

| Offset | Nombre | Tipo |
|---:|---|---|
| 0.0 | `Command` | `Int` |
| 2.0 | `Sequence` | `Int` |
| 4.0 | `Speed` | `Int` |
| 6.0 | `Target` | `Array[1..6] of Real` |
| 30.0 | `Heartbeat` | `Int` |
| 32.0 | `Reserved` | `Int` |
| 34.0 | `ControlFlags` | `Int` |

**DB `CellRx`** (36 bytes = 18 palabras):

| Offset | Nombre | Tipo |
|---:|---|---|
| 0.0 | `Status` | `Int` |
| 2.0 | `AckSequence` | `Int` |
| 4.0 | `ErrorCode` | `Int` |
| 6.0 | `Actual` | `Array[1..6] of Real` |
| 30.0 | `RobotHeartbeat` | `Int` |
| 32.0 | `Reserved` | `Int` |
| 34.0 | `LastCommand` | `Int` |

> **Orden de palabras (REAL).** El servidor envía el REAL IEEE-754 con la
> palabra alta primero (1.0 → `16#3F80`, `16#0000`), que es el orden nativo de
> S7. No hace falta `SWAP`. Verificarlo en el primer arranque: leer
> `CellRx.Actual[1]` y comparar con `/api/state` del gemelo.

## 4. Llamadas `MB_CLIENT`

Instancia: `MB_CLIENT` (DB de instancia propio, p. ej. `MB_Write` y `MB_Read`).
Conexión: `TCON_IP_v4` en un DB (p. ej. `MB_Config`).

| Parámetro | Escritura TX | Lectura RX |
|---|---|---|
| `REQ` | flanco de subida, ciclo de 200–500 ms | flanco de subida, alternado con la escritura |
| `DISCONNECT` | `FALSE` | `FALSE` |
| `CONNECT_ID` | 1 | 1 (misma conexión) |
| `IP_ADDR` | IP del NEO3 (p. ej. `10.1.12.49`) | igual |
| `IP_PORT` | `5020` | `5020` |
| `MB_MODE` | `1` (write) | `0` (read) |
| `MB_DATA_ADDR` | `0` | `100` |
| `MB_DATA_LEN` | `18` (palabras) | `18` (palabras) |
| `MB_DATA_PTR` | `"CellTx"` | `"CellRx"` |
| Unit ID | `1` (o `255`; el servidor acepta ambos) | igual |

Notas:

- `MB_DATA_LEN` se cuenta en **palabras de 16 bits**, no en bytes ni en
  variables. 18 palabras = 36 bytes.
- El servidor escucha en **5020**, no en 502, para no exigir privilegios. Si se
  usa 502, el servicio necesita `CAP_NET_BIND_SERVICE` (ya previsto en
  `systemd/nexo-cell.service`).
- El PLC no debe escribir RX ni leer TX: el servidor reescribe RX en cada ciclo.
- Si el PLC usa `MB_SERVER` en otra instancia, no puede compartir `CONNECT_ID`.

### Secuencia de arranque

1. El servidor arranca en `INITIALIZING` y pasa a `READY` cuando el driver
   conecta (sim: inmediato).
2. El PLC empieza a escribir TX con `Heartbeat` cambiando cada 500 ms.
   Sin heartbeat el servidor **no ejecuta comandos** y, si ya estaba vivo,
   **para el robot** y publica `DISCONNECTED` + `HEARTBEAT_LOST`.
3. El PLC pone `ControlFlags.0 = 1` (ENABLE).
4. Para mover: escribir `Target[1..6]`, `Speed`, `Command = 2` y **cambiar**
   `Sequence`.
5. Esperar `AckSequence == Sequence`; luego `Status = BUSY` y finalmente `DONE`.
6. Si aparece `Status = ERROR`, leer `ErrorCode`, corregir y enviar
   `Command = 5` (RESET) con `Sequence` nueva.

### Esquema SCL de referencia (OB1 / OB30)

```scl
// --- Heartbeat: OB30 (100 ms) -------------------------------------------
IF "CellTx".Heartbeat >= 30000 THEN
    "CellTx".Heartbeat := 0;
ELSE
    "CellTx".Heartbeat := "CellTx".Heartbeat + 1;   // cada 100 ms
END_IF;

// --- Habilitación -------------------------------------------------------
"CellTx".ControlFlags.%X0 := "HMI".Enable;          // bit 0 = ENABLE

// --- Escritura TX cada 300 ms (flanco) ----------------------------------
#tonWrite(IN := NOT #tonWrite.Q, PT := T#300MS);
"MB_Write"(REQ        := #tonWrite.Q,
           DISCONNECT := FALSE,
           CONNECT_ID := 1,
           IP_ADDR    := '10.1.12.49',
           IP_PORT    := 5020,
           MB_MODE    := 1,
           MB_DATA_ADDR := 0,
           MB_DATA_LEN  := 18,
           MB_DATA_PTR  := "CellTx");

// --- Lectura RX alterna (flanco opuesto) --------------------------------
#tonRead(IN := #tonWrite.Q, PT := T#100MS);
"MB_Read"(REQ        := #tonRead.Q,
          DISCONNECT := FALSE,
          CONNECT_ID := 1,
          IP_ADDR    := '10.1.12.49',
          IP_PORT    := 5020,
          MB_MODE    := 0,
          MB_DATA_ADDR := 100,
          MB_DATA_LEN  := 18,
          MB_DATA_PTR  := "CellRx");

// --- Comando con handshake ---------------------------------------------
IF "HMI".StartMove AND "CellRx".Status = 1 THEN
    "CellTx".Target[1] := "HMI".J1;
    // ... J2..J6
    "CellTx".Speed := "HMI".Speed;
    "CellTx".Sequence := "CellTx".Sequence + 1;
    IF "CellTx".Sequence > 30000 THEN "CellTx".Sequence := 1; END_IF;
    "CellTx".Command := 2;                          // JOINT_MOVE
END_IF;

IF "CellRx".AckSequence = "CellTx".Sequence THEN
    "CellTx".Command := 0;                          // comando consumido
END_IF;
```

## 5. Diagnóstico

Con el servicio de la celda arrancado, desde un PC en la misma red:

```bash
# mapa y estado en JSON
curl -s http://10.1.12.49:8000/api/map
curl -s http://10.1.12.49:8000/api/state

# lectura Modbus de bajo nivel (bloques TX y RX)
python -m plc.modbus_client_test 10.1.12.49 5020 1

# simular al PLC desde el PC (heartbeat + comando articular)
python -m plc.plc_simulator --host 10.1.12.49 --port 5020 \
    --command joint --targets 10 -20 15 0 30 0 --speed 40
```

Si `MB_CLIENT` devuelve error:

| Código | Significado | Qué revisar |
|---:|---|---|
| 80 | respuesta inválida | unit id, longitud, dirección |
| 81 | puerto no accesible | IP/puerto, firewall, servicio caído |
| 82 | timeout | red, IP del NEO3, `nexo-cell` activo |
| 83 | error de datos | `MB_DATA_LEN`/DB no coincide con el mapa |

Errores típicos de integración:

- **DB optimizado**: `MB_CLIENT` no puede escribir en él. Desactivar el acceso
  optimizado.
- **`Sequence` sin cambiar**: el servidor deduplica por secuencia y no repite el
  movimiento (protección contra reejecución).
- **`ENABLE=0`**: el movimiento se rechaza con `NOT_ENABLED` y queda enclavado.
- **Sin heartbeat**: el robot se para aunque el enlace Modbus siga vivo. Es
  intencionado: el heartbeat demuestra que el programa del PLC sigue corriendo.
