#!/usr/bin/env bash
# HIL de la celda en la placa (o en cualquier Linux con el proyecto desplegado).
#
#   sudo bash tools/deploy-cell.sh     # primero (START=0)
#   bash tools/hil-cell.sh             # este script, como usuario normal
#
# Usa puertos alternativos (15020/18000) para no chocar con los servicios.
# Comprueba: comando articular, pérdida de heartbeat, API REST, WebSocket y
# servido del frontend compilado.
set -uo pipefail

DEST="${DEST:-/opt/nexo-cell}"
PY="$DEST/.venv/bin/python"
PORT="${PORT:-15020}"
API="${API:-18000}"
TMP="$(mktemp -d)"
CELL_PID=""
API_PID=""

cleanup() {
  [ -n "$API_PID" ] && kill "$API_PID" 2>/dev/null
  [ -n "$CELL_PID" ] && kill "$CELL_PID" 2>/dev/null
  wait 2>/dev/null
  echo "logs temporales en $TMP"
}
trap cleanup EXIT

fail() { echo "FALLO: $*" >&2; exit 1; }

wait_port() {
  local port=$1 timeout=${2:-15} start=$SECONDS
  while [ $((SECONDS - start)) -lt "$timeout" ]; do
    (echo >"/dev/tcp/127.0.0.1/$port") 2>/dev/null && return 0
    sleep 0.2
  done
  return 1
}

[ -x "$PY" ] || fail "no existe $PY (ejecuta antes tools/deploy-cell.sh)"
cd "$DEST" || fail "no existe $DEST"

echo "===== 1/5 servidor Modbus (sim) en 127.0.0.1:$PORT ====="
MYCOBOT_DRIVER=sim MODBUS_PORT="$PORT" CELL_POLL_INTERVAL=0.05 \
  "$PY" -m plc.server --port "$PORT" >"$TMP/cell.log" 2>&1 &
CELL_PID=$!
wait_port "$PORT" || { cat "$TMP/cell.log"; fail "el servidor Modbus no abrió $PORT"; }
echo "servidor arriba (pid $CELL_PID)"

echo "===== 2/5 comando JOINT_MOVE ====="
"$PY" -m plc.plc_simulator --port "$PORT" --command joint \
  --targets 10 -20 15 0 30 0 --speed 60 --hold 8 >"$TMP/plc.log" 2>&1
cat "$TMP/plc.log"
grep -q "DONE" "$TMP/plc.log" || fail "el robot simulado no llegó a DONE"
grep -q "error=NONE" "$TMP/plc.log" || fail "la celda reportó error en el movimiento"
echo "movimiento OK"

echo "===== 3/5 pérdida de heartbeat -> parada ====="
"$PY" -m plc.plc_simulator --port "$PORT" --watch --no-heartbeat \
  --hold 5 >"$TMP/hb.log" 2>&1
cat "$TMP/hb.log"
grep -q "DISCONNECTED" "$TMP/hb.log" || fail "no se detectó la pérdida de heartbeat"
grep -q "HEARTBEAT_LOST" "$TMP/hb.log" || fail "no se enclavó ERROR_HEARTBEAT_LOST"
echo "parada por heartbeat OK"

echo "===== 4/5 API REST y estado ====="
MODBUS_PORT="$PORT" MODBUS_CLIENT_HOST=127.0.0.1 \
  API_PORT="$API" "$PY" main.py >"$TMP/api.log" 2>&1 &
API_PID=$!
wait_port "$API" || { cat "$TMP/api.log"; fail "la API no abrió $API"; }

curl -fsS "http://127.0.0.1:$API/api/state" >"$TMP/state.json" || fail "/api/state no responde"
"$PY" - "$TMP/state.json" <<'PY'
import json, sys, math
state = json.load(open(sys.argv[1]))
assert state["connected"] is True, state
assert len(state["joints"]) == 6, state
assert all(math.isfinite(v) for v in state["joints"]), state
print(f"  estado={state['status']} error={state['error']} "
      f"joints={[round(v, 2) for v in state['joints']]}")
PY

curl -fsS "http://127.0.0.1:$API/healthz" || fail "/healthz no responde"
echo
curl -fsS "http://127.0.0.1:$API/api/map" | head -c 200
echo

echo "===== 5/5 WebSocket y frontend ====="
"$PY" - "$API" <<'PY'
import asyncio, json, sys
import websockets

async def check(port):
    async with websockets.connect(f"ws://127.0.0.1:{port}/ws", open_timeout=5) as ws:
        message = json.loads(await asyncio.wait_for(ws.recv(), timeout=5))
        assert len(message["joints"]) == 6, message
        print(f"  WS ok: status={message['status']} joints={len(message['joints'])}")

asyncio.run(check(sys.argv[1]))
PY
[ $? -eq 0 ] || fail "WebSocket no entrega estado"

curl -fsS "http://127.0.0.1:$API/" | grep -q "MYCOBOT 280 M5" \
  || fail "el frontend compilado no se sirve en /"
echo "frontend servido en /"

echo
echo "HIL CELDA OK"
