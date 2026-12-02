#!/usr/bin/env bash
# Despliega la celda MyCobot <-> S7-1200 en el NanoPi NEO3 (ejecutar EN la placa).
#
#   sudo bash tools/deploy-cell.sh [cell.env]
#
# - crea el usuario de sistema `nexo` (si no existe) y /etc/nexo
# - instala el codigo + frontend compilado en /opt/nexo-cell
# - crea el venv e instala requirements.txt
# - instala /etc/nexo/cell.env (el indicado, o el de ejemplo en modo sim)
# - instala y habilita nexo-cell.service y nexo-twin.service (sin arrancar)
#
# Variables:
#   START=1    arranca los servicios al terminar
set -euo pipefail

[ "$(id -u)" -eq 0 ] || { echo "ejecutar con: sudo bash $0" >&2; exit 1; }

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST=/opt/nexo-cell
START="${START:-0}"

command -v python3 >/dev/null || { echo "falta python3" >&2; exit 1; }

echo "== usuario y directorios"
id nexo >/dev/null 2>&1 || useradd --system --home "$DEST" \
  --shell /usr/sbin/nologin --groups dialout nexo
install -d -m 0755 "$DEST" /etc/nexo

echo "== codigo"
rm -rf "$DEST"/config "$DEST"/plc "$DEST"/robot "$DEST"/service \
       "$DEST"/tests "$DEST"/systemd "$DEST"/digital_twin
cp -r "$HERE/config" "$HERE/plc" "$HERE/robot" "$HERE/service" \
      "$HERE/tests" "$HERE/systemd" "$HERE/digital_twin" "$DEST"/
install -m 0644 "$HERE/main.py" "$HERE/requirements.txt" "$HERE/README.md" "$DEST"/
install -m 0644 "$HERE/requirements-dev.txt" "$DEST/" 2>/dev/null || true
# Los tests no hacen falta en produccion, pero ocupan poco y permiten
# diagnosticar en la propia placa con `pytest`.
chown -R nexo:nexo "$DEST"

echo "== venv y dependencias"
[ -x "$DEST/.venv/bin/python" ] || python3 -m venv "$DEST/.venv"
"$DEST/.venv/bin/pip" install -q --upgrade pip
"$DEST/.venv/bin/pip" install -q -r "$DEST/requirements.txt"
"$DEST/.venv/bin/python" - <<'PY'
import pymodbus, fastapi, pymycobot
print("  pymodbus", pymodbus.__version__, "| fastapi", fastapi.__version__)
PY

echo "== configuracion"
if [ $# -ge 1 ]; then
  install -m 0640 -o root -g nexo "$1" /etc/nexo/cell.env
elif [ ! -f /etc/nexo/cell.env ]; then
  install -m 0640 -o root -g nexo "$HERE/cell.env.example" /etc/nexo/cell.env
  echo "  instalado el ejemplo (MYCOBOT_DRIVER=sim); edita /etc/nexo/cell.env"
fi

echo "== unidades systemd"
install -m 0644 "$HERE/systemd/nexo-cell.service" /etc/systemd/system/
install -m 0644 "$HERE/systemd/nexo-twin.service" /etc/systemd/system/
systemctl daemon-reload

echo "== validacion"
(cd "$DEST" && sudo -u nexo "$DEST/.venv/bin/python" - <<'PY'
import main
from config.settings import Settings
from config import modbus_map as m

settings = Settings.from_env()
print(f"  driver={settings.driver} modbus={settings.modbus_host}:{settings.modbus_port}"
      f" api={settings.api_host}:{settings.api_port}")
print(f"  TX {m.TX_FIRST}..{m.TX_LAST} ({m.TX_COUNT} regs) | "
      f"RX {m.RX_FIRST}..{m.RX_LAST} ({m.RX_COUNT} regs)")
assert main.FRONTEND_DIST.is_dir(), (
    "falta digital_twin/frontend/dist/: ejecuta `npm run build` antes de desplegar"
)
print("  frontend dist OK")
PY
)

systemctl enable nexo-cell nexo-twin >/dev/null 2>&1

if [ "$START" = "1" ]; then
  systemctl restart nexo-cell nexo-twin
  sleep 3
  systemctl --no-pager --lines=8 status nexo-cell nexo-twin || true
else
  echo
  echo "listo. Arranca con:  sudo systemctl start nexo-cell nexo-twin"
fi
echo "estado:  systemctl status nexo-cell nexo-twin"
echo "logs:    journalctl -u nexo-cell -u nexo-twin -f"
echo "gemelo:  http://$(hostname -I | awk '{print $1}'):8000/"
echo "salud:   curl -s http://127.0.0.1:8000/healthz"
