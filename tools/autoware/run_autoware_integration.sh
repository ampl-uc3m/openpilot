#!/bin/bash

# Obtener la ruta absoluta del directorio donde está el script
BASE_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

# Configurar PYTHONPATH: subimos dos niveles desde tools/autoware para llegar a la raíz del repo
export PYTHONPATH="$PYTHONPATH:$BASE_DIR/../../:$BASE_DIR/../.."

echo "-------------------------------------------------------"
echo "  Iniciando Entorno de Simulación Autoware-Openpilot   "
echo "-------------------------------------------------------"

# Función para limpiar procesos al salir
cleanup() {
    echo ""
    echo "Deteniendo todos los servicios..."
    kill $(jobs -p)
    exit
}

trap cleanup SIGINT

# 1. Iniciar el Simulador de Openpilot (Física y Bus interno)
echo "[1/4] Lanzando Simulador de Coche Virtual..."
uv run python3 $BASE_DIR/openpilot_sim.py &
sleep 2

# 2. Iniciar el Reportador de Feedback (OP -> Autoware)
echo "[2/4] Lanzando Bridge de Feedback (ZMQ:5556)..."
uv run python3 $BASE_DIR/autoware_feedback.py &
sleep 1

# 3. Iniciar el Actuador de Comandos (Autoware -> OP)
echo "[3/4] Lanzando Actuador de Comandos (ZMQ:5555)..."
uv run python3 $BASE_DIR/autowared.py &
sleep 1

# 4. Iniciar el Mock de Autoware (Cerebro Externo)
echo "[4/4] Iniciando Mock de Autoware y Monitorización..."
echo "Esperando sincronización..."
sleep 1
uv run python3 $BASE_DIR/mock_autoware.py

# Al cerrar el mock con Ctrl+C, el trap cleanup se encargará de los demás
