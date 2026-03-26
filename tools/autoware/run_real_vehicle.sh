#!/bin/bash

# Obtener la ruta absoluta del directorio donde está el script
BASE_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

# Configurar PYTHONPATH para encontrar los módulos de openpilot
export PYTHONPATH="$PYTHONPATH:$BASE_DIR/../../:$BASE_DIR/../.."

echo "-------------------------------------------------------"
echo "  Iniciando Bridge Autoware-Openpilot (MODO VEHÍCULO)  "
echo "  Asegúrese de que el hardware Panda esté conectado.   "
echo "-------------------------------------------------------"

# Función para detener procesos al salir (Ctrl+C)
cleanup() {
    echo ""
    echo "Deteniendo puentes de comunicación..."
    kill $(jobs -p)
    exit
}

trap cleanup SIGINT

# 1. Iniciar el Reportador de Feedback (Bus CAN -> Autoware)
echo "[1/2] Lanzando Bridge de Feedback (ZMQ:5556)..."
uv run python3 $BASE_DIR/autoware_feedback.py &
sleep 1

# 2. Iniciar el Actuador de Comandos (Autoware -> Bus CAN)
echo "[2/2] Lanzando Actuador de Comandos (ZMQ:5555)..."
uv run python3 $BASE_DIR/autowared.py

# Al cerrar el proceso en primer plano, se disparará el cleanup
