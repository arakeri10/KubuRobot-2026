#!/bin/bash
# Brain de simulation de match (communication + cmd_txt + predict_path + timer).
# À lancer APRÈS le simulateur clavier :  ros2 run match_sim match_sim
WS_ROOT="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"

pkill -f "$WS_ROOT/install/communication/lib/communication/communication"
pkill -f "$WS_ROOT/install/cmd_txt/lib/cmd_txt/cmd_txt"
pkill -f "$WS_ROOT/install/timer/lib/timer/timer"
pkill -f "$WS_ROOT/install/predict_path/lib/predict_path/predict_path"
pkill -f "$WS_ROOT/install/lidar/lib/lidar/lidar"

clear
cd "$WS_ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$WS_ROOT/config${PYTHONPATH:+:$PYTHONPATH}"   # config centrale (cdr_config) importable par les nœuds

# Ports série virtuels fournis par match_sim (surchargent /dev/STM32*).
export STM32_MOTEUR_PORT=/tmp/cdr_STM32Moteur
export STM32_ACTION_PORT=/tmp/cdr_STM32Action

echo "[INFO] Attente des pty du simulateur ($STM32_MOTEUR_PORT / $STM32_ACTION_PORT)..."
for _ in $(seq 1 40); do
    [ -e "$STM32_MOTEUR_PORT" ] && [ -e "$STM32_ACTION_PORT" ] && break
    sleep 0.5
done
if [ ! -e "$STM32_MOTEUR_PORT" ] || [ ! -e "$STM32_ACTION_PORT" ]; then
    echo "[ATTENTION] pty introuvables. Lance d'abord : ros2 run cmd_txt match_sim"
fi

STRATEGY="${1:-txt}"   # 1er argument : stratégie (txt | auto)
echo "[INFO] Lancement du brain de simulation (strategy=$STRATEGY)..."
ros2 launch launch/Sim.py strategy:="$STRATEGY" 2>&1 | tee launch/sim.log
