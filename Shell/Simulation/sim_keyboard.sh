#!/bin/bash
# Simulateur de match piloté au clavier (à lancer EN PREMIER, avant Shell/Sim.sh).
# Source l'environnement puis démarre le nœud match_sim (qui garde le clavier).
WS_ROOT="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"
cd "$WS_ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$WS_ROOT/config${PYTHONPATH:+:$PYTHONPATH}"   # config centrale (cdr_config) importable par les nœuds
clear
exec ros2 run match_sim match_sim
