"""Lancement du « brain » pour la simulation de match (sans matériel).

Démarre uniquement les nœuds nécessaires à un match simulé :
communication (relié aux pty du simulateur), cmd_txt, predict_path, timer.

À utiliser avec le nœud `match_sim` (lancé séparément, il détient le clavier
et fournit les pty) :
    T1 :  ros2 run match_sim match_sim
    T2 :  bash Shell/Sim.sh
"""

import os
import sys

# launch/ n'est pas un package : on l'ajoute à sys.path pour importer launch_common.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from launch_common import make_nodes, strategy_arg, log_level_arg  # noqa: E402

from launch import LaunchDescription  # noqa: E402
from launch.actions import RegisterEventHandler  # noqa: E402
from launch.event_handlers import OnProcessStart  # noqa: E402


def generate_launch_description():
    nodes = make_nodes()
    return LaunchDescription([
        strategy_arg(),
        log_level_arg(),

        nodes['communication'],
        nodes['ihm'],
        nodes['predict_path'],
        nodes['timer'],
        nodes['lidar'],

        RegisterEventHandler(
            OnProcessStart(
                target_action=nodes['ihm'],
                on_start=[nodes['cmd_txt'], nodes['cmd_auto']]
            )
        ),
    ])
