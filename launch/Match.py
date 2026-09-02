import os
import sys

# Le répertoire launch/ n'est pas un package : on l'ajoute à sys.path pour
# pouvoir importer le module partagé launch_common.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from launch_common import lidar_configs, make_nodes, strategy_arg, log_level_arg  # noqa: E402

from launch import LaunchDescription  # noqa: E402
from launch.actions import RegisterEventHandler  # noqa: E402
from launch.event_handlers import OnProcessStart  # noqa: E402


def generate_launch_description():
    _, lidar_declarations = lidar_configs()

    # Mode match : pas de zone préréglée en ligne de commande, elle est
    # sélectionnée via l'IHM tactile.
    nodes = make_nodes()

    return LaunchDescription([
        # Lidar Args
        *lidar_declarations,
        strategy_arg(),
        log_level_arg(),

        nodes['sllidar'],
        nodes['lidar'],

        # Main Nodes
        nodes['ihm'],
        nodes['communication'],
        nodes['timer'],
        nodes['dynamixel'],

        RegisterEventHandler(
            OnProcessStart(
                target_action=nodes['ihm'],
                on_start=[nodes['cmd_txt'], nodes['cmd_auto']]
            )
        ),

        # Sub Nodes
        nodes['predict_path'],
    ])
