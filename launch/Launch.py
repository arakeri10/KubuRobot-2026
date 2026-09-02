import os
import sys

import yaml

# Le répertoire launch/ n'est pas un package : on l'ajoute à sys.path pour
# pouvoir importer le module partagé launch_common.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from launch_common import lidar_configs, make_nodes, strategy_arg, log_level_arg  # noqa: E402

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, SetEnvironmentVariable  # noqa: E402
from launch.event_handlers import OnProcessStart  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402


def generate_launch_description():
    _, lidar_declarations = lidar_configs()

    starting = LaunchConfiguration('Starting', default='-1')
    starting_arg = DeclareLaunchArgument(
        'Starting', default_value='-1',
        description='Zone de départ du robot (-1 = choix via IHM)')

    nodes = make_nodes(starting=starting)

    # --- Config FastDDS / serveur de découverte (optionnelle, désactivée) ---
    config_path = os.path.join(os.getcwd(), 'config', 'params.yaml')
    try:
        with open(config_path, 'r') as param:
            config_data = yaml.safe_load(param)
        ip_port = f'{config_data["network_config"]["ip"]}:{config_data["network_config"]["port"]}'
    except (KeyError, FileNotFoundError):
        print("Issue with getting params : set 127.0.0.1 default")
        ip_port = "127.0.0.1:11811"

    set_fast_dds = SetEnvironmentVariable(name="RMW_IMPLEMENTATION", value='rmw_fastrtps_cpp')
    set_server = SetEnvironmentVariable(name='ROS_DISCOVERY_SERVER', value=ip_port)
    print(f"Connexion client : {ip_port}")

    return LaunchDescription([

        # FastDDS client config — décommenter pour activer le serveur de découverte
        # set_fast_dds,
        # set_server,

        # Lidar Args
        *lidar_declarations,
        starting_arg,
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
