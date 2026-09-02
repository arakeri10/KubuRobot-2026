"""Définitions communes aux fichiers de lancement Launch.py et Match.py.

Évite la duplication de la déclaration des nœuds entre les deux points
d'entrée. Chaque fichier de lancement ajoute le répertoire launch/ à
sys.path avant d'importer ce module.
"""

from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression

# Paramètres du nœud sllidar (driver du Lidar), avec leurs valeurs par défaut.
_LIDAR_PARAMS = {
    'channel_type': 'serial',
    'serial_port': '/dev/Lidar',
    'serial_baudrate': '256000',
    'frame_id': 'laser',
    'inverted': 'false',
    'angle_compensate': 'true',
    'scan_mode': 'Standard',
}


def lidar_configs():
    """Retourne (configs, declarations) pour les arguments du Lidar."""
    configs = {name: LaunchConfiguration(name, default=default)
               for name, default in _LIDAR_PARAMS.items()}
    declarations = [
        DeclareLaunchArgument(name, default_value=configs[name],
                              description=f'sllidar : {name}')
        for name in _LIDAR_PARAMS
    ]
    return configs, declarations


def strategy_arg():
    """Déclaration de l'argument de stratégie de jeu (txt | auto)."""
    return DeclareLaunchArgument(
        'strategy', default_value='txt',
        description="Stratégie : 'txt' (séquentiel, cmd_txt) ou 'auto' (décisionnel, cmd_auto)")


def log_level_arg():
    """Déclaration de l'argument de niveau de log (debug | info | warn | error)."""
    return DeclareLaunchArgument(
        'log_level', default_value='info',
        description='Niveau de log des nœuds Python custom (debug, info, warn, error)')


def make_nodes(starting=None, log_level=None):
    """Construit tous les nœuds du robot.

    starting  : LaunchConfiguration de la zone de départ, passée à ihm/cmd_txt.
                Si None, la zone est choisie via l'IHM (mode match).
    log_level : niveau de log des nœuds Python custom (LaunchConfiguration ou str).
                Si None, lit l'argument de lancement `log_level` (défaut 'info').
    """
    if log_level is None:
        log_level = LaunchConfiguration('log_level', default='info')
    configs, _ = lidar_configs()

    sllidar = Node(
        package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
        parameters=[dict(configs)], output='screen')

    lidar = Node(
        package='lidar', executable='lidar', name='lidar',
        ros_arguments=['--log-level', log_level])

    start_params = [{'Starting': starting}] if starting is not None else []

    ihm = Node(
        package='ihm', executable='ihm', name='ihm',
        parameters=start_params,
        ros_arguments=['--log-level', log_level])

    # Stratégie de jeu : 'txt' (séquentiel) par défaut, 'auto' (décisionnel). Une seule des deux
    # s'exécute selon l'argument `strategy`.
    strategy = LaunchConfiguration('strategy', default='txt')
    cmd_txt = Node(
        package='cmd_txt', executable='cmd_txt', name='cmd_txt',
        parameters=start_params,
        ros_arguments=['--log-level', log_level],
        condition=IfCondition(PythonExpression(["'", strategy, "' != 'auto'"])))

    cmd_auto = Node(
        package='cmd_auto', executable='cmd_auto', name='cmd_auto',
        ros_arguments=['--log-level', log_level],
        condition=IfCondition(PythonExpression(["'", strategy, "' == 'auto'"])))

    communication = Node(
        package='communication', executable='communication', name='communication',
        ros_arguments=['--log-level', log_level])

    timer = Node(package='timer', executable='timer', name='timer',
                 ros_arguments=['--log-level', log_level])

    dynamixel = Node(
        package='dynamixel_sdk_examples', executable='read_write_node',
        name='dynamixel_sdk_examples')

    predict_path = Node(
        package='predict_path', executable='predict_path', name='predict_path',
        ros_arguments=['--log-level', log_level])

    return {
        'sllidar': sllidar, 'lidar': lidar, 'ihm': ihm,
        'cmd_txt': cmd_txt, 'cmd_auto': cmd_auto,
        'communication': communication, 'timer': timer,
        'dynamixel': dynamixel, 'predict_path': predict_path,
    }
