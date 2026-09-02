"""Logique principale (moteur d'exécution) du robot CDR2026 — couche partagée.

MatchEngine pilote le robot à partir d'une command_list : envoi série par type de
commande, attente des feedbacks, enchaînement, reroute lidar/A*, retour-zone, et
machine à états pilotée par la tirette/le timer.

Les STRATÉGIES en héritent et ne fournissent que la SOURCE des commandes :
  - cmd_txt  : source = fichiers .txt (séquentiel)
  - cmd_auto : source = décisions (DecisionMaker)
via le hook `load_match_plan()` (et, optionnellement, `all_commands_executed()`).
"""
import json
import time

import rclpy

# Compat logger rclpy <-> modules compilés (.so) : voir config/cdr_logging.py
try:
    from cdr_logging import patch_rclpy_logging
    patch_rclpy_logging()
except Exception:
    pass
from rclpy.node import Node

from std_msgs.msg import String, Int8
from geometry_msgs.msg import Point, Polygon

from match_engine.command import Command, ComType, Type, SubType
from match_engine.constants import PROGRAM_TIRETTE, ZONE_POSSIBLE

try:
    from cdr_config import CONFIG
except ImportError:
    CONFIG = None


class MatchEngine(Node):

    NODE_NAME = 'match_engine'

    def __init__(self):
        super().__init__(self.NODE_NAME)
        self.get_logger().info(f"Initialisation de {self.NODE_NAME}")
        self.command_list: list[Command] = []
        self.command_loaded = False

        # General Subscribers
        self.ihm_subscriber = self.create_subscription(String, 'ihm_data', self.handle_ihm_data, 10)
        self.color_subscriber = self.create_subscription(Int8, 'color_data', self.handle_color, 10)
        self.tirette_subscriber = self.create_subscription(Int8, 'tirette', self.handle_tirette, 10)
        self.timer_subscriber = self.create_subscription(Int8, 'timer', self.handle_timer, 10)
        self.zone_data_subscriber = self.create_subscription(String, 'zone_data', self.handle_zone_data, 10)
        self.pause_subscriber = self.create_subscription(Int8, 'pause', self.handle_pause, 10)

        # General Publishers
        self.tirette_publisher = self.create_publisher(Int8, 'tirette', 10)

        # Every Feedback Subscribers
        self.motor_feedback_subscriber = self.create_subscription(String, 'motor_feedback', self.handle_motor_commands, 10)
        self.action_feedback_subscriber = self.create_subscription(String, 'action_feedback', self.handle_action_commands, 10)
        self.dynamixel_feedback_subscriber = self.create_subscription(String, 'dynamixel_feedback', self.handle_dynamixel_commands, 10)
        self.sensor_feedback_subscriber = self.create_subscription(String, 'sensor_feedback', self.handle_sensor_commands, 10)
        self.general_feedback_subscriber = self.create_subscription(String, 'general_feedback', self.handle_general_commands, 10)

        # Every Instruction Publishers
        self.motor_instruction_publisher = self.create_publisher(String, 'instruction_motor', 10)
        self.action_instruction_publisher = self.create_publisher(String, 'instruction_action', 10)
        self.dynamixel_instruction_publisher = self.create_publisher(String, 'instruction_dynamixel', 10)
        self.sensor_instruction_publisher = self.create_publisher(String, 'instruction_sensor', 10)
        self.general_instruction_publisher = self.create_publisher(String, 'instruction_general', 10)

        # predict_path
        self.path_request_publisher = self.create_publisher(String, 'path_request', 10)
        self.path_response_subscriber = self.create_subscription(String, 'path_response', self.handle_path_response, 10)
        self.odometry_subscriber = self.create_subscription(Point, 'odometry', self.handle_odometry, 10)
        self.update_position_subscriber = self.create_subscription(Point, 'update_position', self.handle_update_position, 10)
        self.odometry_publisher = self.create_publisher(Point, 'odometry', 10)
        self.detected_robot_subscriber = self.create_subscription(Polygon, 'detected_robot', self.handle_detected_robot, 10)
        self.path_request_pending = False
        self.last_path_response = None
        self._lidar_reroute_done = False
        self._reroute_cooldown_until = 0.0   # pas de re-reroute des waypoints A* avant cet instant

        # Ré-essai réactif d'une cible inatteignable (adversaire qui bloque le
        # chemin) : on insiste sur la même cible quelques fois avant d'abandonner
        # la zone, au lieu de la lâcher sec (le robot attend devant ; si
        # l'adversaire bouge, il repart). Cf. inject_path_waypoints / send_command.
        self.MAX_PATH_RETRIES = 4
        self.PATH_RETRY_DELAY_S = 1.5
        self._path_retries = 0
        self._last_path_goal = (0, 0)

        # Every Last feedbacks
        self.last_motor_feedback = None
        self.last_action_feedback = None
        self.last_dynamixel_feedback = None
        self.last_sensor_feedback = None
        self.last_general_feedback = None

        self.current_command = None
        self.last_sended_command = None

        self.time_back_to_zone = CONFIG["match"]["time_back_to_zone_s"] if CONFIG else 7

        self.temporaire = -1

        self.tirette = -1
        self.time = -1
        self.ihm_data = -1
        self.color = -1
        self.zone_color: list[list[int]] = [[3, 3, 3, 3] for _ in range(8)]
        self.zone_data_received = ""
        self.odometry = Point()
        self.detected_robot = Polygon()

        self._delay_until: float | None = None

        self.start_once = False
        self.end_once = False
        self.paused = False        # pause/reprise du match : gèle l'avancement de la stratégie
        self._back_to_zone_done = False   # retour-zone déclenché une seule fois par match

        # 50 Hz : largement suffisant pour la machine à états du match.
        self.loop_time = 0.02  # seconds

        self.get_logger().info(f"{self.NODE_NAME} initialisé et prêt")

        self.loop_timer = self.create_timer(self.loop_time, self.main_loop)

    def display_commands(self):
        for idx, command in enumerate(self.command_list):
            self.get_logger().info(f"Instruction {idx + 1}: {command}")

    # ── Hook SOURCE des commandes (fourni par la stratégie) ─────────────────
    def load_match_plan(self):
        """Construit la command_list initiale du match. À implémenter par la stratégie."""
        raise NotImplementedError("La stratégie doit implémenter load_match_plan()")

    def _prepend_recalage(self):
        """Auto-recalage début de match : insère EN TÊTE de la command_list la séquence
        de recalage de la couleur, si `recalage.auto_at_start` est vrai dans la config.
        Séquence à fournir dans config/robot.yaml (recalage.sequence.blue/yellow), SANS le FIN.
        Indépendant de la stratégie -> profite à cmd_txt comme à cmd_auto.
        """
        if not self.command_loaded:
            return
        rec = (CONFIG or {}).get("recalage", {})
        if not rec.get("auto_at_start"):
            return
        key = "blue" if self.color == 1 else "yellow" if self.color == 2 else None
        seq = rec.get("sequence", {}).get(key, []) if key else []
        cmds = []
        for raw in seq:
            try:
                cmds.append(Command(raw))
            except ValueError as exc:
                self.get_logger().warning(f"Recalage: commande invalide '{raw}': {exc}")
        if cmds:
            self.command_list[:0] = cmds          # insère en tête (avant la stratégie)
            self.current_command = self.command_list[0]
            self.last_sended_command = None
            self.get_logger().info(f"Auto-recalage début de match : {len(cmds)} commande(s)")

    # ── Feedbacks ───────────────────────────────────────────────────────────
    def handle_sensor_commands(self, feedback):
        self.get_logger().debug(f"New feedback from sensor {feedback}")
        if feedback.data != self.last_sensor_feedback:
            self.last_sensor_feedback = feedback.data

    def handle_action_commands(self, feedback):
        self.get_logger().debug(f"New feedback from action {feedback}")
        if feedback.data != self.last_action_feedback:
            self.last_action_feedback = feedback.data

    def handle_dynamixel_commands(self, feedback):
        self.get_logger().debug(f"New feedback from dynamixel {feedback}")
        if feedback.data != self.last_dynamixel_feedback:
            self.last_dynamixel_feedback = feedback.data

    def handle_motor_commands(self, feedback):
        self.get_logger().debug(f"New feedback from motor {feedback}")
        if feedback.data != self.last_motor_feedback:
            self.last_motor_feedback = feedback.data

    def handle_general_commands(self, feedback):
        self.get_logger().debug(f"New feedback from general {feedback}")
        if feedback.data != self.last_general_feedback:
            self.last_general_feedback = feedback.data

    def handle_path_response(self, current):
        if current.data != self.last_path_response:
            self.last_path_response = current.data
            if self.path_request_pending:
                self.path_request_pending = False
                self.get_logger().info(
                    f"Réponse predict_path reçue: {current.data.count('\"x\"')} waypoints")

    # ── Entrées d'état ──────────────────────────────────────────────────────
    def handle_tirette(self, tirette):
        self.get_logger().debug(f"Tirette state changed: {tirette.data}")
        if tirette.data != self.tirette:
            self.tirette = tirette.data
        if tirette.data == 2:
            # Signal de fin/arrêt général : on coupe proprement ce nœud.
            self.get_logger().info(f"tirette=2 : arrêt propre de {self.NODE_NAME}")
            rclpy.shutdown()

    def handle_timer(self, timer):
        self.get_logger().debug(f"Timer updated: {timer.data}")
        if timer.data != self.time:
            self.time = timer.data

    def handle_pause(self, msg):
        paused = bool(msg.data)
        if paused != self.paused:
            self.paused = paused
            self.get_logger().info("Match en pause" if paused else "Reprise du match")

    def handle_odometry(self, odometry: Point):
        self.get_logger().debug(f"Odometry updated: {odometry}")
        try:
            self.odometry.x = odometry.x
            self.odometry.y = odometry.y
            self.odometry.z = odometry.z
        except ValueError:
            self.get_logger().error(f"Invalid odometry data: {odometry}")

    def handle_detected_robot(self, detected):
        self.get_logger().debug(f"Detected robot updated: {detected.points}")
        self.detected_robot = detected

    def handle_zone_data(self, zone_data):
        if zone_data.data != self.zone_data_received:
            self.zone_data_received = zone_data.data
            zone = self.zone_data_received.split(":")
            for i, data in enumerate(zone):
                if i >= len(self.zone_color):
                    # L'ancienne garde (i > 10) laissait les champs 9..11 passer en
                    # indices négatifs : ils écrasaient la FIN du tableau en silence.
                    self.get_logger().warning(f"Nombre de zones dépassé dans zone_data: {self.zone_data_received}")
                    break
                colors = ZONE_POSSIBLE.get(data)
                if colors is None:
                    # Clé inconnue : KeyError dans un callback tuait le nœud en match.
                    self.get_logger().warning(f"Configuration de zone inconnue '{data}' dans zone_data")
                    colors = [3, 3, 3, 3]
                self.zone_color[len(self.zone_color)-1-i] = list(colors)
            self.get_logger().info(f"Données de la zone mises à jour: {self.zone_color}")

    def handle_color(self, color):
        if color.data != self.color:
            self.color = color.data
            self.get_logger().info(f"New color: {self.color}")

    def handle_ihm_data(self, ihm_data):
        self.get_logger().debug(f"New IHM data: {ihm_data.data}")
        if ihm_data.data != self.ihm_data:
            self.ihm_data = ihm_data.data
            self.get_logger().info(f"Zone de départ selectionnée : {self.ihm_data}")

    def handle_update_position(self, position: Point):
        self.get_logger().debug(f"Position update received: {position}")
        try:
            self.odometry.x = position.x
            self.odometry.y = position.y
            self.odometry.z = position.z
            msg = String()
            msg.data = Command.get_update_position_command(self.odometry.x, self.odometry.y, self.odometry.z).encode()
            self.motor_instruction_publisher.publish(msg)
            self.get_logger().info(f"Position mise à jour: ({position.x}, {position.y}, {position.z})")
        except ValueError:
            self.get_logger().error(f"Invalid position data: {position}")

    # ── Reroute lidar / A* ──────────────────────────────────────────────────
    def handle_lidar_obstacle(self):
        if self.current_command is None:
            return
        if self.current_command.com_type != ComType.MOTOR:
            return
        if self.current_command.subtype != SubType.COORDINATE_MOVE:
            return
        if self._lidar_reroute_done:
            return
        if not self.detected_robot.points:
            return
        # Waypoint issu d'A* : le chemin contourne déjà l'obstacle, on ne re-route pas
        # tant que le cooldown court (sinon boucle infinie de reroute à 50 Hz, l'adversaire
        # restant détecté en continu). Après le cooldown (robot bloqué, adversaire qui
        # suit...), un re-reroute depuis la position courante redevient possible.
        if getattr(self.current_command, 'from_astar', False) \
                and time.monotonic() < self._reroute_cooldown_until:
            return

        # Destination réelle : si on suit déjà un chemin A* (waypoints from_astar),
        # la vraie cible est le DERNIER waypoint de la série en tête, pas le
        # micro-waypoint courant (~25 mm devant). Viser ce micro-waypoint faisait
        # demander à predict_path un chemin d'une cellule -> 1 waypoint "tout
        # droit" vers l'adversaire (cf. sim.log). On collapse donc toute la série
        # A* périmée en une seule requête G vers la destination, replanifiée
        # depuis la position courante en tenant compte de l'obstacle.
        if getattr(self.current_command, 'from_astar', False):
            k = 0
            while k < len(self.command_list) and getattr(self.command_list[k], 'from_astar', False):
                k += 1
            dest = self.command_list[k - 1]
            gx, gy = dest.value[0], dest.value[1]
            del self.command_list[:k]
            self.command_list.insert(0, Command(f"G;X{gx};Y{gy}"))
        else:
            gx, gy = self.current_command.value[0], self.current_command.value[1]
            self.command_list[0] = Command(f"G;X{gx};Y{gy}")
        self.get_logger().info(
            f"Obstacle lidar détecté pendant déplacement → recalcul A* vers ({gx}, {gy})"
        )
        self.current_command = self.command_list[0]
        self.last_sended_command = None
        self._lidar_reroute_done = True

    # ── Envoi / feedback / enchaînement ─────────────────────────────────────
    def is_current_command_none(self):
        return self.current_command is None

    def has_no_new_command(self):
        return self.last_sended_command == self.current_command

    def command_not_valid(self):
        return self.is_current_command_none() or self.has_no_new_command()

    def send_command(self):
        if self.command_not_valid():
            return

        # Ré-essai d'une cible inatteignable : on patiente avant de re-demander
        # un chemin (return AVANT de toucher last_sended_command, sinon la garde
        # has_no_new_command bloquerait l'envoi pour toujours).
        retry_after = getattr(self.current_command, 'retry_after', None)
        if retry_after is not None and time.monotonic() < retry_after:
            return

        if self.current_command.type == Type.DELAY:
            # Un délai est interne au moteur : il ne part pas sur le fil.
            # (Avant : publié en commande générale -> écrit sur les 2 STM32,
            # qui devaient acquitter une trame qui ne les concernait pas.)
            self.last_sended_command = self.current_command
            if self._delay_until is None:
                delay_ms = self.current_command.value[0]
                self.get_logger().info(f"Début du délai: {delay_ms} ms")
                self._delay_until = time.monotonic() + delay_ms / 1000.0
            return

        self.last_sended_command = self.current_command
        self.get_logger().info(f'COMMANDE : {self.current_command}')
        self.get_logger().info(f"Commande suivante envoyée: [{self.current_command.encode()}]")
        self.get_logger().info(f"Attente de la validation : {self.current_command.feedback_command()}")

        command = String()
        command.data = self.current_command.encode()
        match(self.current_command.com_type):

            case ComType.MOTOR:
                self.motor_instruction_publisher.publish(command)

            case ComType.ACTION:
                self.action_instruction_publisher.publish(command)

            case ComType.DYNAMIXEL:
                self.dynamixel_instruction_publisher.publish(command)

            case ComType.SENSOR:
                self.sensor_instruction_publisher.publish(command)

            case ComType.ALL:
                self.general_instruction_publisher.publish(command)

            case ComType.PREDICT_PATH:
                sx = self.odometry.x
                sy = self.odometry.y
                gx = self.current_command.value[0]
                gy = self.current_command.value[1]
                self._last_path_goal = (gx, gy)   # mémorisé pour un éventuel ré-essai
                self.last_path_response = "None"
                self.path_request_pending = True
                command.data = f"{sx};{sy};{gx};{gy}"
                self.path_request_publisher.publish(command)
                self.get_logger().info(f"Requête de chemin envoyée: start=({sx:.1f}, {sy:.1f}) goal=({gx}, {gy})")

            case _:
                self.get_logger().error(f"Type de commande inconnu: {self.current_command.com_type}")

    def is_motor_feedback_matching(self):
        return self.last_motor_feedback == f"{self.current_command.feedback_command()}"

    def is_action_feedback_matching(self):
        return self.last_action_feedback == f"{self.current_command.feedback_command()}"

    def is_dynamixel_feedback_matching(self):
        return self.last_dynamixel_feedback == f"{self.current_command.feedback_command()}"

    def is_sensor_feedback_matching(self):
        return self.last_sensor_feedback == f"{self.current_command.feedback_command()}"

    def is_general_feedback_matching(self):
        return self.last_general_feedback == f"{self.current_command.feedback_command()}"

    def is_path_response_matching(self):
        if self.current_command.com_type != ComType.PREDICT_PATH:
            return False
        if self.last_sended_command != self.current_command:
            # Requête pas encore envoyée pour CE G (ex. reroute fraîchement converti) :
            # sans cette garde, next_command le considérait exécuté au même tick et
            # réinjectait l'ANCIEN last_path_response (chemin périmé, jamais recalculé).
            return False
        return not self.path_request_pending

    def feedback_matches(self):
        if self.current_command.com_type == ComType.PREDICT_PATH:
            return self.is_path_response_matching()
        return self.current_command.feedback_command() in (self.last_motor_feedback, self.last_action_feedback,
                            self.last_dynamixel_feedback, self.last_sensor_feedback,
                            self.last_general_feedback)

    def has_commands(self):
        return len(self.command_list) > 0

    def all_commands_executed(self):
        self.get_logger().info("Toutes les commandes ont été exécutées.")
        self.command_loaded = False
        self.current_command = None

    def inject_path_waypoints(self):
        try:
            waypoints = json.loads(self.last_path_response) if self.last_path_response else []
        except (json.JSONDecodeError, TypeError):
            self.get_logger().error("predict_path: réponse JSON invalide.")
            return
        if not waypoints:
            # Cible inatteignable (adversaire qui bloque). Au lieu d'abandonner la
            # zone sec, on RE-DEMANDE la même cible après une courte attente, N fois.
            # Le robot patiente devant l'obstacle ; si l'adversaire dégage, il repart.
            self._path_retries += 1
            if self._path_retries <= self.MAX_PATH_RETRIES:
                gx, gy = self._last_path_goal
                retry = Command(f"G;X{gx};Y{gy}")
                retry.retry_after = time.monotonic() + self.PATH_RETRY_DELAY_S
                self.command_list.insert(0, retry)
                self.get_logger().warn(
                    f"predict_path: aucun chemin -> ré-essai "
                    f"{self._path_retries}/{self.MAX_PATH_RETRIES} dans {self.PATH_RETRY_DELAY_S}s")
                return
            self._path_retries = 0
            self.get_logger().warn(
                "predict_path: cible toujours inatteignable, abandon de l'objectif.")
            return
        self._path_retries = 0
        move_commands = [
            Command(f"C;X{int(wp['x'])};Y{int(wp['y'])}")
            for wp in waypoints[1:]  # skip first point = position actuelle du robot
        ]
        for c in move_commands:
            c.from_astar = True      # waypoint d'évitement : ne pas re-déclencher le reroute
        self._reroute_cooldown_until = time.monotonic() + 2.0
        self.command_list = move_commands + self.command_list
        self.get_logger().info(f"Chemin injecté: {len(move_commands)} waypoints")

    def next_command(self):

        if self.is_current_command_none():
            return

        if self.feedback_matches():

            self.get_logger().info(f"Commande exécutée: {self.current_command}")

            if not self.has_commands():
                self.all_commands_executed()
                return

            completed_command = self.current_command
            self.command_list.pop(0)
            self._lidar_reroute_done = False

            if completed_command.type == Type.START:
                start = Point()
                start.x = float(completed_command.value[0])
                start.y = float(completed_command.value[1])
                start.z = float(completed_command.value[2])
                self.odometry_publisher.publish(start)
                self.get_logger().info(
                    f"Position initiale odométrie: ({completed_command.value[0]}, {completed_command.value[1]}, {completed_command.value[2]})")

            if completed_command.com_type == ComType.PREDICT_PATH:
                self.inject_path_waypoints()

            if self.has_commands():
                self.current_command = self.command_list[0]
            # (Le démarrage du délai d'une commande DELAY vit dans send_command.)

    # ── Retour-zone ─────────────────────────────────────────────────────────
    def is_time_back_to_zone(self):
        return self.time == self.time_back_to_zone

    def back_to_zone(self):

        self.command_list.clear()

        self.command_list.append(Command("MS2"))

        # Coords retour-zone : source config/robot.yaml (back_to_zone), fallback littéral.
        zones = (CONFIG or {}).get("back_to_zone") or {
            "blue": [[500, 2450], [1850, 2750]],
            "yellow": [[500, 450], [1850, 250]],
        }
        if self.color == 1:
            self.get_logger().info("Retour en zone Couleur Bleue")
            points = zones["blue"]
        elif self.color == 2:
            self.get_logger().info("Retour en zone Couleur Jaune")
            points = zones["yellow"]
        else:
            points = []
        for x, y in points:
            self.command_list.append(Command(f"C;X{x};Y{y}"))

        self.command_list.append(Command("OR+0"))

        self.command_list.append(Command("FIN"))

        self.current_command = self.command_list[0]
        self.last_sended_command = None

    # ── Boucles ─────────────────────────────────────────────────────────────
    def match_loop(self):

        if self.paused:          # match en pause : on ne fait plus avancer la stratégie
            return

        if self._delay_until is not None:

            if time.monotonic() < self._delay_until:
                return

            self.get_logger().info("Fin du délai")
            self._delay_until = None

            self.command_list.pop(0) if self.has_commands() else None

            self.current_command = self.command_list[0] if self.has_commands() else None

        self.handle_lidar_obstacle()
        self.next_command()
        self.send_command()

        # One-shot : time==time_back_to_zone est vrai pendant toute la seconde -> sans
        # garde, back_to_zone() repartait à chaque tick (50 Hz), ré-envoyant MS2 en boucle.
        if self.is_time_back_to_zone() and not self._back_to_zone_done:
            self._back_to_zone_done = True
            self.back_to_zone()

    def main_loop(self):
        if self.tirette not in PROGRAM_TIRETTE:
            self.loop_timer.cancel()
            return

        if self.tirette == -1:
            self.command_loaded = False

        elif self.tirette == 0 and self.command_loaded:
            self.get_logger().debug("Plan déjà préparé, attente du lancement du match")

        elif self.tirette == 0 and not self.command_loaded:
            self.get_logger().info(f"Préparation du plan de match (zone {self.ihm_data})")
            self.load_match_plan()
            self._prepend_recalage()

        elif self.tirette == 1:  # boucle principale de jeu
            if self.time == 100 and not self.start_once:
                self.get_logger().info("Début du Match")
                self.start_once = True
            elif self.time == 0 and not self.end_once:
                self.get_logger().info("Fin du Match")
                self.end_once = True
            self.match_loop()

        else:
            self.get_logger().warning(f"État de tirette inattendu: {self.tirette}")
