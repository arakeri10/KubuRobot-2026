import rclpy
from rclpy.node import Node
from cmd_txt.Command import Command, ComType, Type, SubType, Doned
import os
import time

from std_msgs.msg import String, Int8
from geometry_msgs.msg import Point, Polygon

program_tirette = [-1, 0, 1]  
# -1: zone non sélectionnée
# 0: Zone selectionné, en attante du début du match
# 1: Match démarré

""" Schéma Table
     	 	  Porte
         ****************
		 *   ********   *
	   E *              * S
	   M *              * M
		 *              *
		 *              *
	     ****************
	   0/0		SC
"""
"""
Ordre des numéro pompes
[3, 2, 1, 4]
"""
ZONE_POSSIBLE = {"0": [1, 1, 2, 2], "1": [1, 2, 1, 2], "2": [2, 1, 1, 2],
                 "3": [2, 2, 1, 1], "4": [2, 1, 2, 1], "5": [1, 2, 2, 1],
                 "-1": [3, 3, 3, 3]}  # 0: zone neutre, 1: zone jaune, 2: zone bleue, 3: zone inconnue

HAND_POS = {SubType.FRONT: 1, SubType.REAR: 2, SubType.LEFT: 3, SubType.RIGHT: 4}
POMP_POS = {"0": "3", "1": "2", "2": "1", "3": "4"}
ZONE_GET = []


class cmd_txt(Node):
    
    def __init__(self):
        super().__init__('cmd_txt')
        self.get_logger().info("Initialisation de cmd_txt")
        self.command_list: list(Command) = []
        self.command_loaded = False

        # General Subscribers
        self.ihm_subscriber = self.create_subscription(String, 'ihm_data', self.handle_ihm_data, 10)
        self.color_subscriber = self.create_subscription(Int8, 'color_data', self.handle_color, 10)
        self.tirette_subscriber = self.create_subscription(Int8, 'tirette', self.handle_tirette, 10)
        self.timer_subscriber = self.create_subscription(Int8, 'timer', self.handle_timer, 10)
        self.zone_data_subscriber = self.create_subscription(String, 'zone_data', self.handle_zone_data, 10)
        self.recalage_subscriber = self.create_subscription(String, 'recalage_request', self.handle_recalage_request, 10)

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
        self.detected_robot_subscriber = self.create_subscription(String, 'detected_robot', self.handle_detected_robot, 10)
        self.path_request_pending = False
        self.last_path_response = None
        self._lidar_reroute_done = False

        # Every Last feedbacks
        self.last_motor_feedback = None
        self.last_action_feedback = None
        self.last_dynamixel_feedback = None
        self.last_sensor_feedback = None
        self.last_general_feedback = None

        self.current_command = None
        self.last_sended_command = None

        self.time_back_to_zone = 7

        self.temporaire = -1

        self.tirette = -1
        self.time = -1
        self.ihm_data = -1
        self.color = -1
        self.zone_color: list[list[int]] = [[3, 3, 3, 3] for _ in range(10)]
        self.zone_data_received = ""
        self.odometry = Point()
        self.detected_robot = Polygon()

        self.start_once = False
        self.end_once = False
        self._delay_until: float | None = None

        self.loop_time = 0.01  # seconds (100 Hz)

        self.get_logger().info("cmd_txt initialisé et prêt à recevoir des commandes")

        self.loop_timer = self.create_timer(self.loop_time, self.main_loop)

    def display_commands(self):
        for idx, command in enumerate(self.command_list):
            self.get_logger().info(f"Instruction {idx + 1}: {command}")

    def load_command(self, file_name: str):
        self.command_list.clear()
        zone_dir = "Blue" if self.color == 1 else "Yellow"
        default_path = f"{os.getcwd()}/src/cmd_txt/cmd_txt/txt/Zone/{zone_dir}/{file_name}.txt"
        fallback_path = f"{os.getcwd()}/src/ihm/ihm/{file_name}.txt"
        files = default_path if os.path.exists(default_path) else fallback_path
        if not os.path.exists(files):
            self.get_logger().error(
                f"Fichier de commandes introuvable: {default_path} (fallback: {fallback_path})"
            )
            return
        self.get_logger().info(f"Chargement des commandes depuis {file_name}")
        with open(files, 'r') as file:
            for line in file:

                if "#" in line:
                    if line.strip() == "# Temporaire":
                        self.temporaire = len(self.command_list)-1
                    line = line[:line.index("#")]
                command = line.strip()

                if not command:
                    self.get_logger().warning("Ligne videe ou commentée ignorée")
                    continue
                try:
                    if command.startswith("PR") and command[-2] == "5":
                        if len(command) > 4:
                            ZONE_GET.append(int(command[-1]))
                            self.get_logger().info(f"Zone à libérer ajoutée: {ZONE_GET[-1]}")
                    if command.startswith("PP") and command[-2] == "5":
                        for i in range(1, 4):
                            self.command_list.append(Command(f"PP{command[2]}{i}"))
                            self.command_list.append(Command("Y100"))
                        self.command_list.append(Command(f"PP{command[2]}{4}"))
                        continue
                    command = Command(command)
                    self.command_list.append(command)
                except ValueError as e:
                    self.get_logger().warning(f"Erreur lors du décodage de la commande '{command}': {e}")

        temp_lst = [data for data in self.command_list]
        for i, data in enumerate(self.command_list):
            if data.type == Type.RELEASE:
                if len(ZONE_GET) == 0:
                    self.get_logger().error("Aucune zone à libérer trouvée pour la commande de release")
                    continue
                idx = temp_lst.index(data)
                temp_lst.pop(idx)
                for pos, color in enumerate(self.zone_color[ZONE_GET[0]-1]):
                    if color == 3 or color == self.color:
                        temp_lst.insert(idx, Command(f"PR{HAND_POS[data.subtype]}{POMP_POS[str(pos)]}"))
                        idx += 1
                        self.temporaire += 1
                    else:
                        temp_lst.insert(self.temporaire, Command(f"PR{HAND_POS[data.subtype]}{POMP_POS[str(pos)]}"))

                ZONE_GET.pop(0)
        self.command_list.clear()
        self.command_list.extend(temp_lst)
                    
        self.command_loaded = True
        self.get_logger().info(f"{len(self.command_list)} commandes chargées depuis {files}")
        self.current_command = self.command_list[0] if self.command_list else None
        self.display_commands()

    def handle_sensor_commands(self, feedback):
        self.get_logger().debug(f"New feedback from sensor {feedback}")
        if feedback.data  != self.last_sensor_feedback:
            self.last_sensor_feedback = feedback.data

    def handle_action_commands(self, feedback):
        self.get_logger().debug(f"New feedback from action {feedback}")
        if feedback.data  != self.last_action_feedback:
            self.last_action_feedback = feedback.data

    def handle_dynamixel_commands(self, feedback):
        self.get_logger().debug(f"New feedback from dynamixel {feedback}")
        if feedback.data  != self.last_dynamixel_feedback:
            self.last_dynamixel_feedback = feedback.data

    def handle_motor_commands(self, feedback):
        self.get_logger().debug(f"New feedback from motor {feedback}")
        if feedback.data  != self.last_motor_feedback:
            self.last_motor_feedback = feedback.data

    def handle_general_commands(self, feedback):
        self.get_logger().debug(f"New feedback from general {feedback}")
        if feedback.data  != self.last_general_feedback:
            self.last_general_feedback = feedback.data

    def handle_path_response(self, current):
        if current.data != self.last_path_response:
            self.last_path_response = current.data
            if self.path_request_pending:
                self.path_request_pending = False
                self.get_logger().info(f"Réponse predict_path reçue: {len(current.data)} waypoints")

    def handle_tirette(self, tirette):
        self.get_logger().debug(f"Tirette state changed: {tirette.data}")
        if tirette.data != self.tirette:
            self.tirette = tirette.data

    def handle_timer(self, timer):
        self.get_logger().debug(f"Timer updated: {timer.data}")
        if timer.data != self.time:
            self.time = timer.data

    def handle_odometry(self, odometry: Point):
        self.get_logger().debug(f"Odometry updated: {odometry}")
        try:
            self.odometry.x = odometry.x
            self.odometry.y = odometry.y
            self.odometry.z = odometry.z
        except ValueError:
            self.get_logger().error(f"Invalid odometry data: {odometry}")

    def handle_detected_robot(self, detected):
        self.get_logger().debug(f"Detected robot updated: {detected.data}")
        points = detected.data.split(";")
        polygon = Polygon()
        for i in range(0, len(points), 2):
            try:
                x = float(points[i])
                y = float(points[i+1])
                polygon.points.append(Point(x, y, 0))
            except ValueError:
                self.get_logger().error(f"Invalid detected robot data: {detected.data}")
        self.detected_robot = polygon

    def handle_zone_data(self, zone_data):
        if zone_data.data != self.zone_data_received:
            self.zone_data_received = zone_data.data
            zone = self.zone_data_received.split(":")
            for i, data in enumerate(zone):
                self.zone_color[len(self.zone_color)-1-i] = ZONE_POSSIBLE[f"{data}"]
            self.get_logger().info(f"Données de la zone mises à jour: {self.zone_color}")
    
    def handle_recalage_request(self, msg: String):
        file_name = (msg.data or "").strip()
        if not file_name:
            self.get_logger().warning("Recalage demandé sans nom de fichier")
            return
        self.get_logger().info(f"Recalage demandé: {file_name}")
        self.load_command(file_name)
    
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

        gx = self.current_command.value[0]
        gy = self.current_command.value[1]
        self.get_logger().info(
            f"Obstacle lidar détecté pendant déplacement → recalcul A* vers ({gx}, {gy})"
        )
        self.command_list[0] = Command(f"W;X{gx};Y{gy}")
        self.current_command = self.command_list[0]
        self.last_sended_command = None
        self._lidar_reroute_done = True

    def is_current_command_none(self):
        return self.current_command is None

    def has_no_new_command(self):
        return self.last_sended_command == self.current_command

    def command_valid(self):
        return self.is_current_command_none() or self.has_no_new_command()

    def send_command(self):
        if self.command_valid():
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
                sx = self.odometry_subscriber.odometry.x
                sy = self.odometry_subscriber.odometry.y
                gx = self.current_command.value[0]
                gy = self.current_command.value[1]
                self.last_path_response = self.path_response_subscriber.path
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
        return not self.path_request_pending

    def feedback_matches(self):
        if self.current_command.com_type == ComType.PREDICT_PATH:
            return self.is_path_response_matching()
        return self.is_motor_feedback_matching() or \
               self.is_action_feedback_matching() or \
               self.is_dynamixel_feedback_matching() or \
               self.is_sensor_feedback_matching() or \
               self.is_general_feedback_matching()

    def has_commands(self):
        return self.command_list

    def all_commands_executed(self):
        self.get_logger().info("Toutes les commandes ont été exécutées.")
        self.command_loaded = False
        self.current_command = None

    def inject_path_waypoints(self):
        waypoints = self.last_path_response or []
        if not waypoints:
            self.get_logger().warn("predict_path: aucun chemin trouvé, déplacement ignoré.")
            return
        move_commands = [
            Command(f"C;X{int(wp['x'])};Y{int(wp['y'])}")
            for wp in waypoints[1:]  # skip first point = position actuelle du robot
        ]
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

            self.current_command = self.command_list[0] if self.has_commands() else None

            if not self.is_current_command_none() and self.current_command.type == Type.DELAY:
                delay_ms = self.current_command.value[0]
                self.get_logger().info(f"Début du délai: {delay_ms} ms")
                self._delay_until = time.monotonic() + delay_ms / 1000.0
                self.command_list.pop(0)
                self.current_command = self.command_list[0] if self.has_commands() else None

    def is_time_back_to_zone(self):
        return self.time == self.time_back_to_zone

    def back_to_zone(self):
        
        self.command_list.clear()

        self.command_list.append(Command("MS2"))

        if self.color == 1:
            self.get_logger().info("Retour en zone Couleur Bleue")
            self.command_list.append(Command("C;X500;Y2450"))
            self.command_list.append(Command("C;X1850;Y2750"))
        elif self.color == 2:
            self.get_logger().info("Retour en zone Couleur Jaune")
            self.command_list.append(Command("C;X500;Y450"))
            self.command_list.append(Command("C;X1850;Y250"))
        
        self.command_list.append(Command("OR+0"))

        self.command_list.append(Command("FIN"))

        self.current_command = self.command_list[0]
        self.last_sended_command = None

    def back_to_zone1(self):

        pass


    def match_loop(self):
        if self._delay_until is not None:
            if time.monotonic() < self._delay_until:
                return
            self.get_logger().info("Fin du délai")
            self._delay_until = None

        # self.handle_lidar_obstacle()
        self.next_command()
        self.send_command()

        if self.is_time_back_to_zone():
            self.back_to_zone()

        # cmd_node.get_logger().info(f"Timer: {cmd_node.timer_subscriber.time.data:.2f}s, Current Command: {cmd_node.current_command}, Feedback: M={cmd_node.motor_feedback_subscriber.feedback} A={cmd_node.action_feedback_subscriber.feedback} D={cmd_node.dynamixel_feedback_subscriber.feedback} S={cmd_node.sensor_feedback_subscriber.feedback} G={cmd_node.general_feedback_subscriber.feedback}")

    def main_loop(self):
        if self.tirette not in program_tirette:
            self.loop_timer.cancel()
            return

        if self.tirette == -1:
            self.command_loaded = False

        elif self.tirette == 0 and self.command_loaded:
            pass
        
        elif self.tirette == 0 and not self.command_loaded:
            self.get_logger().info(f"Zone de départ selectionnée : {self.ihm_data}")
            self.load_command(f"zone_{self.ihm_data}")
        
        elif self.tirette == 1: # boucle princiaple de jeu
            if self.time == 100 and not self.start_once:
                self.get_logger().info("Début du Match")
                self.start_once = True
            elif self.time == 0 and not self.end_once:
                self.get_logger().info("Fin du Match")
                self.end_once = True
            self.match_loop()

        else :
            self.get_logger().warning(f"État de tirette inattendu: {self.tirette}")

def main(args=None):
    rclpy.init(args=args)
    cmd_node = cmd_txt()

    rclpy.spin(cmd_node)
            
    cmd_node.get_logger().info("Arrêt de cmd_txt")
    cmd_node.destroy_node()
    rclpy.shutdown()        

if __name__ == '__main__':
    main()