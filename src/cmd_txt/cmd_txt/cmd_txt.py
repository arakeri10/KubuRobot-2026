import rclpy
from rclpy.node import Node
from cmd_txt.Command import Command, ComType, Type, SubType, Doned
import os
from time import sleep

from pubsub.ihm_pubsub import IHMSubscriber
from pubsub.tirette_pubsub import TiretteSubscriber, TirettePublisher
from pubsub.timer_pubsub import TimerSubscriber, TimerPublisher

from pubsub.motor_pubsub import FeedbackMotorSubscriber, InstructionMotorPublisher
from pubsub.action_pubsub import FeedbackActionSubscriber, InstructionActionPublisher
from pubsub.dynamixel_pubsub import FeedbackDynamixelSubscriber, InstructionDynamixelPublisher
from pubsub.sensor_pubsub import FeedbackSensorSubscriber, InstructionSensorPublisher
from pubsub.general_instruction_pubsub import GeneralFeedbackSubscriber, GeneralInstructionsPublisher
from pubsub.zone_data_pubsub import ZoneDataSubscriber
from pubsub.path_pubsub import PathRequestPublisher, PathResponseSubscriber
from pubsub.odometry_pubsub import OdometrySubscriber
from pubsub.detected_robot_pubsub import DetectedRobotSubscriber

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
                 "3": [2, 2, 1, 1], "4": [2, 1, 2, 1], "5": [1, 2, 2, 1]}

HAND_POS = {SubType.FRONT: 1, SubType.REAR: 2, SubType.LEFT: 3, SubType.RIGHT: 4}
POMP_POS = {"0": "3", "1": "2", "2": "1", "3": "4"}
ZONE_GET = []


class cmd_txt(Node):
    
    def __init__(self):
        super().__init__('cmd_txt')
        self.get_logger().info("Initialisation de cmd_txt")
        self.command_list: list(Command) = []
        self.command_loaded = False

        self.zone_color: list[list[int]] = [[3, 3, 3, 3] for _ in range(10)]
        self.color = 2

        # General Subscribers
        self.ihm_subscriber = IHMSubscriber()
        self.tirette_subscriber = TiretteSubscriber()
        self.timer_subscriber = TimerSubscriber()
        self.zone_data_subscriber = ZoneDataSubscriber()

        # Every Feedback Subscribers
        self.motor_feedback_subscriber = FeedbackMotorSubscriber()
        self.action_feedback_subscriber = FeedbackActionSubscriber()
        self.dynamixel_feedback_subscriber = FeedbackDynamixelSubscriber()
        self.sensor_feedback_subscriber = FeedbackSensorSubscriber()
        self.general_feedback_subscriber = GeneralFeedbackSubscriber()

        # Every Instruction Publishers
        self.motor_instruction_publisher = InstructionMotorPublisher()
        self.action_instruction_publisher = InstructionActionPublisher()
        self.dynamixel_instruction_publisher = InstructionDynamixelPublisher()
        self.sensor_instruction_publisher = InstructionSensorPublisher()
        self.general_instruction_publisher = GeneralInstructionsPublisher()

        # predict_path
        self.path_request_publisher = PathRequestPublisher()
        self.path_response_subscriber = PathResponseSubscriber()
        self.odometry_subscriber = OdometrySubscriber()
        self.detected_robot_subscriber = DetectedRobotSubscriber()
        self.path_request_pending = False
        self.last_path_response = None
        self._lidar_reroute_done = False

        self.current_command = None

        # Every Last feedbacks
        self.last_motor_feedback = None
        self.last_action_feedback = None
        self.last_dynamixel_feedback = None
        self.last_sensor_feedback = None
        self.last_general_feedback = None

        self.last_ihm_data_received = None
        self.zone_data_received = ""

        self.last_sended_command = None

        self.time_back_to_zone = 13

    def display_commands(self):
        for idx, command in enumerate(self.command_list):
            self.get_logger().info(f"Instruction {idx + 1}: {command}")

    def load_command(self, file_name: str):
        self.command_list.clear()
        files = f"{os.getcwd()}/src/cmd_txt/cmd_txt/txt/Zone/{file_name}.txt"
        self.get_logger().info(f"Chargement des commandes depuis {file_name}")
        with open(files, 'r') as file:
            for line in file:

                if "#" in line:
                    line = line[:line.index("#")]
                command = line.strip()

                if not command:
                    self.get_logger().warning("Ligne videe ou commentée ignorée")
                    continue
                try:
                    if command.startswith("PP"):
                        ZONE_GET.append(int(command[-1]))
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
                idx = temp_lst.index(data)
                temp_lst.pop(idx)
                for pos, color in enumerate(self.zone_color[ZONE_GET[0]-1]):
                    if color == (2 if int(self.color) % 2 else 1):
                        temp_lst.insert(idx, Command(f"PR{HAND_POS[data.subtype]}{POMP_POS[str(pos)]}"))
                        idx += 1
                    else:
                        temp_lst.insert(-2, Command(f"PR{HAND_POS[data.subtype]}{POMP_POS[str(pos)]}"))

                ZONE_GET.pop(0)
        self.command_list.clear()
        self.command_list.extend(temp_lst)
                    
        self.command_loaded = True
        self.get_logger().info(f"{len(self.command_list)} commandes chargées depuis {files}")
        self.current_command = self.command_list[0] if self.command_list else None
        self.display_commands()

    def handle_sensor_commands(self):
        if self.sensor_feedback_subscriber.feedback != self.last_sensor_feedback:
            self.last_sensor_feedback = self.sensor_feedback_subscriber.feedback

    def handle_action_commands(self):
        if self.action_feedback_subscriber.feedback != self.last_action_feedback:
            self.last_action_feedback = self.action_feedback_subscriber.feedback

    def handle_dynamixel_commands(self):
        if self.dynamixel_feedback_subscriber.feedback != self.last_dynamixel_feedback:
            self.last_dynamixel_feedback = self.dynamixel_feedback_subscriber.feedback

    def handle_motor_commands(self):
        if self.motor_feedback_subscriber.feedback != self.last_motor_feedback:
            self.last_motor_feedback = self.motor_feedback_subscriber.feedback

    def handle_general_commands(self):
        if self.general_feedback_subscriber.feedback != self.last_general_feedback:
            self.last_general_feedback = self.general_feedback_subscriber.feedback

    def handle_path_response(self):
        current = self.path_response_subscriber.path
        if current != self.last_path_response:
            self.last_path_response = current
            if self.path_request_pending:
                self.path_request_pending = False
                self.get_logger().info(f"Réponse predict_path reçue: {len(current)} waypoints")

    def handle_lidar_obstacle(self):
        if self.current_command is None:
            return
        if self.current_command.com_type != ComType.MOTOR:
            return
        if self.current_command.subtype != SubType.COORDINATE_MOVE:
            return
        if self._lidar_reroute_done:
            return
        if not self.detected_robot_subscriber.polygon.points:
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

    def handle_commands(self):
        self.handle_motor_commands()
        self.handle_action_commands()
        self.handle_dynamixel_commands()
        self.handle_sensor_commands()
        self.handle_general_commands()
        self.handle_path_response()
        self.handle_lidar_obstacle()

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

        self.get_logger().info(f"Commande suivante envoyée: [{self.current_command.encode()}]")
        self.get_logger().info(f"Attente de la validation : {self.current_command.feedback_command()}")

        match(self.current_command.com_type):

            case ComType.MOTOR:
                self.motor_instruction_publisher._publish(self.current_command.encode())

            case ComType.ACTION:
                self.action_instruction_publisher._publish(self.current_command.encode())

            case ComType.DYNAMIXEL:
                self.dynamixel_instruction_publisher._publish(self.current_command.encode())

            case ComType.SENSOR:
                self.sensor_instruction_publisher._publish(self.current_command.encode())

            case ComType.ALL:
                self.general_instruction_publisher._publish(self.current_command.encode())

            case ComType.PREDICT_PATH:
                sx = self.odometry_subscriber.odometry.x
                sy = self.odometry_subscriber.odometry.y
                gx = self.current_command.value[0]
                gy = self.current_command.value[1]
                self.last_path_response = self.path_response_subscriber.path
                self.path_request_pending = True
                self.path_request_publisher._publish(sx, sy, gx, gy)
                self.get_logger().info(f"Requête de chemin envoyée: start=({sx:.1f}, {sy:.1f}) goal=({gx}, {gy})")

            case _:
                self.get_logger().error(f"Type de commande inconnu: {self.current_command.com_type}")

    def is_motor_feedback_matching(self):
        return self.motor_feedback_subscriber.feedback == f"{self.current_command.feedback_command()}"
    
    def is_action_feedback_matching(self):
        return self.action_feedback_subscriber.feedback == f"{self.current_command.feedback_command()}"

    def is_dynamixel_feedback_matching(self):
        return self.dynamixel_feedback_subscriber.feedback == f"{self.current_command.feedback_command()}"

    def is_sensor_feedback_matching(self):
        return self.sensor_feedback_subscriber.feedback == f"{self.current_command.feedback_command()}"

    def is_general_feedback_matching(self):
        return self.general_feedback_subscriber.feedback == f"{self.current_command.feedback_command()}"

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
                self.odometry_subscriber.odometry.x = float(completed_command.value[0])
                self.odometry_subscriber.odometry.y = float(completed_command.value[1])
                self.get_logger().info(
                    f"Position initiale odométrie: ({completed_command.value[0]}, {completed_command.value[1]})")

            if completed_command.com_type == ComType.PREDICT_PATH:
                self.inject_path_waypoints()

            self.current_command = self.command_list[0] if self.has_commands() else None

            if not self.is_current_command_none() and self.current_command.type == Type.DELAY:
                self.get_logger().info("Début du délai de la commande suivante")

                sleep(self.current_command.value[0]/1000)

                self.get_logger().info("Fin du délai")

                self.command_list.pop(0)
                self.get_logger().info(f"Next Commande : {self.command_list[0]}")

                self.current_command = self.command_list[0] if self.has_commands() else None

    def back_to_zone(self):
        # TODO programme de retour en zone
        pass

    def handle_zone_data(self):
        if self.zone_data_subscriber.feedback != self.zone_data_received:
            self.zone_data_received = self.zone_data_subscriber.feedback
            zone = self.zone_data_received.split(":")
            for i, data in enumerate(zone):
                self.zone_color[i] = ZONE_POSSIBLE[f"{data}"]
            self.get_logger().info(f"Données de la zone mises à jour: {self.zone_color}")
        if self.ihm_subscriber.start.data != self.color:
            self.color = self.ihm_subscriber.start.data
            self.get_logger().info(f"New color: {self.color}")

def idle_spin(cmd_node: cmd_txt):
    rclpy.spin_once(cmd_node.ihm_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.tirette_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.zone_data_subscriber, timeout_sec=0.00000001)  

def match_spin(cmd_node: cmd_txt):
    rclpy.spin_once(cmd_node.motor_feedback_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.action_feedback_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.dynamixel_feedback_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.sensor_feedback_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.ihm_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.tirette_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.timer_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.general_feedback_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.path_response_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.odometry_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.detected_robot_subscriber, timeout_sec=0.00000001)
    
def is_time_back_to_zone(cmd_node: cmd_txt):
    return cmd_node.timer_subscriber.time == cmd_node.back_to_zone

def start_match(cmd_node: cmd_txt):
    while cmd_node.tirette_subscriber.tirette == 1: # boucle princiaple de jeu

            cmd_node.handle_commands()
            cmd_node.next_command()
            cmd_node.send_command()

            if is_time_back_to_zone(cmd_node):
                cmd_node.back_to_zone()
            match_spin(cmd_node)

def main(args=None):
    rclpy.init(args=args)
    cmd_node = cmd_txt()

    while cmd_node.tirette_subscriber.tirette in program_tirette:

        while cmd_node.tirette_subscriber.tirette == -1:
            idle_spin(cmd_node)

            cmd_node.handle_zone_data()

            cmd_node.command_loaded = False
        cmd_node.get_logger().info(f"Zone de départ selectionnée : {cmd_node.ihm_subscriber.start.data}")

        while cmd_node.tirette_subscriber.tirette == 0 and not cmd_node.command_loaded:
            cmd_node.load_command(f"zone_{cmd_node.ihm_subscriber.start.data}")
            idle_spin(cmd_node)

        while cmd_node.tirette_subscriber.tirette == 0 and cmd_node.command_loaded:
            idle_spin(cmd_node)

        cmd_node.get_logger().info("Début du Match")
        start_match(cmd_node)
        cmd_node.get_logger().info("Fin du Match")
            
    cmd_node.get_logger().info("Arrêt de cmd_txt")
    cmd_node.destroy_node()
    rclpy.shutdown()        

if __name__ == '__main__':
    main()