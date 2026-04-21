import rclpy
from rclpy.node import Node
from cmd_txt.Command import Command, ComType, Type, Doned
import os
from time import sleep

from pubsub.ihm_pubsub import IHMSubscriber, IHMFeedbackPublisher
from pubsub.tirette_pubsub import TiretteSubscriber
from pubsub.timer_pubsub import TimerSubscriber

from pubsub.motor_pubsub import FeedbackMotorSubscriber, InstructionMotorPublisher
from pubsub.action_pubsub import FeedbackActionSubscriber, InstructionActionPublisher
from pubsub.dynamixel_pubsub import FeedbackDynamixelSubscriber, InstructionDynamixelPublisher
from pubsub.sensor_pubsub import FeedbackSensorSubscriber, InstructionSensorPublisher
from pubsub.general_instruction_pubsub import GeneralFeedbackSubscriber, GeneralInstructionsPublisher
from pubsub.zone_data_pubsub import ZoneDataSubscriber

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
        self.ihm_feedback_publisher = IHMFeedbackPublisher()

        # Every Instruction Publishers
        self.motor_instruction_publisher = InstructionMotorPublisher()
        self.action_instruction_publisher = InstructionActionPublisher()
        self.dynamixel_instruction_publisher = InstructionDynamixelPublisher()
        self.sensor_instruction_publisher = InstructionSensorPublisher()
        self.general_instruction_publisher = GeneralInstructionsPublisher()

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
                        ZONE_GET.append(command[-1])
                    command = Command(command)
                    self.command_list.append(command)
                except ValueError as e:
                     self.get_logger().error(f"Erreur lors du décodage de la commande '{command}': {e}")

        # temp_lst = [data for data in command_list]
        # for i, data in enumerate(self.command_list):
        #     if data.type == Type.RELEASE:
        #         cmd = data
        #         temp_lst.pop(i)
        #         id = i
        #         for pos, color in enumerate(self.zone_color[ZONE_GET[0]]):
        #             if color == self.color:
        #                 cmd.value[0] = pos
        #                 temp_lst.insert(id,)
        #                 id += 1
        #         ZONE_GET.pop(0)
                    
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

    def handle_ihm_data(self):
        if self.ihm_subscriber.start.data != self.last_ihm_data_received:
            self.last_ihm_data_received = self.ihm_subscriber.start.data
            self.get_logger().info(f"Nouvelle donnée IHM reçue: {self.last_ihm_data_received}")
            self.process_ihm_data()

    def process_ihm_data(self):
        ihm_data = Command.decode(self.last_ihm_data_received)
        if ihm_data is None:
            self.get_logger().error(f"Donnée IHM invalide reçue: {self.last_ihm_data_received}")
            return
        self.get_logger().info(f"Donnée IHM décodée: {ihm_data}")
        self.zone_color = ihm_data.value
        self.get_logger().info(f"Couleurs des zones mises à jour: {self.zone_color}")
        ihm_data.isDone = Doned.DONE
        self.ihm_feedback_publisher._publish(ihm_data.encode())

    def handle_commands(self):
        self.handle_motor_commands()
        self.handle_action_commands()
        self.handle_dynamixel_commands()
        self.handle_sensor_commands()
        self.handle_general_commands()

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

    def feedback_matches(self):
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

    def next_command(self):

        if self.is_current_command_none():
            return

        if self.feedback_matches():

            self.get_logger().info(f"Commande exécutée: {self.current_command}")

            if not self.has_commands():
                self.all_commands_executed()
                return

            self.command_list.pop(0)

            self.current_command = self.command_list[0] if self.has_commands() else None    

            if not self.is_current_command_none() and self.current_command.type == Type.DELAY:
                self.get_logger().info("Début du délai de la commande suivante")

                sleep(self.current_command.value[0]/1000)

                self.get_logger().info("Fin du délai")

                self.command_list.pop(0)

                self.current_command = self.command_list[0] if self.has_commands() else None

    def back_to_zone(self):
        # TODO programme de retour en zone
        pass

    def handle_man_zone_data(self):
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

            cmd_node.handle_man_zone_data()

            if os.environ.get('DISPLAY'):
                cmd_node.handle_ihm_data()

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