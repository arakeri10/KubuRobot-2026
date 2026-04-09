import rclpy
from rclpy.node import Node
from cmd_clavier.Command import Command, ComType, Type
from time import sleep

from pubsub.keyboad_input import KeyboardInputSubscriber
from pubsub.ihm_pubsub import IHMSubscriber
from pubsub.tirette_pubsub import TiretteSubscriber
from pubsub.timer_pubsub import TimerSubscriber

from pubsub.motor_pubsub import FeedbackMotorSubscriber, InstructionMotorPublisher
from pubsub.action_pubsub import FeedbackActionSubscriber, InstructionActionPublisher
from pubsub.dynamixel_pubsub import FeedbackDynamixelSubscriber, InstructionDynamixelPublisher
from pubsub.sensor_pubsub import FeedbackSensorSubscriber, InstructionSensorPublisher
from pubsub.general_instruction_pubsub import GeneralFeedbackSubscriber, GeneralInstructionsPublisher

program_tirette = [-1, 0, 1]  

class CmdClavier(Node):
    
    def __init__(self):
        super().__init__('cmd_clavier')
        self.get_logger().info("Initialisation de cmd_clavier (Mode Interactif)")
        self.command_list = []
        
        # General Subscribers
        self.keyboard_subscriber = KeyboardInputSubscriber()
        self.ihm_subscriber = IHMSubscriber()
        self.tirette_subscriber = TiretteSubscriber()
        self.timer_subscriber = TimerSubscriber()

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

        self.current_command = None

        # Every Last feedbacks
        self.last_motor_feedback = None
        self.last_action_feedback = None
        self.last_dynamixel_feedback = None
        self.last_sensor_feedback = None
        self.last_general_feedback = None

        self.last_sended_command = None
        self.time_back_to_zone = 13

        self.last_keyboard_input = ""

    def handle_keyboard_commands(self):
        current_input = self.keyboard_subscriber.start.data
        if current_input and current_input != self.last_keyboard_input:
            self.last_keyboard_input = current_input
            
            line = current_input.strip()
            if "#" in line:
                line = line[:line.index("#")]
            
            cmd_str = line.strip()
            if cmd_str:
                try:
                    command = Command(cmd_str)
                    self.command_list.append(command)
                    self.get_logger().info(f"Commande clavier ajoutée à la file : [{command.encode()}]")
                except ValueError as e:
                    self.get_logger().error(f"Erreur lors du décodage de la commande '{cmd_str}': {e}")
                except Exception as e:
                    self.get_logger().error(f"Erreur inattendue clavier: {e}")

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

    def handle_commands(self):
        self.handle_keyboard_commands()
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

        self.get_logger().info(f"Commande envoyée: [{self.current_command.encode()}]")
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
        return len(self.command_list) > 0

    def next_command(self):
        # Si aucune commande n'est en cours, mais qu'il y en a dans la liste, on la charge
        if self.is_current_command_none():
            if self.has_commands():
                self.current_command = self.command_list[0]
            return

        # Si le feedback correspond, on passe à la suivante
        if self.feedback_matches():
            self.get_logger().info(f"Commande exécutée avec succès: {self.current_command}")
            self.command_list.pop(0)

            self.current_command = self.command_list[0] if self.has_commands() else None    

            if not self.is_current_command_none() and self.current_command.type == Type.DELAY:
                self.get_logger().info("Début du délai de la commande suivante")
                sleep(self.current_command.value[0])
                self.get_logger().info("Fin du délai")
                self.command_list.pop(0)
                self.current_command = self.command_list[0] if self.has_commands() else None  

    def back_to_zone(self):
        pass

def idle_spin(cmd_node: CmdClavier):
    rclpy.spin_once(cmd_node.ihm_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.tirette_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.keyboard_subscriber, timeout_sec=0.00000001)
    cmd_node.handle_keyboard_commands()

def match_spin(cmd_node: CmdClavier):
    rclpy.spin_once(cmd_node.motor_feedback_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.action_feedback_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.dynamixel_feedback_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.sensor_feedback_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.ihm_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.tirette_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.timer_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.general_feedback_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(cmd_node.keyboard_subscriber, timeout_sec=0.00000001)
    
def is_time_back_to_zone(cmd_node: CmdClavier):
    return cmd_node.timer_subscriber.time == cmd_node.back_to_zone

def start_match(cmd_node: CmdClavier):
    while cmd_node.tirette_subscriber.tirette == 1: # boucle principale de jeu
            cmd_node.handle_commands()
            cmd_node.next_command()
            cmd_node.send_command()

            if is_time_back_to_zone(cmd_node):
                cmd_node.back_to_zone()
            match_spin(cmd_node)

def main(args=None):
    rclpy.init(args=args)
    cmd_node = CmdClavier()

    while cmd_node.tirette_subscriber.tirette in program_tirette:

        while cmd_node.tirette_subscriber.tirette == -1:
            idle_spin(cmd_node)
            
        cmd_node.get_logger().info(f"Zone de départ sélectionnée : {cmd_node.ihm_subscriber.start.data}")

        # Dans le node txt on attendait un chargement de fichier, ici on se contente d'attendre la tirette à 1
        # Vous pouvez taper des commandes même pendant que la tirette est à 0.
        while cmd_node.tirette_subscriber.tirette == 0:
            idle_spin(cmd_node)

        cmd_node.get_logger().info("Début du Match")
        start_match(cmd_node)
        cmd_node.get_logger().info("Fin du Match")
            
    cmd_node.get_logger().info("Arrêt de cmd_clavier")
    cmd_node.destroy_node()
    rclpy.shutdown()        

if __name__ == '__main__':
    main()