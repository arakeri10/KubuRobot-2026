import rclpy
from rclpy.node import Node
from cmd_txt.Command import Command, ComType, comTypeCmdKey
import os
from geometry_msgs.msg import Point
from time import sleep


from pubsub.motor_pubsub import InstructionMotorSubscriber, FeedbackMotorPublisher
from pubsub.action_pubsub import InstructionActionSubscriber, FeedbackActionPublisher
from pubsub.dynamixel_pubsub import InstructionDynamixelSubscriber, FeedbackDynamixelPublisher
from pubsub.sensor_pubsub import InstructionSensorSubscriber, FeedbackSensorPublisher
from pubsub.general_instruction_pubsub import GeneralInstructionsSubscriber, GeneralFeedbackPublisher
from pubsub.odometry_pubsub import OdometryPublisher
from pubsub.com_dynamixel_pubsub import ComDynamixelPublisher

from pubsub.tirette_pubsub import TiretteSubscriber


PORT_NAME = {ComType.ACTION: '/dev/STM32Action', ComType.MOTOR: '/dev/STM32Moteur'}
VALIDE_LINK = PORT_NAME.fromkeys(PORT_NAME.keys(), False)
GENERAL_INSTRUCTION_VALIDATION = {}
BAUDRATE = 115200
TIMEOUT = 10
MAXIMUM_DELTA = 100
MAXIMUM_DELTA_O = 20

program_tirette = [-1, 0, 1]  
# -1: zone non sélectionnée
# 0: Zone selectionné, en attante du début du match
# 1: Match démarré

class Communication(Node):

    def __init__(self):
        super().__init__('communication_node')
        self.get_logger().info('Communication node has been started.')
        self.serial_ports = {}
        self.initialize_serial_ports()

        self.instruction_motor_subscriber = InstructionMotorSubscriber()
        self.instruction_action_subscriber = InstructionActionSubscriber()
        self.instruction_dynamixel_subscriber = InstructionDynamixelSubscriber()
        self.instruction_sensor_subscriber = InstructionSensorSubscriber()
        self.instruction_general_subscriber = GeneralInstructionsSubscriber()

        self.feedback_motor_publisher = FeedbackMotorPublisher()
        self.feedback_action_publisher = FeedbackActionPublisher()
        self.feedback_dynamixel_publisher = FeedbackDynamixelPublisher()
        self.feedback_sensor_publisher = FeedbackSensorPublisher()
        self.general_feedback_publisher = GeneralFeedbackPublisher()
        self.odometry_publisher = OdometryPublisher()

        self.com_dynamixel_publisher = ComDynamixelPublisher()

        self.tirette_subscriber = TiretteSubscriber()

        self.last_motor_command = ""
        self.last_action_command = ""
        self.last_dynamixel_command = ""
        self.last_sensor_command = ""
        self.last_general_command = ""

        self.dynamixel_commands: list[tuple[int, list[int], list[int]]] = [(-1, [], [])]
        del self.dynamixel_commands[0]

        self.load_dynamixel_commands()

        self.pid_params = self.load_PID_parameters()
        self.get_logger().info(f"Loaded PID parameters: {self.pid_params}")

        self.pid_d_sended = False
        self.pid_d_received = False

        self.pid_o_sended = False
        self.pid_o_received = False

    def send_link_test(self, ser, com_type: ComType) -> None:
        cmd = Command("L")
        self.get_logger().info(f"Sending initialization command : [{cmd.encode()}] to {com_type.name}")
        ser.write((f"[{cmd.encode()}]").encode('utf-8'))
        self.get_logger().info(f"Initialization command sent to {com_type.name}")

    def initialize_serial_ports(self) -> None:
        import serial
        for com_type, port in PORT_NAME.items():
            try:
                ser = serial.Serial(port, BAUDRATE, timeout=TIMEOUT, dsrdtr=False)
                sleep(2) 
                self.serial_ports[com_type] = ser
                self.get_logger().info(f"Connected to {port} for {com_type.name}")
                try:
                    self.send_link_test(ser, com_type)
                except serial.SerialException as e:
                    self.get_logger().error(f"Failed to send initialization command to {com_type.name}: {e}")

            except serial.SerialException as e:
                self.get_logger().error(f"Failed to connect to {port} for {com_type.name}: {e}")

    def publish_data(self, data: str) -> None:
        match comTypeCmdKey[int(data[1:2], 16)]:
            case ComType.MOTOR:
                self.feedback_motor_publisher._publish(data)
            case ComType.DYNAMIXEL:
                self.feedback_dynamixel_publisher._publish(data)
            case ComType.ACTION:
                self.feedback_action_publisher._publish(data)
            case ComType.SENSOR:
                self.feedback_sensor_publisher._publish(data)
            case ComType.ALL:
                self.general_feedback_publisher._publish(data)
            case _:
                self.get_logger().warning(f"Unknown command type received: {ComType.name}")

    def publish_odometry(self, data: str) -> None:
        cmd = Command.decode(data[1:-1])
        coordinates = Point()
        coordinates.x = float(cmd.value[0]) * (-1 if cmd.signed_value[0] else 1)
        coordinates.y = float(cmd.value[1]) * (-1 if cmd.signed_value[1] else 1)
        coordinates.z = float(cmd.value[2]) * (-1 if cmd.signed_value[2] else 1)
        self.odometry_publisher._publish(coordinates)

    def read_serial(self, com_type: ComType) -> None:
        if com_type in self.serial_ports:
            ser = self.serial_ports[com_type]

            try:
                if ser.in_waiting > 0:
                    tampon = ser.read()
                    data = tampon.decode()
                    
                    if (data == "["):
                        while (ser.in_waiting > 0 and not data.endswith("]")):
                            tampon = ser.read()
                            data += tampon.decode()

                    if data and len(data) == 28:
                        data = data.lower()

                        self.get_logger().info(f"Received from {com_type.name}: {len(data)=} |{data=}|") if not is_odometry_data(data) else None

                        if is_link_test(data):
                            self.get_logger().info(f"Link test received from {com_type.name}.")
                            VALIDE_LINK[com_type] = True
                            GENERAL_INSTRUCTION_VALIDATION[com_type] = False
                            self.get_logger().info(f"Links status: {VALIDE_LINK}")
                            return

                        if is_odometry_data(data):
                            self.publish_odometry(data)
                            return

                        if is_pid_d_instruction(data):
                            self.pid_d_received = True

                        if is_pid_o_instruction(data):
                            self.pid_o_received = True

                        if is_general_instruction(data):
                            GENERAL_INSTRUCTION_VALIDATION[com_type] = True
                            self.get_logger().info(f"General validation for : {com_type}")
                            if not all(list(GENERAL_INSTRUCTION_VALIDATION.values())):
                                return

                        self.publish_data(data)
            except Exception as e:
                self.get_logger().error(f"Error reading from {com_type.name}: {e}")
        
    def write_serial(self, com_type: ComType, message: str) -> None:
        if com_type in self.serial_ports:
            ser = self.serial_ports[com_type]
            try:
                ser.write((f"[{message}]").encode('utf-8'))
                self.get_logger().info(f"Sent to {com_type.name}: [{message}]")
            except Exception as e:
                VALIDE_LINK[com_type] = False
                self.send_link_test(ser, com_type)
                self.get_logger().error(f"Error writing to {com_type.name}: {e}")

        elif com_type is ComType.ALL:
            for ct in self.serial_ports.keys():
                self.write_serial(ct, message)

        elif com_type is ComType.DYNAMIXEL:
            ids, pos = self.fetch_dynamixel_commands(Command.decode(message).value[0])
            self.com_dynamixel_publisher._publish(ids, pos)
            self.feedback_dynamixel_publisher._publish(f"[{message[:-1]}{1}]")

        elif com_type is ComType.NONE:
            self.get_logger().warning("No communication type specified for writing.")
        else:
            self.get_logger().warning(f"No serial port configured for {com_type.name}")

    def handle_motor_commands(self) -> None:
        if self.last_motor_command != self.instruction_motor_subscriber.command:
            self.last_motor_command = self.instruction_motor_subscriber.command
            self.write_serial(ComType.MOTOR, self.last_motor_command)

    def handle_action_commands(self) -> None:
        if self.last_action_command != self.instruction_action_subscriber.command:
            self.last_action_command = self.instruction_action_subscriber.command
            self.write_serial(ComType.ACTION, self.last_action_command)

    def handle_sensor_commands(self) -> None:
        if self.last_sensor_command != self.instruction_sensor_subscriber.command:
            self.last_sensor_command = self.instruction_sensor_subscriber.command
            self.write_serial(ComType.SENSOR, self.last_sensor_command)
        
    def handle_dynamixel_commands(self) -> None:
        if self.last_dynamixel_command != self.instruction_dynamixel_subscriber.command:
            self.last_dynamixel_command = self.instruction_dynamixel_subscriber.command
            self.write_serial(ComType.DYNAMIXEL, self.last_dynamixel_command)

    def handle_general_commands(self) -> None:
        if self.last_general_command != self.instruction_general_subscriber.command:
            self.last_general_command = self.instruction_general_subscriber.command
            self.write_serial(ComType.ALL, self.last_general_command)

    def handle_commands(self) -> None:
        self.handle_motor_commands()
        self.handle_action_commands()
        self.handle_sensor_commands()
        self.handle_dynamixel_commands()
        self.handle_general_commands()

    def load_dynamixel_commands(self) -> None:
        file = os.getcwd() + "/src/cmd_txt/cmd_txt/txt/Dynamixel_Command.txt"
        with open(file, 'r') as f:
            lines = f.readlines()
            for line in lines:
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                try:
                    parts = line.split("/")
                    if len(parts) < 3:
                        self.get_logger().warning(f"Malformed line (not enough fields): {line}")
                        continue

                    uid = int(parts[0])
                    ids = list(map(int, parts[1].split(",")))
                    pos = list(map(int, parts[2].split(",")))
                    self.dynamixel_commands.append((uid, ids, pos))
                except Exception as e:
                    self.get_logger().warning(f"Error parsing line: {line} ({e})")
        self.get_logger().info(f"Loaded Dynamixel commands: {self.dynamixel_commands}")
    
    def fetch_dynamixel_commands(self, data: int) -> tuple[list[int], list[int]]:
        for cmd in self.dynamixel_commands:
            if cmd[0] == data:
                return (cmd[1], cmd[2])
        raise ValueError("Dynamixel command not found")

    def load_PID_parameters(self) -> dict[str, tuple[float, float, float]]:
        file = os.getcwd() + "/src/cmd_txt/cmd_txt/txt/PID_Parameters.txt"
        pid_params = {"distance": (0.0, 0.0, 0.0), "angle": (0.0, 0.0, 0.0)}
        try:
            with open(file, 'r') as f:
                lines = f.readlines()
                for line in lines:
                    line = line.strip()
                    if not line or line.startswith("#"):
                        continue
                    parts = line.split(";")
                    if len(parts) != 4:
                        self.get_logger().warning(f"Malformed line (expected 4 fields): {line}")
                        continue
                    param_name = parts[0]
                    try:
                        p = float(parts[1])
                        i = float(parts[2])
                        d = float(parts[3])
                        pid_params[param_name] = (p, i, d)
                    except ValueError as ve:
                        self.get_logger().warning(f"Error parsing PID values in line: {line} ({ve})")
            return pid_params
        except FileNotFoundError:
            self.get_logger().warning(f"PID parameters file not found: {file}")
            return pid_params

    def send_PID_D_parameters(self) -> None:
        distance_params = self.pid_params.get("distance", (0.0, 0.0, 0.0))
        self.write_serial(ComType.MOTOR, Command(f"MAD;{int(distance_params[0])};{int(distance_params[1])};{int(distance_params[2])}").encode())

    def send_PID_O_parameters(self) -> None:
        angle_params = self.pid_params.get("angle", (0.0, 0.0, 0.0))
        self.write_serial(ComType.MOTOR, Command(f"MAO;{int(angle_params[0])};{int(angle_params[1])};{int(angle_params[2])}").encode())

def is_link_test(data: str) -> bool:
    return data.startswith(f"[{Command("L").encode()[0:5]}")

def is_odometry_data(data: str) -> bool:
    return data.startswith(f"[{Command("MO-1").encode()[0:5]}")

def is_general_instruction(data: str) -> bool:
    return data.startswith(f"[{Command("L").encode()[0:1]}")

def is_pid_d_instruction(data: str) -> bool:
    return data.startswith(f"[{Command("MAD;-1;-1;-1").encode()[0:5]}")

def is_pid_o_instruction(data: str) -> bool:
    return data.startswith(f"[{Command("MAO;-1;-1;-1").encode()[0:5]}")

def can_send_PID_D(communication_node: Communication) -> bool:
    return VALIDE_LINK[ComType.MOTOR] and not communication_node.pid_d_sended

def can_send_PID_O(communication_node: Communication) -> bool:
    return VALIDE_LINK[ComType.MOTOR] and not communication_node.pid_o_sended and communication_node.pid_d_received

def idle_spin(communication_node: Communication) -> None:
    rclpy.spin_once(communication_node.instruction_action_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(communication_node.instruction_dynamixel_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(communication_node.instruction_sensor_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(communication_node.instruction_motor_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(communication_node.instruction_general_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(communication_node.tirette_subscriber, timeout_sec=0.00000001)

def main(args=None) -> None:
    rclpy.init(args=args)
    communication_node = Communication()

    while communication_node.tirette_subscriber.tirette in program_tirette:

        if can_send_PID_D(communication_node):
            communication_node.send_PID_D_parameters()
            communication_node.pid_d_sended = True

        if can_send_PID_O(communication_node):
            communication_node.send_PID_O_parameters()
            communication_node.pid_o_sended = True

        communication_node.handle_commands()

        for ser in PORT_NAME.keys():
            communication_node.read_serial(ser)

        idle_spin(communication_node)

    while communication_node.tirette_subscriber.tirette != 99:
        for ser in PORT_NAME.keys():
            communication_node.read_serial(ser)

        idle_spin(communication_node)

    communication_node.get_logger().info("Arrêt de communication_node")
    communication_node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
