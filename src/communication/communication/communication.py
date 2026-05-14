import rclpy
from rclpy.node import Node
from cmd_txt.Command import Command, ComType, Type, SubType, comTypeCmdKey
import os
from time import sleep

from std_msgs.msg import String, Int8
from geometry_msgs.msg import Point, Polygon
from dynamixel_sdk_custom_interfaces.msg import SetPosition


PORT_NAME = {ComType.ACTION: '/dev/STM32Action', ComType.MOTOR: '/dev/STM32Moteur'}
VALIDE_LINK = PORT_NAME.fromkeys(PORT_NAME.keys(), False)
GENERAL_INSTRUCTION_VALIDATION = {}
BAUDRATE = 115200
TIMEOUT = 1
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

        self.instruction_motor_subscriber = self.create_subscription(String, 'instruction_motor', self.handle_motor_commands, 10)
        self.instruction_action_subscriber = self.create_subscription(String, 'instruction_action', self.handle_action_commands, 10)
        self.instruction_dynamixel_subscriber = self.create_subscription(String, 'instruction_dynamixel', self.handle_dynamixel_commands, 10)
        self.instruction_sensor_subscriber = self.create_subscription(String, 'instruction_sensor', self.handle_sensor_commands, 10)
        self.instruction_general_subscriber = self.create_subscription(String, 'instruction_general', self.handle_general_commands, 10)

        self.feedback_motor_publisher = self.create_publisher(String, 'motor_feedback', 10)
        self.feedback_action_publisher = self.create_publisher(String, 'action_feedback', 10)
        self.feedback_dynamixel_publisher = self.create_publisher(String, 'dynamixel_feedback', 10)
        self.feedback_sensor_publisher = self.create_publisher(String, 'sensor_feedback', 10)
        self.general_feedback_publisher = self.create_publisher(String, 'general_feedback', 10)
        self.odometry_publisher = self.create_publisher(Point, 'odometry', 10)

        self.com_dynamixel_publisher = self.create_publisher(SetPosition, 'set_position', 10)

        self.tirette_subscriber = self.create_subscription(Int8, 'tirette', self.handle_tirette, 10)
        self.timer_subscriber = self.create_subscription(Int8, 'timer', self.handle_timer, 10)

        self.tirette_publisher = self.create_publisher(Int8, 'tirette', 10)

        self.last_motor_command = None
        self.last_action_command = None
        self.last_dynamixel_command = None
        self.last_sensor_command = None
        self.last_general_command = None

        self.dynamixel_commands: list[tuple[int, list[int], list[int]]] = [(-1, [], [])]
        del self.dynamixel_commands[0]

        self.load_dynamixel_commands()

        self.init_dynamixel()

        self.pid_params = self.load_PID_parameters()
        self.get_logger().info(f"Loaded PID parameters: {self.pid_params}")

        self.pid_d_sended = False
        self.pid_d_received = False

        self.pid_o_sended = False
        self.pid_o_received = False

        self.time = -1
        self.tirette = -1

        self.loop_time = 0.0001  # seconds

        self.send_test_once = False

        self.get_logger().info("Communication node initialized and ready to receive commands")

        self.loop_timer = self.create_timer(self.loop_time, self.main_loop)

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
        command = String()
        command.data = data
        match comTypeCmdKey[int(data[1:2], 16)]:
            case ComType.MOTOR:
                self.feedback_motor_publisher.publish(command)
            case ComType.DYNAMIXEL:
                self.feedback_dynamixel_publisher.publish(command)
            case ComType.ACTION:
                self.feedback_action_publisher.publish(command)
            case ComType.SENSOR:
                self.feedback_sensor_publisher.publish(command)
            case ComType.ALL:
                self.general_feedback_publisher.publish(command)
            case _:
                self.get_logger().warning(f"Unknown command type received: {ComType.name}")

    def publish_odometry(self, data: str) -> None:
        cmd = Command.decode(data[1:-1])
        coordinates = Point()
        coordinates.x = float(cmd.value[0]) * (-1 if cmd.signed_value[0] else 1)
        coordinates.y = float(cmd.value[1]) * (-1 if cmd.signed_value[1] else 1)
        coordinates.z = float(cmd.value[2]) * (-1 if cmd.signed_value[2] else 1)
        self.odometry_publisher.publish(coordinates)
        #self.get_logger().info(f"Published odometry: x={coordinates.x} y={coordinates.y} z={coordinates.z}")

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

                        if is_tirette_signal(data):
                            msg = Int8()
                            msg.data = 1
                            self.tirette_publisher.publish(msg)
                            self.get_logger().info(f"tirette partie")

                        self.publish_data(data)
            except Exception as e:
                self.get_logger().error(f"Error reading from {com_type.name}: {e}")
        
    def write_serial(self, com_type: ComType, message: str) -> None:
        if com_type in self.serial_ports:
            ser = self.serial_ports[com_type]
            try:
                if com_type is ComType.MOTOR:
                    self.log_motor_position_command(message)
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
            data = SetPosition()
            data.id = ids
            data.position = pos
            self.com_dynamixel_publisher.publish(data)
            msg = String()
            msg.data = f"[{message[:-1]}{1}]"
            self.feedback_dynamixel_publisher.publish(msg)

        elif com_type is ComType.NONE:
            self.get_logger().warning("No communication type specified for writing.")
        else:
            self.get_logger().warning(f"No serial port configured for {com_type.name}")

    def handle_motor_commands(self, command: String) -> None:
        self.get_logger().debug(f"Handling motor command: {command.data}")
        if self.last_motor_command != command.data:
            self.last_motor_command = command.data
            self.write_serial(ComType.MOTOR, self.last_motor_command)

    def handle_action_commands(self, command: String) -> None:
        self.get_logger().debug(f"Handling action command: {command.data}")
        if self.last_action_command != command.data:
            self.last_action_command = command.data
            self.write_serial(ComType.ACTION, self.last_action_command)

    def handle_sensor_commands(self, command: String) -> None:
        self.get_logger().debug(f"Handling sensor command: {command.data}")
        if self.last_sensor_command != command.data:
            self.last_sensor_command = command.data
            self.write_serial(ComType.SENSOR, self.last_sensor_command)

    def handle_dynamixel_commands(self, command: String) -> None:
        self.get_logger().debug(f"Handling dynamixel command: {command.data}")
        if self.last_dynamixel_command != command.data:
            self.last_dynamixel_command = command.data
            self.write_serial(ComType.DYNAMIXEL, self.last_dynamixel_command)

    def handle_general_commands(self, command: String) -> None:
        self.get_logger().debug(f"Handling general command: {command.data}")
        if self.last_general_command != command.data:
            self.last_general_command = command.data
            self.write_serial(ComType.ALL, self.last_general_command)
            if (command.data.startswith("[50e0f")):
                self.write_serial(ComType.MOTOR, self.last_motor_command)

    def log_motor_position_command(self, message: str) -> None:
        try:
            cmd = Command.decode(message)
        except Exception as e:
            self.get_logger().warning(f" boup Impossible de décoder la commande moteur: {message} ({e})")
            return

        if cmd.type == Type.MOVE and cmd.subtype == SubType.COORDINATE_MOVE:
            x = -cmd.value[0] if cmd.signed_value[0] else cmd.value[0]
            y = -cmd.value[1] if cmd.signed_value[1] else cmd.value[1]
            self.get_logger().info(f"boup Commande moteur position envoyée: x={x} y={y}")
            return

        if cmd.type == Type.MOVE and cmd.subtype == SubType.ORIENTATION_MOVE:
            orientation = -cmd.value[0] if cmd.signed_value[0] else cmd.value[0]
            self.get_logger().info(f"boup Commande moteur orientation envoyée: theta={orientation}")
            return

        if cmd.type == Type.UP_POS:
            x = cmd.value[0]
            y = cmd.value[1]
            orientation = -cmd.value[2] if cmd.signed_value[2] else cmd.value[2]
            self.get_logger().info(
                f"boup Commande moteur update position envoyée: x={x} y={y} theta={orientation}"
            )

    def handle_tirette(self, tirette: Int8) -> None:
        self.get_logger().debug(f"Handling tirette signal: {tirette.data}")
        self.tirette = tirette.data

    def handle_timer(self, timer: Int8) -> None:
        self.get_logger().debug(f"Handling timer signal: {timer.data}")
        self.time = timer.data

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

    def init_dynamixel(self) -> None:
        init_cmd = [0, 5, 9, 13]
        for cmd in [self.fetch_dynamixel_commands(idx) for idx in init_cmd]:
            ids, pos = cmd[0], cmd[1]
            data = SetPosition()
            data.id = ids
            data.position = pos
            self.com_dynamixel_publisher.publish(data)
            sleep(0.1)

    
    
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

    def can_send_PID_D(self) -> bool:
        return VALIDE_LINK[ComType.MOTOR] and not self.pid_d_sended

    def can_send_PID_O(self) -> bool:
        return VALIDE_LINK[ComType.MOTOR] and not self.pid_o_sended and self.pid_d_received

    def send_PID_D_parameters(self) -> None:
        distance_params = self.pid_params.get("distance", (0.0, 0.0, 0.0))
        self.write_serial(ComType.MOTOR, Command(f"MAD;{int(distance_params[0])};{int(distance_params[1])};{int(distance_params[2])}").encode())

    def send_PID_O_parameters(self) -> None:
        angle_params = self.pid_params.get("angle", (0.0, 0.0, 0.0))
        self.write_serial(ComType.MOTOR, Command(f"MAO;{int(angle_params[0])};{int(angle_params[1])};{int(angle_params[2])}").encode())

    def idle_loop(self):
        if self.can_send_PID_D():
            self.send_PID_D_parameters()
            self.pid_d_sended = True

        if self.can_send_PID_O():
            self.send_PID_O_parameters()
            self.pid_o_sended = True

    def main_loop(self):
        if self.tirette not in program_tirette:
            self.loop_timer.cancel()
            return
        
        if self.time == -1:
            self.idle_loop()

        for ser in PORT_NAME.keys():
            self.read_serial(ser)
        
        # if self.time > 0 and self.time % 10 == 0 and not self.send_test_once:
        #     self.write_serial(ComType.ALL, f"{Command("L").encode()}")
        #     self.get_logger().info("Envoi d'un test de lien à tous les microcontrôleurs")
        #     self.send_test_once = True
        # elif self.time % 10 != 0:
        #     self.send_test_once = False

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

def is_tirette_signal(data: str) -> bool:
    return data.startswith(f"[{Command("T").encode()[0:5]}")

def main(args=None) -> None:
    rclpy.init(args=args)
    communication_node = Communication()

    rclpy.spin(communication_node)

    communication_node.get_logger().info("Arrêt de communication_node")
    communication_node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
