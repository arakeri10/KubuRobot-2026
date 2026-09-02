import rclpy

# Compat logger rclpy <-> modules compilés (.so) : voir config/cdr_logging.py
try:
    from cdr_logging import patch_rclpy_logging
    patch_rclpy_logging()
except Exception:
    pass
from rclpy.node import Node
from cmd_txt.Command import Command, ComType, comTypeCmdKey
from cmd_txt.constants import PROGRAM_TIRETTE, TXT_DIR
import os
import serial
from time import sleep

from std_msgs.msg import String, Int8
from geometry_msgs.msg import Point
from dynamixel_sdk_custom_interfaces.msg import SetPosition


# Chemins des ports série STM32, surchargeables par variable d'environnement.
# Défaut = matériel réel. Le simulateur `match_sim` fournit des pty et pointe
# ces variables dessus (aucun impact en production où les variables sont absentes).
PORT_NAME = {
    ComType.ACTION: os.environ.get('STM32_ACTION_PORT', '/dev/STM32Action'),
    ComType.MOTOR: os.environ.get('STM32_MOTEUR_PORT', '/dev/STM32Moteur'),
}

BAUDRATE = 115200
TIMEOUT = 1

# Taille d'une trame complète "[" + 26 hex + "]"
FRAME_LEN = 28


class Communication(Node):

    def __init__(self):
        super().__init__('communication_node')
        self.get_logger().info('Communication node has been started.')
        self._VALIDE_LINK = PORT_NAME.fromkeys(PORT_NAME.keys(), False)
        self._RETRY_INTERVAL = 5.0  # seconds
        self._RECONNECTING = PORT_NAME.fromkeys(PORT_NAME.keys(), None)
        self.serial_ports = {}
        self._rx_buffers: dict[ComType, bytearray] = {ct: bytearray() for ct in PORT_NAME}
        self._GENERAL_INSTRUCTION_VALIDATION = {}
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

        self.dynamixel_commands: list[tuple[int, list[int], list[int]]] = []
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

        # 100 Hz : lecture série réactive sans saturer le CPU (l'ancienne
        # boucle tournait à 1 kHz pour aucun gain réel de latence).
        self.loop_time = 0.01  # seconds

        self.get_logger().info("Communication node initialized and ready to receive commands")

        self.loop_timer = self.create_timer(self.loop_time, self.main_loop)

    def send_link_test(self, ser, com_type: ComType) -> None:
        cmd = Command("L")
        self.get_logger().info(f"Sending initialization command : [{cmd.encode()}] to {com_type.name}")
        ser.write((f"[{cmd.encode()}]").encode('utf-8'))
        self.get_logger().info(f"Initialization command sent to {com_type.name}")

    def initialize_serial_port(self, com_type: ComType) -> None:
        try:
            ser = serial.Serial(PORT_NAME[com_type], BAUDRATE, timeout=TIMEOUT, dsrdtr=False)
            sleep(2)
            self.serial_ports[com_type] = ser
            self.get_logger().info(f"Connected to {PORT_NAME[com_type]} for {com_type.name}")
            try:
                self.send_link_test(ser, com_type)
            except serial.SerialException as e:
                self.get_logger().error(f"Failed to send initialization command to {com_type.name}: {e}")
            
            if self._RECONNECTING[com_type]:
                self._RECONNECTING[com_type].cancel()
                self._RECONNECTING[com_type] = None
                self.get_logger().info(f"Reconnection successful for {com_type.name}, stopped retry timer.")

        except serial.SerialException as e:
            self.get_logger().error(f"Failed to connect to {PORT_NAME[com_type]} for {com_type.name}: {e}")
            # Un seul timer de retry par port : chaque échec passait ici et créait
            # un timer DE PLUS (jamais annulé) -> population doublée tous les 5 s
            # tant que le port restait absent (STM32 débranché = Pi saturé).
            if self._RECONNECTING[com_type] is None:
                self._RECONNECTING[com_type] = self.create_timer(self._RETRY_INTERVAL, lambda: self.initialize_serial_port(com_type))  # retry every 5 seconds

    def initialize_serial_ports(self) -> None:
        for com_type, port in PORT_NAME.items():
            self.initialize_serial_port(com_type)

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
                self.get_logger().warning(f"Unknown command type received in feedback: {data}")

    def publish_odometry(self, data: str) -> None:
        cmd = Command.decode(data[1:-1])
        coordinates = Point()
        coordinates.x = float(cmd.value[0]) * (-1 if cmd.signed_value[0] else 1)
        coordinates.y = float(cmd.value[1]) * (-1 if cmd.signed_value[1] else 1)
        coordinates.z = float(cmd.value[2]) * (-1 if cmd.signed_value[2] else 1)
        self.odometry_publisher.publish(coordinates)

    def read_serial(self, com_type: ComType) -> None:
        if com_type not in self.serial_ports:
            return
        ser = self.serial_ports[com_type]
        try:
            waiting = ser.in_waiting
            if waiting:
                self._rx_buffers[com_type] += ser.read(waiting)
            self._extract_frames(com_type)
        except Exception as e:
            self.get_logger().error(f"Error reading from {com_type.name}: {e}")
            self._VALIDE_LINK[com_type] = False
            try:
                ser.close()
            except Exception as close_e:
                self.get_logger().error(f"Error closing serial port for {com_type.name}: {close_e}")
            del self.serial_ports[com_type]
            self.get_logger().info(f"Attempting to reconnect to {com_type.name}")
            self.initialize_serial_port(com_type)

    def _extract_frames(self, com_type: ComType) -> None:
        """Extrait toutes les trames complètes '[....]' du buffer du port.

        Une trame partielle reste dans le buffer jusqu'à réception du reste
        au tick suivant (plus aucune trame perdue, contrairement à l'ancienne
        lecture octet par octet à 1 kHz)."""
        buf = self._rx_buffers[com_type]
        while True:
            start = buf.find(b'[')
            if start == -1:
                buf.clear()  # aucun début de trame : on jette le bruit
                return
            end = buf.find(b']', start)
            if end == -1:
                del buf[:start]  # trame incomplète : on garde à partir du '['
                return
            frame = bytes(buf[start:end + 1]).decode(errors='ignore')
            del buf[:end + 1]
            self._process_frame(com_type, frame)

    def _process_frame(self, com_type: ComType, data: str) -> None:
        if not data or len(data) != FRAME_LEN:
            return
        data = data.lower()

        if not is_odometry_data(data):
            self.get_logger().info(f"Received from {com_type.name}: {len(data)=} |{data=}|")

        if is_link_test(data):
            self.get_logger().info(f"Link test received from {com_type.name}.")
            self._VALIDE_LINK[com_type] = True
            self._GENERAL_INSTRUCTION_VALIDATION[com_type] = False
            self.get_logger().info(f"Links status: {self._VALIDE_LINK}")
            return

        if is_odometry_data(data):
            self.publish_odometry(data)
            return

        if is_pid_d_instruction(data):
            self.pid_d_received = True

        if is_pid_o_instruction(data):
            self.pid_o_received = True

        if is_general_instruction(data):
            self._GENERAL_INSTRUCTION_VALIDATION[com_type] = True
            self.get_logger().info(f"General validation for : {com_type}")
            # On n'attend que les ports ENCORE connectés : une entrée périmée
            # d'un port débranché bloquait sinon le feedback pour tout le match.
            if not all(self._GENERAL_INSTRUCTION_VALIDATION.get(ct, False)
                       for ct in self.serial_ports):
                return

        if is_tirette_signal(data):
            msg = Int8()
            msg.data = 1
            self.tirette_publisher.publish(msg)
            self.get_logger().info("tirette partie")

        self.publish_data(data)

    def write_serial(self, com_type: ComType, message: str) -> None:
        if com_type in self.serial_ports:
            ser = self.serial_ports[com_type]
            try:
                ser.write((f"[{message}]").encode('utf-8'))
                self.get_logger().info(f"Sent to {com_type.name}: [{message}]")
                # L'acquittement provient de la trame renvoyée par le STM32
                # (isDone=1), lue par read_serial -> _process_frame -> publish_data.
            except Exception as e:
                self._VALIDE_LINK[com_type] = False
                self.send_link_test(ser, com_type)
                self.get_logger().error(f"Error writing to {com_type.name}: {e}")

        elif com_type is ComType.ALL:
            # Réarme l'attente d'ack de chaque port connecté. Sans ce reset,
            # seul le 1er envoi général après le link-test attendait vraiment
            # les 2 STM32 ; ensuite le premier ack suffisait et le feedback
            # général était publié en double.
            for ct in self.serial_ports.keys():
                self._GENERAL_INSTRUCTION_VALIDATION[ct] = False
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
            # Pas de re-send moteur après une reprise lidar (A0) : le firmware
            # conserve la cible du déplacement et reprend l'asservissement seul
            # sur LIDAR_RESUME (wheel_state=NON_STOPPED, cf. user_main.cpp).
            # L'ancien test startswith("[50e0f") ne matchait d'ailleurs jamais :
            # les messages du topic n'ont pas de crochets.

    def handle_tirette(self, tirette: Int8) -> None:
        self.get_logger().debug(f"Handling tirette signal: {tirette.data}")
        self.tirette = tirette.data
        if tirette.data == 2:
            # Signal de fin/arrêt général : on coupe proprement ce nœud.
            self.get_logger().info("tirette=2 : arrêt propre de communication")
            rclpy.shutdown()

    def handle_timer(self, timer: Int8) -> None:
        self.get_logger().debug(f"Handling timer signal: {timer.data}")
        self.time = timer.data

    def load_dynamixel_commands(self) -> None:
        file = os.path.join(TXT_DIR, "Dynamixel_Command.txt")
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
        file = os.path.join(TXT_DIR, "PID_Parameters.txt")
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
        return self._VALIDE_LINK[ComType.MOTOR] and not self.pid_d_sended

    def can_send_PID_O(self) -> bool:
        return self._VALIDE_LINK[ComType.MOTOR] and not self.pid_o_sended and self.pid_d_received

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
        if self.tirette not in PROGRAM_TIRETTE:
            self.loop_timer.cancel()
            return

        if self.time == -1:
            self.idle_loop()

        for com_type in PORT_NAME.keys():
            self.read_serial(com_type)


def is_link_test(data: str) -> bool:
    return data.startswith(f"[{Command('L').encode()[0:5]}")


def is_odometry_data(data: str) -> bool:
    return data.startswith(f"[{Command('MO-1').encode()[0:5]}")


def is_general_instruction(data: str) -> bool:
    return data.startswith(f"[{Command('L').encode()[0:1]}")


def is_pid_d_instruction(data: str) -> bool:
    return data.startswith(f"[{Command('MAD;-1;-1;-1').encode()[0:5]}")


def is_pid_o_instruction(data: str) -> bool:
    return data.startswith(f"[{Command('MAO;-1;-1;-1').encode()[0:5]}")


def is_tirette_signal(data: str) -> bool:
    return data.startswith(f"[{Command('T').encode()[0:5]}")


def main(args=None) -> None:
    rclpy.init(args=args)
    communication_node = Communication()
    try:
        rclpy.spin(communication_node)
    except KeyboardInterrupt:
        pass
    finally:
        communication_node.get_logger().info("Arrêt de communication_node")
        communication_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
