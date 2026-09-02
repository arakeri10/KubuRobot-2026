import rclpy

# Compat logger rclpy <-> modules compilés (.so) : voir config/cdr_logging.py
try:
    from cdr_logging import patch_rclpy_logging
    patch_rclpy_logging()
except Exception:
    pass
from rclpy.node import Node

import math
import time

from cmd_txt.Command import Command
from cmd_txt.constants import PROGRAM_TIRETTE

from std_msgs.msg import String, Int8
from geometry_msgs.msg import Point, Polygon, Point32
from sensor_msgs.msg import LaserScan


class Robot:

    def __init__(self, x=0, y=0, theta=0):

        self.x = x                      # Default 0mm
        self.y = y                      # Default 0mm
        self.theta = theta              # Default 0°

        self.last_x = self.x
        self.last_y = self.y
        self.last_theta = self.theta

        self.last_time = time.time()
        self.speed = 0

    def set_coords(self, x, y, theta):

        self.x = x
        self.y = y
        self.theta = theta

    def set_last_coords(self):

        self.last_x = self.x
        self.last_y = self.y
        self.last_theta = self.theta


class Table:

    def __init__(self, length=3000, width=2000, detection_border_origin_x=200, detection_border_origin_y=200, detection_border_width=2600, detection_border_length=1600):

        self.length = length                                        # Default 3000mm
        self.width = width                                          # Default 2000mm

        self.detection_border_origin_x = detection_border_origin_x  # Default 100mm
        self.detection_border_origin_y = detection_border_origin_y  # Default 100mm

        self.detection_border_width = detection_border_width        # Default 2825mm
        self.detection_border_length = detection_border_length      # Default 1825mm


class Lidar(Node):

    def __init__(self, robot, table, lidar_base_angle=0, threshold_point_grouping=100, threshold_detection_distance=700, fov_deg=60):
        super().__init__('lidar_node')
        self.get_logger().info("Initialisation de lidar_node")

        self.lidar_subscriber = self.create_subscription(LaserScan, 'scan', self.handle_sllidar, 10)
        self.tirette_subscriber = self.create_subscription(Int8, 'tirette', self.handle_tirette, 10)
        self.odometry_subscriber = self.create_subscription(Point, 'odometry', self.handle_odometry, 10)
        self.motor_instruction_subscriber = self.create_subscription(String, 'instruction_motor', self.handle_motor_instruction, 10)
        self.config_subscriber = self.create_subscription(String, 'lidar_config', self.handle_config, 10)

        self.detected_robot_publisher = self.create_publisher(Polygon, 'detected_robot', 10)
        self.general_instruction_publisher = self.create_publisher(String, 'instruction_general', 10)
        self.motor_instruction_publisher = self.create_publisher(String, 'instruction_motor', 10)

        self.robot = robot
        self.table = table

        self.lidar_base_angle = lidar_base_angle                            # Default 0
        self.threshold_point_grouping = threshold_point_grouping            # Default 100
        self.threshold_detection_distance = threshold_detection_distance    # Default 700
        self.fov_deg = fov_deg                                              # demi-cône de détection avant (deg)

        self.angle_tab = []
        self.distance_tab = []
        self.quality_tab = []

        self.robots_points_detected = []
        self.robots_detected = []

        self.tirette = 0
        self.motor_instruction = ""
        self.angle_direction = 0

        self.need_stop = False
        self.stop_sended = False
        self.resume_sended = True
        self.inverse_orientation = False

        # La détection est désormais déclenchée par l'arrivée d'un scan
        # (≈ 10-15 Hz) plutôt que par une boucle à 1 kHz : même réactivité,
        # charge CPU divisée par ~100 sur le Raspberry Pi 5.
        self.get_logger().info("lidar_node initialisé avec succès")

    def handle_odometry(self, odometry):
        self.robot.set_coords(odometry.x,
                              odometry.y,
                              odometry.z)

        current_time = time.time()
        diff_time = current_time - self.robot.last_time
        if diff_time > 0.5:
            self.robot.speed = math.sqrt((self.robot.last_x - self.robot.x) ** 2 +
                                         (self.robot.last_y - self.robot.y) ** 2) / diff_time
            self.robot.last_time = current_time
            self.robot.set_last_coords()
        self.get_logger().debug(f"Odometry reçue: x={self.robot.x:.2f} mm, y={self.robot.y:.2f} mm, theta={self.robot.theta:.2f}°, speed={self.robot.speed:.2f} mm/s")

    def handle_sllidar(self, data):
        self.get_logger().debug("Nouveau message LaserScan reçu")
        angle_tab = []
        distance_tab = []
        quality_tab = []

        n = len(data.ranges)
        for i, ranges in enumerate(data.ranges):
            if math.isfinite(ranges):
                angle_tab.append(map_range(i, 0, (n - 1), 0, 359))
                distance_tab.append(round(ranges * 1000))
                quality_tab.append(data.intensities[i])

        self.angle_tab = angle_tab
        self.distance_tab = distance_tab
        self.quality_tab = quality_tab

        # Pipeline de détection exécuté une fois par scan (événementiel).
        if self.tirette in PROGRAM_TIRETTE:
            self.detect_robots()
            self.publish_robot_detected()
            self.send_stop()

    def handle_tirette(self, tirette):
        self.tirette = tirette.data
        if tirette.data == 2:
            # Signal de fin/arrêt général : on coupe proprement ce nœud.
            self.get_logger().info("tirette=2 : arrêt propre de lidar_node")
            rclpy.shutdown()

    def handle_motor_instruction(self, instruction):
        self.motor_instruction = instruction.data
        if self.is_backword_instruction():
            self.inverse_orientation = True
        elif self.is_forward_instruction():
            self.inverse_orientation = False

    def handle_config(self, msg):
        # Réglage à chaud depuis l'IHM (Options Lidar) : "dist_mm;fov_deg".
        try:
            dist, fov = msg.data.split(";")
            self.threshold_detection_distance = int(float(dist))
            self.fov_deg = int(float(fov))
            self.get_logger().info(
                f"Config lidar mise à jour: seuil={self.threshold_detection_distance}mm, fov=±{self.fov_deg}°")
        except (ValueError, IndexError):
            self.get_logger().warning(f"lidar_config invalide: '{msg.data}' (attendu: dist_mm;fov_deg)")

    def is_backword_instruction(self):
        return Command("MD1").encode() in self.motor_instruction

    def is_forward_instruction(self):
        return Command("MD0").encode() in self.motor_instruction

    def publish_robot_detected(self):
        polygon: Polygon = Polygon()
        for (x, y, theta) in self.robots_points_detected:
            point = Point32()
            point.x = float(x)
            point.y = float(y)
            point.z = float(theta)
            polygon.points.append(point)
        self.detected_robot_publisher.publish(polygon)

    def detect_robots(self):
        every_points_detected = []
        points_detected = []
        for i in range(len(self.distance_tab)):
            if (self.distance_tab[i] > 0) and (self.quality_tab[i] == 15):
                angle = self.angle_tab[i]
                distance = self.distance_tab[i]
                # Cap du point dans le REPÈRE ROBOT : angle du scan + offset de montage.
                # lidar_base_angle = direction du 0 du lidar par rapport à l'avant du
                # robot (convention firmware : +90 = gauche). L'ancienne formule
                # additionnait puis retranchait l'offset (angle + θ + base - base) :
                # il s'annulait, le paramètre était sans effet et la détection
                # supposait toujours un lidar aligné sur l'avant.
                bearing = angle + self.lidar_base_angle
                # Position en mm dans le repère table (0..2000, 0..3000) :
                # cap monde = bearing + θ ; Y inversé (firmware posY -= dY).
                x = self.robot.x + distance * math.cos(math.radians(bearing + self.robot.theta))
                y = self.robot.y - distance * math.sin(math.radians(bearing + self.robot.theta))

                self.angle_direction = 180 if self.inverse_orientation else 0

                # Zone de détection = table rognée d'une marge (origin) sur chaque bord,
                # pour ignorer les objets trop proches des bordures (murs, spectateurs).
                if (self.table.detection_border_origin_x <= x <= self.table.width - self.table.detection_border_origin_x) and \
                   (self.table.detection_border_origin_y <= y <= self.table.length - self.table.detection_border_origin_y):
                    every_points_detected.append((x, y, angle))

                    difference_angle = fov_offset(bearing, self.angle_direction)

                    if -self.fov_deg <= difference_angle <= self.fov_deg:
                        self.get_logger().debug(f"Point détecté à x: {x:.2f}, y: {y:.2f}, angle: {angle:.2f}, bearing: {bearing:.2f}, difference_angle: {difference_angle:.2f}")
                        points_detected.append((x, y, angle))

        # Group points to be a robot_detected
        self.robots_points_detected = self.group_points(every_points_detected)
        self.robots_detected = points_detected

    def group_points(self, points):
        # Groupes de points proches. Une seule passe (l'ancienne version testait chaque
        # paire jusqu'à 2 fois : all() puis any()), et comparaison des distances AU CARRÉ
        # (pas de sqrt dans la boucle O(n²)) — sémantique identique : un point rejoint le
        # premier groupe contenant un point plus proche que le seuil, sinon nouveau groupe.
        groups = []
        robots_detected = []
        threshold_sq = self.threshold_point_grouping ** 2

        # Step 1: Determine the proximity of points and group them
        for point_i in points:
            for group_points in groups:
                if any((point_i[0] - p[0]) ** 2 + (point_i[1] - p[1]) ** 2 < threshold_sq
                       for p in group_points):
                    group_points.append(point_i)
                    break
            else:
                groups.append([point_i])

        # Step 2: Calculate the average position for each group
        for group_points in groups:
            group_size = len(group_points)
            avg_x = sum(p[0] for p in group_points) / group_size
            avg_y = sum(p[1] for p in group_points) / group_size
            avg_theta = sum(p[2] for p in group_points) / group_size
            robots_detected.append((avg_x, avg_y, avg_theta))

        return robots_detected

    def send_stop(self):
        if self.tirette == 1:

            self.need_stop = False
            for (x, y, theta) in self.robots_detected:
                distance_my_robot_to_robots = math.sqrt((self.robot.x - x) ** 2 + (self.robot.y - y) ** 2)
                if distance_my_robot_to_robots < self.threshold_detection_distance + (self.robot.speed / 4):  # default ratio_speed = 4
                    self.get_logger().debug(f"Robot détecté à {x=} {y=} une distance de {distance_my_robot_to_robots:.2f} mm, en dessous du seuil de {self.threshold_detection_distance} mm et de {self.threshold_detection_distance + (self.robot.speed / 4)}, envoi de la commande d'arrêt")
                    self.need_stop = True
                    if not self.stop_sended:
                        self.get_logger().info("Envoi de la commande d'arrêt")
                        command = String()
                        command.data = self.get_stop_cmd()
                        self.general_instruction_publisher.publish(command)
                        self.stop_sended = True
                        self.resume_sended = False

            if (not self.need_stop) and (not self.resume_sended):
                self.get_logger().info("Envoi de la commande de reprise")
                command = String()
                command.data = self.get_resume_cmd()
                self.general_instruction_publisher.publish(command)
                self.stop_sended = False
                self.resume_sended = True

    def calculate_distance(self, point1, point2):
        return math.sqrt((point1[0] - point2[0]) ** 2 + (point1[1] - point2[1]) ** 2)

    def get_stop_cmd(self):
        return Command("A1").encode()

    def get_resume_cmd(self):
        return Command("A0").encode()


def fov_offset(bearing, angle_direction):
    """Écart angulaire NORMALISÉ dans [-180, 180] entre un cap dans le repère
    robot (0 = avant, +90 = gauche ; pour un point du scan : angle lidar +
    lidar_base_angle) et la direction surveillée (0 = avant, 180 = arrière).

    La normalisation est indispensable : sans elle, un point à 350° (10° à droite
    de l'avant) donnait un écart de 350 quand le cap du robot ne provoquait pas de
    wrap-around du modulo, et sortait du cône ±fov -> angle mort dépendant du cap."""
    return ((bearing + angle_direction + 180.0) % 360.0) - 180.0


def map_range(x, in_min, in_max, out_min, out_max):
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min


def main(args=None):
    rclpy.init(args=args)

    robot = Robot()
    table = Table()

    try:
        from cdr_config import CONFIG
        _threshold = CONFIG["lidar"]["threshold_detection_mm"]
        _fov = CONFIG["lidar"]["fov_deg"]
    except Exception:
        _threshold = 400   # config/ hors du PYTHONPATH -> valeurs par défaut
        _fov = 60
    lidar_node = Lidar(robot, table, threshold_detection_distance=_threshold, fov_deg=_fov)

    try:
        rclpy.spin(lidar_node)
    except KeyboardInterrupt:
        pass
    finally:
        lidar_node.get_logger().info("Arrêt de lidar_node")
        lidar_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
