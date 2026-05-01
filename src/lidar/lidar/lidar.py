import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Polygon, Point32

import math
import time

from cmd_txt.Command import Command, ComType, comTypeCmdKey

from pubsub.sllidar_pubsub import SllidarSubscriber
from pubsub.tirette_pubsub import TiretteSubscriber
from pubsub.odometry_pubsub import OdometrySubscriber
from pubsub.motor_pubsub import InstructionMotorSubscriber

from pubsub.detected_robot_pubsub import DetectedRobotPublisher
from pubsub.general_instruction_pubsub import GeneralInstructionsPublisher

program_tirette = [-1, 0, 1]  
# -1: zone non sélectionnée
# 0: Zone selectionné, en attante du début du match
# 1: Match démarré

class Robot:

    def __init__(self, x=0, y=0, theta=0):

        self.x = x                      # Default 0mm
        self.y = y                      # Default 0mm
        self.theta = theta              # Default 0mm

        self.last_x = self.x
        self.last_y = self.y
        self.last_theta = self.theta

        self.time = time.time()
        self.last_time = self.time

        self.speed = 0

    def set_coords(self, x, y, theta):

        self.x = x
        self.y = y
        self.theta = theta

    def set_last_coords(self):

        self.last_x = self.x
        self.last_y = self.y
        self.last_theta = self.theta
    
    def set_speed(self):

        self.speed = math.sqrt((self.x - self.last_x)**2 + (self.y - self.last_y)**2) / self.time

    def set_time(self, time=time.time()):
        
        self.time = time

class Table:

    def __init__(self, length=3000, width=2000, detection_border_origin_x=100, detection_border_origin_y=100, detection_border_width=2825, detection_border_length=1825):

        self.length = length                                        # Default 3000mm
        self.width = width                                          # Default 2000mm

        self.detection_border_origin_x = detection_border_origin_x  # Default 100mm
        self.detection_border_origin_y = detection_border_origin_y  # Default 100mm
        
        self.detection_border_width = detection_border_width        # Default 2825mm
        self.detection_border_length = detection_border_length      # Default 1825mm

class Lidar(Node):

    def __init__(self, robot, table, lidar_base_angle=0, threshold_point_grouping=100, threshold_detection_distance=700):
        super().__init__('lidar_node')
        self.get_logger().info("Initialisation de lidar_node")

        self.lidar_subscriber = SllidarSubscriber()
        self.tirette_subscriber = TiretteSubscriber()
        self.odometry_subscriber = OdometrySubscriber()
        self.motor_instruction_subscriber = InstructionMotorSubscriber()

        self.detected_robot_publisher = DetectedRobotPublisher()
        self.general_instruction_publisher = GeneralInstructionsPublisher()

        self.robot = robot
        self.table = table

        self.lidar_base_angle = lidar_base_angle                            # Default 0
        self.threshold_point_grouping = threshold_point_grouping            # Default 100
        self.threshold_detection_distance = threshold_detection_distance    # Default 700

        self.angle_tab = []
        self.distance_tab = []
        self.quality_tab = []

        self.robots_points_detected = []
        self.robots_detected = []

        self.robot_stopped = False
        self.need_stop = False
        self.stop_sended = False
        self.resume_sended = True
        self.inverse_orientation = False

        self.get_logger().info("lidar_node initialisé avec succès")

    def handle_odometry(self):
        self.robot.set_coords(self.odometry_subscriber.odometry.y,
                              self.odometry_subscriber.odometry.x,
                              self.odometry_subscriber.odometry.z)
                                      
        current_time = time.time()
        diff_time = current_time - self.robot.last_time
        if diff_time > 0.5:
            self.robot.speed = math.sqrt((self.robot.last_x - self.robot.x) ** 2 + \
                                        (self.robot.last_y - self.robot.y) ** 2) / (diff_time)
            self.robot.last_time = current_time
            self.robot.set_last_coords()
    
    def handle_sllidar(self):
        self.angle_tab = self.lidar_subscriber.angle_tab
        self.distance_tab = self.lidar_subscriber.distance_tab
        self.quality_tab = self.lidar_subscriber.quality_tab
    
    def is_reverse_instruction(self):
        return "[10706" in self.motor_instruction_subscriber.command

    def handle_orientation(self):
        if self.is_reverse_instruction():
            self.inverse_orientation = True

    def publish_robot_detected(self):
        polygon: Polygon = Polygon()
        for (x, y, theta) in self.robots_points_detected:
            point32 = Point32()
            point32.x = x
            point32.y = y
            point32.z = theta
            polygon.points.append(point32)
        self.detected_robot_publisher._publish(polygon)
    
    def handle_all(self):
        self.handle_odometry()
        self.handle_sllidar()
        self.handle_orientation()

    def detect_robots(self):
        every_points_detected = []
        points_detected = []
        for i in range(len(self.distance_tab)):
            if (self.distance_tab[i] > 0) and (self.quality_tab[i] == 15):
                angle = self.angle_tab[i]
                distance = self.distance_tab[i]
                robot_angle = (self.robot.theta + self.lidar_base_angle + 90) % 360
                # Calculate the position of the detected point
                x = map_range(self.robot.x, 0, self.table.width, self.table.detection_border_origin_x, self.table.detection_border_width) + distance * math.cos(math.radians(angle + robot_angle - self.lidar_base_angle))
                y = map_range(self.robot.y, 0, self.table.length, self.table.detection_border_origin_y, self.table.detection_border_length) + distance * math.sin(math.radians(angle + robot_angle - self.lidar_base_angle))

                self.angle_direction = 180 if self.inverse_orientation else 0
                # self.get_logger().info(f"robot_angle: {robot_angle}, angle: {angle}, angle_direction: {self.angle_direction}")

                # Check if the point lies within the table boundaries
                if (self.table.detection_border_origin_x <= x <= self.table.detection_border_width) and (self.table.detection_border_origin_y <= y <= self.table.detection_border_length):
                    every_points_detected.append((x, y, angle))

                    new_angle = (angle + robot_angle) % 360
                    difference_angle = (new_angle - robot_angle + self.angle_direction)

                    if -60 <= difference_angle <= 60:
                        # self.get_logger().info(f"Point détecté à x: {x:.2f}, y: {y:.2f}, angle: {angle:.2f}, robot_angle: {robot_angle:.2f}, difference_angle: {difference_angle:.2f}")
                        points_detected.append((x, y, angle))

        # Group points to be a robot_detected
        self.robots_points_detected = self.group_points(every_points_detected)
        self.robots_detected = points_detected
    
    def group_points(self, points):
        # Initialize a dictionary to store groups of near points
        groups = {}
        robots_detected = []

        # Step 1: Determine the proximity of points and group them
        for i, point_i in enumerate(points):
            if all(self.calculate_distance(point_i, point_j) >= self.threshold_point_grouping for group_points in groups.values() for point_j in group_points):
                # If the point is not near any existing group, create a new group
                groups[i] = [point_i]
            else:
                for group_points in groups.values():
                    if any(self.calculate_distance(point_i, point_j) < self.threshold_point_grouping for point_j in group_points):
                        group_points.append(point_i)
                        break

        # Step 2: Calculate the average position for each group
        for group_points in groups.values():
            group_size = len(group_points)
            avg_x = sum(p[0] for p in group_points) / group_size
            avg_y = sum(p[1] for p in group_points) / group_size
            avg_theta = sum(p[2] for p in group_points) / group_size
            robots_detected.append((avg_x, avg_y, avg_theta))

        return robots_detected

    def send_stop(self):
        self.need_stop = False
        for (x, y, theta) in self.robots_detected:
            distance_my_robot_to_robots = math.sqrt((map_range(self.robot.x, 0, self.table.width, self.table.detection_border_origin_x, self.table.detection_border_width) - x) ** 2 + (map_range(self.robot.y, 0, self.table.length, self.table.detection_border_origin_y, self.table.detection_border_length) - y) ** 2)
            # self.get_logger().info(f"Distance entre le robot et le robot détecté: {distance_my_robot_to_robots:.2f} mm {self.robot.speed:.2f} mm/s")
            if distance_my_robot_to_robots < self.threshold_detection_distance + (self.robot.speed / 4): # default ratio_speed = 4 
                # ²,self.get_logger().info(f"Robot détecté à une distance de {distance_my_robot_to_robots:.2f} mm, en dessous du seuil de {self.threshold_detection_distance} mm, envoi de la commande d'arrêt")
                self.need_stop = True
                if not self.stop_sended:
                    self.general_instruction_publisher._publish(f"{self.get_stop_cmd()}")
                    self.stop_sended = True
                    self.resume_sended = False

        if not self.need_stop and not self.resume_sended:
            self.general_instruction_publisher._publish(f"{self.get_resume_cmd()}")
            self.stop_sended = False
            self.resume_sended = True

    def calculate_distance(self, point1, point2):
        return math.sqrt((point1[0] - point2[0]) ** 2 + (point1[1] - point2[1]) ** 2)

    def get_stop_cmd(self):
        return Command("A1").encode()

    def get_resume_cmd(self):
        return Command("A0").encode()

def map_range(x, in_min, in_max, out_min, out_max):
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min

def idle_spin(lidar_node: Lidar):
    rclpy.spin_once(lidar_node.tirette_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(lidar_node.lidar_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(lidar_node.odometry_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(lidar_node.motor_instruction_subscriber, timeout_sec=0.00000001)

def main(args=None):
    rclpy.init(args=args)

    robot = Robot()
    table = Table()

    lidar_node = Lidar(robot, table, threshold_detection_distance=500)

    lidar_node.robot.set_time()
    # while lidar_node.tirette_subscriber.tirette in program_tirette:
    while True:
        idle_spin(lidar_node)

        lidar_node.handle_all()
        lidar_node.detect_robots()

        lidar_node.publish_robot_detected()
        lidar_node.send_stop()

    lidar_node.get_logger().info("Arrêt de lidar_node")
    lidar_node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()