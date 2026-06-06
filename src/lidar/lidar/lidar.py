import rclpy
from rclpy.node import Node

import math
import time

from cmd_txt.Command import Command, ComType, comTypeCmdKey

from std_msgs.msg import String, Int8
from geometry_msgs.msg import Point, Polygon, Point32
from sensor_msgs.msg import LaserScan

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

    def set_time(self, t=None):
        self.time = time.time() if t is None else t

class Table:

    def __init__(self, length=3000, width=2000, detection_border_origin_x=200, detection_border_origin_y=200, detection_border_width=2600, detection_border_length=1600):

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

        self.lidar_subscriber = self.create_subscription(LaserScan, 'scan', self.handle_sllidar, 10)
        self.tirette_subscriber = self.create_subscription(Int8, 'tirette', self.handle_tirette, 10)
        self.odometry_subscriber = self.create_subscription(Point, 'odometry', self.handle_odometry, 10)
        self.motor_instruction_subscriber = self.create_subscription(String, 'instruction_motor', self.handle_motor_instruction, 10)

        self.detected_robot_publisher = self.create_publisher(Polygon, 'detected_robot', 10)
        self.general_instruction_publisher = self.create_publisher(String, 'instruction_general', 10)
        self.motor_instruction_publisher = self.create_publisher(String, 'instruction_motor', 10)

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

        self.tirette = 0

        self.robot_stopped = False
        self.need_stop = False
        self.stop_sended = False
        self.resume_sended = True
        self.inverse_orientation = False

        self.loop_time = 0.01  # Time in seconds between each loop of the main_loop (100 Hz)

        self.get_logger().info("lidar_node initialisé avec succès")

        self.main_time = self.create_timer(self.loop_time, self.main_loop)

    def handle_odometry(self, odometry):
        self.robot.set_coords(odometry.x,
                              odometry.y,
                              odometry.z)
                                      
        current_time = time.time()
        diff_time = current_time - self.robot.last_time
        if diff_time > 0.5:
            self.robot.speed = math.sqrt((self.robot.last_x - self.robot.x) ** 2 + \
                                        (self.robot.last_y - self.robot.y) ** 2) / (diff_time)
            self.robot.last_time = current_time
            self.robot.set_last_coords()
        self.get_logger().info(f"Odometry reçue: x={self.robot.x:.2f} mm, y={self.robot.y:.2f} mm, theta={self.robot.theta:.2f}°, speed={self.robot.speed:.2f} mm/s")
    
    def handle_sllidar(self, data):
        self.get_logger().debug("Nouveau message LaserScan reçu")
        angle_tab = []
        distance_tab = []
        quality_tab = []
        
        for i, ranges in enumerate(data.ranges):
            if str(ranges) != "inf":
                angle_tab.append(map_range(i, 0, (len(data.ranges) - 1), 0, 359))
                distance_tab.append(round(ranges * 1000))
                quality_tab.append(data.intensities[i])

                #self.get_logger().info("angle : " + str(angle_tab[-1]) + "    distance : " + str(distance_tab[-1]) + "    quality_tab : " + str(quality_tab[-1]))

                self.angle_tab = angle_tab
                self.distance_tab = distance_tab
                self.quality_tab = quality_tab
    
    def handle_tirette(self, tirette):
        self.tirette = tirette.data
    
    def handle_motor_instruction(self, instruction):
        self.motor_instruction = instruction.data
        self.get_logger().info(f"recive data")
        if self.is_backword_instruction():
            self.get_logger().info(f"is backword instruction")
            self.inverse_orientation = True
            return
        if self.is_forward_instruction():
            self.get_logger().info(f"is forward instruction")
            self.inverse_orientation = False
            return
        

    def is_backword_instruction(self):
        return "[107060001" in self.motor_instruction
        
    def is_forward_instruction(self):
        return "[107060000" in self.motor_instruction   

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
                robot_angle = (self.robot.theta + self.lidar_base_angle + 90) % 360
                # Calculate the position of the detected point
                x = map_range(self.robot.x, 0, self.table.width, self.table.detection_border_origin_x, self.table.detection_border_width) + distance * math.cos(math.radians(angle + robot_angle - self.lidar_base_angle))
                y = map_range(self.robot.y, 0, self.table.length, self.table.detection_border_origin_y, self.table.detection_border_length) + distance * math.sin(math.radians(angle + robot_angle - self.lidar_base_angle))

                self.angle_direction = 180 if self.inverse_orientation else 0
                
                # Check if the point lies within the table boundaries
                if (self.table.detection_border_origin_x <= x <= self.table.detection_border_width) and (self.table.detection_border_origin_y <= y <= self.table.detection_border_length):
                    every_points_detected.append((x, y, angle))

                    new_angle = (angle + robot_angle) % 360
                    difference_angle = (new_angle - robot_angle + self.angle_direction)

                    if -60 <= difference_angle <= 60:
                        self.get_logger().debug(f"Point détecté à x: {x:.2f}, y: {y:.2f}, angle: {angle:.2f}, robot_angle: {robot_angle:.2f}, difference_angle: {difference_angle:.2f}")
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
        if self.tirette == 1:

            self.need_stop = False
            for (x, y, theta) in self.robots_detected:
                distance_my_robot_to_robots = math.sqrt((map_range(self.robot.x, 0, self.table.width, self.table.detection_border_origin_x, self.table.detection_border_width) - x) ** 2 + (map_range(self.robot.y, 0, self.table.length, self.table.detection_border_origin_y, self.table.detection_border_length) - y) ** 2)
                #self.get_logger().debug(f"Distance entre le robot et le robot détecté: {distance_my_robot_to_robots:.2f} mm {self.robot.speed:.2f} mm/s")
                if distance_my_robot_to_robots < self.threshold_detection_distance + (self.robot.speed / 4): # default ratio_speed = 4 
                    self.get_logger().info(f"Robot détecté à {x=} {y=} une distance de {distance_my_robot_to_robots:.2f} mm, en dessous du seuil de {self.threshold_detection_distance} mm et de {self.threshold_detection_distance + (self.robot.speed / 4)}, envoi de la commande d'arrêt")
                    self.need_stop = True
                    if not self.stop_sended:
                        self.get_logger().info(">>> STOP envoyé réellement WALLAH")

                        self.get_logger().info(f"Envoi de la commande d'arrêt")
                        command = String()
                        command.data = self.get_stop_cmd()
                        self.general_instruction_publisher.publish(command)
                        self.stop_sended = True
                        self.resume_sended = False
                        

            if (not self.need_stop) and (not self.resume_sended):
                self.get_logger().info(">>> RESUME envoyé réellement WALLAH")

                command = String()
                command.data = self.get_resume_cmd()
                self.general_instruction_publisher.publish(command)
                self.stop_sended = False
                self.resume_sended = True

    def calculate_distance(self, point1, point2):
        return math.sqrt((point1[0] - point2[0]) ** 2 + (point1[1] - point2[1]) ** 2)

    def get_stop_cmd(self):
        self.get_logger().info(f"Commande d'arrêt envoyée pipipip: {Command('A1').encode()}")
        return Command("A1").encode()

    def get_resume_cmd(self):
        self.get_logger().info(f"Commande de reprise envoyée pipipip: {Command('A0').encode()}")
        return Command("A0").encode()

    def main_loop(self):

        self.detect_robots()
        self.publish_robot_detected()
        self.send_stop()

        if self.tirette not in program_tirette:
            self.main_time.cancel()

def map_range(x, in_min, in_max, out_min, out_max):
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min

def main(args=None):
    rclpy.init(args=args)

    robot = Robot()
    table = Table()

    lidar_node = Lidar(robot, table, threshold_detection_distance=400)

    lidar_node.robot.set_time()  # initialise le timestamp de référence

    rclpy.spin(lidar_node)

    lidar_node.get_logger().info("Arrêt de lidar_node")
    lidar_node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
