import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Polygon

class DetectedRobotPublisher(Node):

    def __init__(self):
        super().__init__('detected_robot_publisher')
        self.publisher_ = self.create_publisher(Polygon, 'detected_robot', 10)

    def _publish(self, polygon: Polygon):
        self.publisher_.publish(polygon)

class DetectedRobotSubscriber(Node):

    def __init__(self):
        super().__init__('detected_robot_subscriber')
        self.subscription = self.create_subscription(Polygon, 'detected_robot', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.polygon: Polygon = Polygon()
        self.detected_x = 0
        self.detected_y = 0
        self.detected_z = 0

    def listener_callback(self, polygon):
        self.polygon = polygon
        # TODO boucle inutile si on a qu'un point, les valeurs sont écrasées 
        # à chaque itération et seul la dernière est conservée
        for point in polygon.points:
            self.detected_x = point.y
            self.detected_y = point.x
            self.detected_z = point.z
            