import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float32MultiArray

class OdometryPublisher(Node):

    def __init__(self):
        super().__init__('odometry_publisher')
        self.publisher_ = self.create_publisher(Point, 'odometry', 10)

    def _publish(self, odometry):
        self.publisher_.publish(odometry)

class OdometrySubscriber(Node):

    def __init__(self):
        super().__init__('odometry_subscriber')
        self.subscription = self.create_subscription(Point, 'odometry', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.odometry: Point = Point()
        self.odometry.x = 0.0
        self.odometry.y = 0.0
        self.odometry.z = 0.0

    def listener_callback(self, mess):
        self.odometry.x = mess.x
        self.odometry.y = mess.y
        self.odometry.z = mess.z
