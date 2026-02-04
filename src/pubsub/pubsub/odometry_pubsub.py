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
        self.subscription = self.create_subscription(Point, 'odometry',self.listener_callback,10)
        self.subscription  # prevent unused variable warning
        self.odometry: Point = Point()
        self.odometry.x = 0.0
        self.odometry.y = 0.0
        self.odometry.z = 0.0

    def listener_callback(self, mess):
        self.odometry.x = mess.x
        self.odometry.y = mess.y
        self.odometry.z = mess.z

class ConsignePublisher(Node):

    def __init__(self):
        super().__init__('consigne_publisher')
        self.publisher_ = self.create_publisher(Point, 'consigne', 10)
        self.consigne: Point = Point()
        self.consigne.x = 300.0
        self.consigne.y = 2000.0
        self.consigne.z = 90.0

    def _publish(self, instruction):
        if instruction.startswith("X"):
            self.consigne.x = float(instruction[1:])
        if instruction.startswith("Y"):
            self.consigne.y = float(instruction[1:])
        if instruction.startswith("OR"):
            self.consigne.z = float(instruction[2:])
        self.publisher_.publish(self.consigne)
        #self.get_logger().info('Publishing: "%s"' % str(odometry))

class DebugPublisher(Node):

    def __init__(self):
        super().__init__('debug_publisher')
        self.publisher_ = self.create_publisher(Float32MultiArray, 'debug', 10)
        self.debug: Float32MultiArray = Float32MultiArray()
        self.debug.data.append(0.0)
        self.debug.data.append(0.0)
        self.debug.data.append(0.0)
        self.debug.data.append(0.0)

    def _publish(self, instruction):
        if instruction.startswith("(a"):
            self.debug.data[0] = float(instruction[2:-1])
        if instruction.startswith("(b"):
            self.debug.data[1] = float(instruction[2:-1])
        if instruction.startswith("(c"):
            self.debug.data[2] = float(instruction[2:-1])
        if instruction.startswith("(d"):
            self.debug.data[3] = float(instruction[2:-1])
        self.publisher_.publish(self.debug)
        # self.get_logger().info('Publishing: "%s"' % str(odometry))