import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Int8

class ZoneDataPublisher(Node):

    def __init__(self):
        super().__init__('zone_data_publisher')
        self.publisher = self.create_publisher(String, 'zone_data', 10)
        self.msg = ""

    def _publish(self, message: str):
        msg = String()
        msg.data = message
        self.publisher.publish(msg)     

class ZoneDataSubscriber(Node):

    def __init__(self):
        super().__init__('zone_data_subscriber')
        self.subscription = self.create_subscription(String, 'zone_data', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.feedback: str = ""

    def listener_callback(self, msg):
        self.feedback = msg.data

class ColorDataPublisher(Node):

    def __init__(self):
        super().__init__('color_data_publisher')
        self.publisher = self.create_publisher(Int8, 'color_data', 10)
        self.color = Int8()

    def _publish(self, color: int):
        self.color.data = color
        self.publisher.publish(self.color)     

class ColorDataSubscriber(Node):

    def __init__(self):
        super().__init__('color_data_subscriber')
        self.subscription = self.create_subscription(Int8, 'color_data', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.feedback = Int8()

    def listener_callback(self, msg):
        self.feedback = msg.data