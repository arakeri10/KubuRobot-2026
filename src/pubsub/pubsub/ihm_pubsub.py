import rclpy
from rclpy.node import Node
from std_msgs.msg import Int8

class IHMPublisher(Node):

    def __init__(self):
        super().__init__('ihm_publisher')
        self.publisher = self.create_publisher(Int8, 'ihm_data', 10)
        self.start = Int8()

    def _publish(self, zone_start: int):
        self.start.data = zone_start
        self.publisher.publish(self.start)    

class IHMSubscriber(Node):

    def __init__(self):
        super().__init__('ihm_subscriber')
        self.subscription = self.create_subscription(Int8, 'ihm_data', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.start = Int8()
        self.start.data = 0

    def listener_callback(self, zone_start: Int8):
        self.start.data = zone_start.data