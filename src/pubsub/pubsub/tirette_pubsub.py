import rclpy
from rclpy.node import Node
from std_msgs.msg import Int8

class TirettePublisher(Node):

    def __init__(self):
        super().__init__('tirette_publisher')
        self.publisher = self.create_publisher(Int8, 'tirette', 10)
        self.tirette = Int8()

    def _publish(self, tirette: Int8):
        self.tirette.data = tirette
        self.publisher.publish(self.tirette)

class TiretteSubscriber(Node):

    def __init__(self):
        super().__init__('tirette_subscriber')
        self.subscription = self.create_subscription(Int8, 'tirette', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.tirette = -1

    def listener_callback(self, tirette):
        self.tirette = tirette.data