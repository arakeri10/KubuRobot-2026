import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class IHMPublisher(Node):

    def __init__(self):
        super().__init__('ihm_publisher')
        self.publisher = self.create_publisher(String, 'ihm_data', 10)
        self.start = String()

    def _publish(self, zone_start: str):
        self.start.data = str(zone_start)
        self.publisher.publish(self.start)    

class IHMSubscriber(Node):

    def __init__(self):
        super().__init__('ihm_subscriber')
        self.subscription = self.create_subscription(String, 'ihm_data', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.start = String()
        self.start.data = "-1"

    def listener_callback(self, zone_start: String):
        self.start.data = zone_start.data

class IHMFeedbackPublisher(Node):

    def __init__(self):
        super().__init__('ihm_feedback_publisher')
        self.publisher = self.create_publisher(String, 'ihm_feedback_data', 10)
        self.start = String()

    def _publish(self, zone_start: str):
        self.start.data = str(zone_start)
        self.publisher.publish(self.start)    

class IHMFeedbackSubscriber(Node):

    def __init__(self):
        super().__init__('ihm_feedback_subscriber')
        self.subscription = self.create_subscription(String, 'ihm_feedback_data', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.start = String()
        self.start.data = ""

    def listener_callback(self, zone_start: String):
        self.start.data = zone_start.data