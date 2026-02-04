import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class FeedbackSensorPublisher(Node):

    def __init__(self):
        super().__init__('feedback_sensor_publisher')
        self.publisher = self.create_publisher(String, 'feedback_sensor', 10)
        self.message = ""

    def _publish(self, message: str):
        msg = String()
        msg.data = message
        self.publisher.publish(msg)       

class FeedbackSensorSubscriber(Node):

    def __init__(self):
        super().__init__('feedback_sensor_subscriber')
        self.subscription = self.create_subscription(String, 'feedback_sensor', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.feedback: str = ""

    def listener_callback(self, msg):
        self.feedback = msg.data


class InstructionSensorPublisher(Node):

    def __init__(self):
        super().__init__('instruction_sensor_publisher')
        self.publisher = self.create_publisher(String, 'instruction_sensor', 10)
        self.msg = ""

    def _publish(self, instruction: str):
        command = String()
        command.data = instruction
        self.publisher.publish(command)       

class InstructionSensorSubscriber(Node):

    def __init__(self):
        super().__init__('instruction_sensor_subscriber')
        self.subscription = self.create_subscription(String, 'instruction_sensor', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.command: str = ""

    def listener_callback(self, msg):
        self.command = msg.data