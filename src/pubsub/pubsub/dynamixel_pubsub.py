import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class FeedbackDynamixelPublisher(Node):

    def __init__(self):
        super().__init__('feedback_dynamixel_publisher')
        self.publisher = self.create_publisher(String, 'feedback_dynamixel', 10)
        self.msg = ""

    def _publish(self, message: str):
        msg = String()
        msg.data = message
        self.publisher.publish(msg)      

class FeedbackDynamixelSubscriber(Node):

    def __init__(self):
        super().__init__('feedback_dynamixel_subscriber')
        self.subscription = self.create_subscription(String, 'feedback_dynamixel', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.feedback: str = ""

    def listener_callback(self, msg):
        self.feedback = msg.data


class InstructionDynamixelPublisher(Node):

    def __init__(self):
        super().__init__('instruction_dynamixel_publisher')
        self.publisher = self.create_publisher(String, 'instruction_dynamixel', 10)
        self.command = ""

    def _publish(self, instruction: str):
        command = String()
        command.data = instruction
        self.publisher.publish(command)     

class InstructionDynamixelSubscriber(Node):

    def __init__(self):
        super().__init__('instruction_dynamixel_subscriber')
        self.subscription = self.create_subscription(String, 'instruction_dynamixel', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.command: str = ""

    def listener_callback(self, msg):
        self.command = msg.data