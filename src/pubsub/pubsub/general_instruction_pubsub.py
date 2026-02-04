import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class GeneralFeedbackPublisher(Node):

    def __init__(self):
        super().__init__('general_feedback_publisher')
        self.publisher = self.create_publisher(String, 'general_feedback', 10)
        self.msg = ""

    def _publish(self, message):
        msg = String()
        msg.data = message
        self.publisher.publish(msg)        

class GeneralFeedbackSubscriber(Node):

    def __init__(self):
        super().__init__('general_feedback_subscriber')
        self.subscription = self.create_subscription(String, 'general_feedback', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.feedback: str = ""

    def listener_callback(self, msg):
        self.feedback = msg.data

    
class GeneralInstructionsPublisher(Node):

    def __init__(self):
        super().__init__('general_instructions_publisher')
        self.publisher_2 = self.create_publisher(String, 'general_instructions', 10)
        self.command = ""

    def _publish(self, instruction: str):
        command = String()
        command.data = instruction
        self.publisher_2.publish(command)   

class GeneralInstructionsSubscriber(Node):

    def __init__(self):
        super().__init__('general_instructions_subscriber')
        self.subscription = self.create_subscription(String, 'general_instructions', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.command: str = ""

    def listener_callback(self, msg):
        self.command = msg.data