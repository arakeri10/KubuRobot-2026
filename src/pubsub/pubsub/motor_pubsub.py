import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class FeedbackMotorPublisher(Node):

    def __init__(self):
        super().__init__('feedback_motor_publisher')
        self.publisher = self.create_publisher(String, 'motor_feedback', 10)
        self.msg = ""

    def _publish(self, message):
        msg = String()
        msg.data = message
        self.publisher.publish(msg)        

class FeedbackMotorSubscriber(Node):

    def __init__(self):
        super().__init__('feedback_motor_subscriber')
        self.subscription = self.create_subscription(String, 'motor_feedback', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.feedback: str = ""

    def listener_callback(self, msg):
        self.feedback = msg.data

    
class InstructionMotorPublisher(Node):

    def __init__(self):
        super().__init__('instruction_motor_publisher')
        self.publisher_2 = self.create_publisher(String, 'instruction_motor', 10)
        self.command = ""

    def _publish(self, instruction: str):
        command = String()
        command.data = instruction
        self.publisher_2.publish(command)   

class InstructionMotorSubscriber(Node):

    def __init__(self):
        super().__init__('instruction_motor_subscriber')
        self.subscription = self.create_subscription(String, 'instruction_motor', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.command: str = ""

    def listener_callback(self, msg):
        self.command=msg.data