import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from dynamixel_sdk_custom_interfaces.msg import SetPosition


class ComDynamixelPublisher(Node):

    def __init__(self):
        super().__init__('com_dynamixel_publisher')
        self.publisher = self.create_publisher(SetPosition, 'set_position', 10)

    def _publish(self, id, position):
        msg = SetPosition()
        msg.id = id
        msg.position = position
        self.publisher.publish(msg)


class ComDynamixelSubscriber(Node):

    def __init__(self):
        super().__init__('com_dynamixel_subscriber')
        self.subscription = self.create_subscription(SetPosition, 'set_position', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.msg: SetPosition

    def listener_callback(self, msg):
        self.msg.id = msg.id
        self.msg.position = msg.position