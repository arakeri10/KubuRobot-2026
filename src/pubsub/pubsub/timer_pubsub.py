import rclpy
from rclpy.node import Node
from std_msgs.msg import Int8

class TimerPublisher(Node):

    def __init__(self):
        super().__init__('timer_publisher')
        self.publisher = self.create_publisher(Int8, 'timer', 10)
        self.timer = Int8()

    def _publish(self, time: int):
        self.timer.data = time
        self.publisher.publish(self.timer)    

class TimerSubscriber(Node):

    def __init__(self):
        super().__init__('timer_subscriber')
        self.subscription = self.create_subscription(Int8, 'timer', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.time = Int8()

    def listener_callback(self, time: Int8):
        self.time.data = time.data