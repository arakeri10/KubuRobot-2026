import rclpy
from rclpy.node import Node

from std_msgs.msg import Int8

program_tirette = [-1, 0, 1]  
# -1: zone non sélectionnée
# 0: Zone selectionné, en attante du début du match
# 1: Match démarré
match_tirette = 1

class Timer(Node):
    def __init__(self):
        super().__init__('timer_node')
        self.get_logger().info("Initialisation de timer_node")

        self.timer_publisher = self.create_publisher(Int8, 'timer', 10)
        self.tirette_subscriber = self.create_subscription(Int8, 'tirette', self.handle_tirette, 10)

        self.tirette_publisher = self.create_publisher(Int8, 'tirette', 10)

        self.timer_period = 1.0                     # seconds
        self.time = Int8()                          # initial time in seconds
        self.time.data = 100
        self.timer_publisher.publish(self.time)
        self.timer = None
        self.tirette = -1

        self.loop_time = 0.0001  # Time in seconds between each loop of the main_loop
        self.main_time = self.create_timer(self.loop_time, self.main_loop)

    def start_timer(self):
        if self.timer is None:
            self.timer = self.create_timer(self.timer_period, self.timer_callback)
            self.get_logger().info(f'Time remaining: {self.time.data} seconds')

    def timer_callback(self):
        if self.time.data >= 0:
            self.time.data -= 1
            self.timer_publisher.publish(self.time)
            self.get_logger().info(f'Time remaining: {self.time.data} seconds')
        else:
            self.timer.cancel()
            self.get_logger().info('Timer finished!')

    def reset_timer(self):
        self.time.data = 100
        self.timer_publisher.publish(self.time)
        self.get_logger().info('Timer reset to 100 seconds')

    def handle_tirette(self, tirette):
        self.tirette = tirette.data

    def main_loop(self):
        if self.tirette in program_tirette:
            if self.tirette == match_tirette and self.timer is None:
                self.start_timer()
            elif self.tirette != match_tirette and self.timer is not None:
                self.timer.cancel()
                self.timer = None
                self.get_logger().info('Timer stopped due to tirette change')
            if self.time.data == -1:
                self.reset_timer()
                self.tirette_publisher.publish(Int8(data=2))  # Publish -1 to reset tirette
        else:
            if self.timer is not None:
                self.timer.cancel()
                self.timer = None
                self.get_logger().info('Timer stopped due to tirette being out of program range')

def main(args=None):
    rclpy.init(args=args)
    timer_node = Timer()

    rclpy.spin(timer_node)

    timer_node.get_logger().info("Arrêt de timer_node")
    timer_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()