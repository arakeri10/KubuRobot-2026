import rclpy
from rclpy.node import Node

from pubsub.timer_pubsub import TimerPublisher
from pubsub.tirette_pubsub import TiretteSubscriber, TirettePublisher

program_tirette = [-1, 0, 1]  
# -1: zone non sélectionnée
# 0: Zone selectionné, en attante du début du match
# 1: Match démarré
match_tirette = 1

class Timer(Node):
    def __init__(self):
        super().__init__('timer_node')
        self.get_logger().info("Initialisation de timer_node")

        self.timer_publisher = TimerPublisher()
        self.tirette_subscriber = TiretteSubscriber()

        self.tirette_publisher = TirettePublisher()

        self.timer_period = 1.0                     # seconds
        self.time = 100                             # initial time in seconds
        self.timer_publisher._publish(self.time)
        self.timer = None

    def start_timer(self):
        if self.timer is None:
            self.timer = self.create_timer(self.timer_period, self.timer_callback)
            self.get_logger().info(f'Time remaining: {self.time} seconds')

    def timer_callback(self):
        if self.time >= 0:
            self.time -= 1
            self.timer_publisher._publish(self.time)
            self.get_logger().info(f'Time remaining: {self.time} seconds')
        else:
            self.timer.cancel()
            self.get_logger().info('Timer finished!')

    def reset_timer(self):
        self.time = 100
        self.timer_publisher._publish(self.time)
        self.get_logger().info('Timer reset to 100 seconds')

def idle_spin(timer_node: Timer):
    rclpy.spin_once(timer_node.tirette_subscriber, timeout_sec=0.00000001)
    rclpy.spin_once(timer_node, timeout_sec=0.00000001)

def main(args=None):
    rclpy.init(args=args)
    timer_node = Timer()

    while timer_node.tirette_subscriber.tirette in program_tirette:
        
        while timer_node.tirette_subscriber.tirette != match_tirette and timer_node.tirette_subscriber.tirette in program_tirette:
            idle_spin(timer_node)
        
        timer_node.start_timer()  # Start the timer

        while timer_node.tirette_subscriber.tirette == match_tirette and timer_node.time >= 0:
            idle_spin(timer_node)

        while timer_node.time == -1 and timer_node.tirette_subscriber.tirette in program_tirette:
            timer_node.tirette_publisher._publish(2)
            idle_spin(timer_node)

    timer_node.timer.cancel()  # Stop the timer if it's running
    timer_node.get_logger().info("Arrêt de timer_node")
    timer_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()