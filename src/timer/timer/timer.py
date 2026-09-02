import rclpy

# Compat logger rclpy <-> modules compilés (.so) : voir config/cdr_logging.py
try:
    from cdr_logging import patch_rclpy_logging
    patch_rclpy_logging()
except Exception:
    pass
from rclpy.node import Node

from std_msgs.msg import Int8

from cmd_txt.constants import PROGRAM_TIRETTE

try:
    from cdr_config import CONFIG
except ImportError:
    CONFIG = None   # config/ hors du PYTHONPATH (lancement hors scripts) -> valeurs par défaut

MATCH_TIRETTE = 1          # tirette signalant le début du match
MATCH_DURATION_S = CONFIG["match"]["duration_s"] if CONFIG else 100   # config/robot.yaml (fallback 100)


class Timer(Node):
    def __init__(self):
        super().__init__('timer_node')
        self.get_logger().info("Initialisation de timer_node")

        self.timer_publisher = self.create_publisher(Int8, 'timer', 10)
        self.tirette_publisher = self.create_publisher(Int8, 'tirette', 10)
        self.tirette_subscriber = self.create_subscription(Int8, 'tirette', self.handle_tirette, 10)
        self.pause_subscriber = self.create_subscription(Int8, 'pause', self.handle_pause, 10)

        self.time = Int8()
        self.time.data = MATCH_DURATION_S
        self.timer_publisher.publish(self.time)

        self.countdown = None      # timer ROS du compte à rebours 1 Hz
        self.tirette = -1

        self.get_logger().info("timer_node prêt (compte à rebours piloté par la tirette)")

    def start_countdown(self):
        if self.countdown is None:
            self.countdown = self.create_timer(1.0, self.countdown_callback)
            self.get_logger().info(f'Compte à rebours démarré: {self.time.data} secondes')

    def stop_countdown(self):
        if self.countdown is not None:
            self.countdown.cancel()
            self.countdown = None

    def reset_timer(self):
        self.time.data = MATCH_DURATION_S
        self.timer_publisher.publish(self.time)
        self.get_logger().info(f'Timer remis à {MATCH_DURATION_S} secondes')

    def countdown_callback(self):
        self.time.data -= 1
        self.timer_publisher.publish(self.time)
        self.get_logger().info(f'Time remaining: {self.time.data} seconds')

        if self.time.data <= 0:
            self.stop_countdown()
            self.get_logger().info('Timer finished!')
            # Signal de fin de match : fait sortir les autres nœuds de leur boucle
            end = Int8()
            end.data = 2
            self.tirette_publisher.publish(end)
            self.reset_timer()

    def handle_tirette(self, tirette: Int8):
        self.tirette = tirette.data
        if tirette.data == 2:
            # Signal de fin/arrêt général : on coupe proprement ce nœud.
            self.get_logger().info("tirette=2 : arrêt propre de timer_node")
            self.stop_countdown()
            rclpy.shutdown()
            return
        if self.tirette == MATCH_TIRETTE:
            self.start_countdown()
        else:
            # Toute autre valeur (pause, reset, fin de match) arrête le compte à rebours
            if self.countdown is not None:
                self.stop_countdown()
                self.get_logger().info('Compte à rebours arrêté (changement de tirette)')

    def handle_pause(self, msg: Int8):
        if msg.data:                          # pause -> gèle l'horloge
            self.stop_countdown()
            self.get_logger().info("Match en pause : compte à rebours gelé")
        elif self.tirette == MATCH_TIRETTE:   # reprise -> relance si match en cours
            self.start_countdown()
            self.get_logger().info("Reprise : compte à rebours relancé")


def main(args=None):
    rclpy.init(args=args)
    timer_node = Timer()
    try:
        rclpy.spin(timer_node)
    except KeyboardInterrupt:
        pass
    finally:
        timer_node.get_logger().info("Arrêt de timer_node")
        timer_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
