import sys
import tty
import termios
import select
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

def get_key_with_timeout(settings, timeout):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = None
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

class KeyboardInputPublisher(Node):

    def __init__(self):
        super().__init__('keyboard_input_publisher')
        self.publisher = self.create_publisher(String, 'keyboard_input', 10)
        self.start = String()

    def _publish(self, key: str):
        self.start.data = str(key)
        self.publisher.publish(self.start)    

class KeyboardInputSubscriber(Node):

    def __init__(self):
        super().__init__('keyboard_input_subscriber')
        self.subscription = self.create_subscription(String, 'keyboard_input', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.start = String()
        self.start.data = ""

    def listener_callback(self, key: String):
        self.start.data = key.data

def main(args=None):
    rclpy.init(args=args)
    node = KeyboardInputPublisher()
    settings = termios.tcgetattr(sys.stdin)
    
    input_buffer = ""
    timeout_duration = 1.5 # Délai d'une à deux secondes facilement modifiable
    
    try:
        while rclpy.ok():
            key = get_key_with_timeout(settings, timeout_duration)
            if key:
                if key == '\x03': # Ctrl+C
                    break
                # On ajoute la touche au buffer
                input_buffer += key
            else:
                # Le timeout a expiré (aucune touche pressée depuis 'timeout_duration')
                if input_buffer:
                    node._publish(input_buffer)
                    input_buffer = ""
    except Exception as e:
        node.get_logger().error(f"Error: {e}")
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()