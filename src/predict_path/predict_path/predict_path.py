import rlcpy 
from rlcpy.node import Node


class PredictPath(Node):

    def __init__(self):
        super().__init__('predict_path')

        plane: list[list[float]] = [[0 for _ in range(2000)] for _ in range(3000)]

    def on_start(self):
        self.get_logger().info('PredictPath node has started.')

    def on_stop(self):
        self.get_logger().info('PredictPath node has stopped.')

    def on_update(self):
        # Placeholder for path prediction logic
        self.get_logger().info('Predicting path...')

def main(args=None):
    rlcpy.init(args=args)
    node = PredictPath()
    try:
        rlcpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rlcpy.shutdown()

if __name__ == '__main__':
    main()

