import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class PathRequestPublisher(Node):

    def __init__(self):
        super().__init__('path_request_publisher')
        self.publisher = self.create_publisher(String, 'path_request', 10)

    def _publish(self, start_x: float, start_y: float, goal_x: float, goal_y: float) -> None:
        msg = String()
        msg.data = f"{float(start_x)};{float(start_y)};{float(goal_x)};{float(goal_y)}"
        self.publisher.publish(msg)


class PathRequestSubscriber(Node):

    def __init__(self):
        super().__init__('path_request_subscriber')
        self.subscription = self.create_subscription(
            String, 'path_request', self.listener_callback, 10
        )
        self.start_x: float = 0.0
        self.start_y: float = 0.0
        self.goal_x: float = 0.0
        self.goal_y: float = 0.0

    def listener_callback(self, msg: String) -> None:
        sx, sy, gx, gy = (float(v) for v in msg.data.split(';'))
        self.start_x, self.start_y, self.goal_x, self.goal_y = sx, sy, gx, gy


class PathResponsePublisher(Node):

    def __init__(self):
        super().__init__('path_response_publisher')
        self.publisher = self.create_publisher(String, 'path_response', 10)

    def _publish(self, path: list[tuple[float, float]]) -> None:
        msg = String()
        msg.data = json.dumps([{'x': x, 'y': y} for x, y in path])
        self.publisher.publish(msg)


class PathResponseSubscriber(Node):

    def __init__(self):
        super().__init__('path_response_subscriber')
        self.subscription = self.create_subscription(
            String, 'path_response', self.listener_callback, 10
        )
        # List of {'x': float, 'y': float} dicts, one per waypoint.
        self.path: list[dict] = []

    def listener_callback(self, msg: String) -> None:
        self.path = json.loads(msg.data)
