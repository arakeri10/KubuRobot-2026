import json

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import String


class PathRequestPublisher(Node):

    def __init__(self):
        super().__init__('path_request_publisher')
        self.publisher = self.create_publisher(Point, 'path_request', 10)

    def _publish(self, x: float, y: float) -> None:
        msg = Point()
        msg.x = float(x)
        msg.y = float(y)
        msg.z = 0.0
        self.publisher.publish(msg)


class PathRequestSubscriber(Node):

    def __init__(self):
        super().__init__('path_request_subscriber')
        self.subscription = self.create_subscription(
            Point, 'path_request', self.listener_callback, 10
        )
        self.request: Point = Point()

    def listener_callback(self, msg: Point) -> None:
        self.request = msg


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
