import json
import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import String

from predict_path.astar import (
    CELL_FREE,
    build_grid,
    a_star,
    smooth_path,
)
from predict_path.zones_config import (
    CELL_SIZE_MM,
    FORBIDDEN_ZONES,
    RESTRICTED_ZONES,
    ROBOT_RADIUS_MM,
)

FIELD_WIDTH = 2000   # mm, X axis
FIELD_HEIGHT = 3000  # mm, Y axis


class PredictPath(Node):

    def __init__(self):
        super().__init__('predict_path')

        self._cell_size = CELL_SIZE_MM
        self._grid = build_grid(
            field_width=FIELD_WIDTH,
            field_height=FIELD_HEIGHT,
            cell_size=self._cell_size,
            forbidden_zones=[(z[1], z[2], z[3], z[4]) for z in FORBIDDEN_ZONES],
            restricted_zones=[(z[1], z[2], z[3], z[4]) for z in RESTRICTED_ZONES],
            robot_radius=ROBOT_RADIUS_MM,
        )

        self._robot_pos: tuple[float, float] = (0.0, 0.0)

        self._path_pub = self.create_publisher(String, 'path_response', 10)
        self.create_subscription(Point, 'odometry', self._on_odometry, 10)
        self.create_subscription(Point, 'path_request', self._on_path_request, 10)

        cols = math.ceil(FIELD_WIDTH / self._cell_size)
        rows = math.ceil(FIELD_HEIGHT / self._cell_size)
        free = sum(self._grid[r][c] == CELL_FREE for r in range(rows) for c in range(cols))
        self.get_logger().info(
            f'PredictPath started — grid {cols}×{rows}, {free}/{rows * cols} free cells'
        )

    def _on_odometry(self, msg: Point) -> None:
        self._robot_pos = (msg.x, msg.y)

    def _on_path_request(self, msg: Point) -> None:
        goal: tuple[float, float] = (msg.x, msg.y)
        self.get_logger().info(
            f'Path request: start={self._robot_pos}, goal={goal}'
        )

        path = a_star(self._grid, self._robot_pos, goal, self._cell_size)

        if not path:
            self.get_logger().warn(
                f'No path found from {self._robot_pos} to {goal}'
            )
            self._publish_path([])
            return

        path = smooth_path(path, self._grid, self._cell_size)
        self.get_logger().info(f'Path found: {len(path)} waypoints after smoothing')
        self._publish_path(path)

    def _publish_path(self, path: list[tuple[float, float]]) -> None:
        msg = String()
        msg.data = json.dumps([{'x': x, 'y': y} for x, y in path])
        self._path_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PredictPath()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
