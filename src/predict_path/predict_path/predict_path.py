import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from predict_path.astar import (
    CELL_FREE,
    CELL_RESTRICTED,
    CELL_FORBIDDEN,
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

FIELD_WIDTH = 2000   # mm, axe X
FIELD_HEIGHT = 3000  # mm, axe Y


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

        self._path_pub = self.create_publisher(String, 'path_response', 10)
        self.create_subscription(String, 'path_request', self._on_path_request, 10)

        self._log_grid_stats()
        self.get_logger().info('Nœud predict_path prêt.')

    def _on_path_request(self, msg: String) -> None:
        try:
            parts = msg.data.split(';')
            sx, sy, gx, gy = float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])
        except (ValueError, IndexError):
            self.get_logger().warn(
                f"Format de requête invalide : '{msg.data}'  (attendu: sx;sy;gx;gy)"
            )
            return

        self.get_logger().info(
            f'Path request: start=({sx:.1f}, {sy:.1f})  goal=({gx:.1f}, {gy:.1f})'
        )

        path = a_star(self._grid, (sx, sy), (gx, gy), self._cell_size)

        if not path:
            self.get_logger().warn(
                f'No path found from ({sx:.1f}, {sy:.1f}) to ({gx:.1f}, {gy:.1f})'
            )
            self._publish_path([])
            return

        path = smooth_path(path, self._grid, self._cell_size)
        self.get_logger().info(f'Path found: {len(path)} waypoints')
        self._publish_path(path)

    def _publish_path(self, path: list[tuple[float, float]]) -> None:
        msg = String()
        msg.data = json.dumps([{'x': x, 'y': y} for x, y in path])
        self._path_pub.publish(msg)

    def _log_grid_stats(self) -> None:
        cols = math.ceil(FIELD_WIDTH / self._cell_size)
        rows = math.ceil(FIELD_HEIGHT / self._cell_size)
        n_free = n_restr = n_forb = 0
        for r in range(rows):
            for c in range(cols):
                v = self._grid[r][c]
                if v == CELL_FREE:
                    n_free += 1
                elif v == CELL_RESTRICTED:
                    n_restr += 1
                else:
                    n_forb += 1
        self.get_logger().info(
            f'Grille {cols}×{rows}  |  '
            f'libres: {n_free}  restreintes: {n_restr}  interdites: {n_forb}'
        )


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
