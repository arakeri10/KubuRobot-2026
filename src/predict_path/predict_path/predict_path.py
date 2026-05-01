import json
import math

import rclpy
from geometry_msgs.msg import Point, Polygon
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

# Demi-dimensions du robot adverse (330×220 mm)
_OPP_HALF_X = 165
_OPP_HALF_Y = 110


def _apply_opponent_zone(
    grid: list[list[int]],
    opp_x: float,
    opp_y: float,
    cell_size: int,
    robot_radius: int,
) -> tuple[int, int, int, int]:
    """
    Marque les cellules autour du robot adverse comme interdites (avec inflation).
    Retourne (cx_min, cy_min, cx_max, cy_max) pour le debug.
    """
    rows = len(grid)
    cols = len(grid[0]) if rows else 0

    cx_min = max(0, int((opp_x - _OPP_HALF_X - robot_radius) / cell_size))
    cy_min = max(0, int((opp_y - _OPP_HALF_Y - robot_radius) / cell_size))
    cx_max = min(cols - 1, math.ceil((opp_x + _OPP_HALF_X + robot_radius) / cell_size))
    cy_max = min(rows - 1, math.ceil((opp_y + _OPP_HALF_Y + robot_radius) / cell_size))

    for r in range(cy_min, cy_max + 1):
        for c in range(cx_min, cx_max + 1):
            grid[r][c] = CELL_FORBIDDEN

    return cx_min, cy_min, cx_max, cy_max


class PredictPath(Node):

    def __init__(self):
        super().__init__('predict_path')

        self._cell_size = CELL_SIZE_MM
        self._base_grid = build_grid(
            field_width=FIELD_WIDTH,
            field_height=FIELD_HEIGHT,
            cell_size=self._cell_size,
            forbidden_zones=[(z[1], z[2], z[3], z[4]) for z in FORBIDDEN_ZONES],
            restricted_zones=[(z[1], z[2], z[3], z[4]) for z in RESTRICTED_ZONES],
            robot_radius=ROBOT_RADIUS_MM,
        )
        self._grid = [row[:] for row in self._base_grid]
        self._opponent_pos: tuple[float, float] | None = None
        self._robot_pos: tuple[float, float] = (0.0, 0.0)

        self._path_pub = self.create_publisher(String, 'path_response', 10)
        self.create_subscription(String, 'path_request', self._on_path_request, 10)
        self.create_subscription(Polygon, 'detected_robot', self._on_detected_robot, 10)
        self.create_subscription(Point, 'odometry', self._on_odometry, 10)

        self._log_grid_stats()
        self.get_logger().info('Nœud predict_path prêt.')

    def _on_odometry(self, msg: Point) -> None:
        self._robot_pos = (msg.x, msg.y)

    def _on_detected_robot(self, msg: Polygon) -> None:
        nearby_debug = [
            p for p in msg.points
            if math.hypot(p.x - self._robot_pos[0], p.y - self._robot_pos[1]) < 700.0
        ]

        # if len(nearby_debug) > 0:
            # self.get_logger().debug(
            #     f'[detected_robot] {len(msg.points)} point(s) reçu(s), '
            #     f'{len(nearby_debug)} à moins de 700 mm '
            #     f'(robot à ({self._robot_pos[0]:.0f}, {self._robot_pos[1]:.0f}))'
            # )

        if not msg.points:
            if self._opponent_pos is not None:
                #  self.get_logger().debug('Aucun point détecté – réinitialisation de la grille active.')
                self._grid = [row[:] for row in self._base_grid]
                self._opponent_pos = None
                # self.get_logger().info('Robot adverse disparu – grille statique restaurée.')
            return

        opp_x = sum(p.x for p in msg.points) / len(msg.points)
        opp_y = sum(p.y for p in msg.points) / len(msg.points)

        # self.get_logger().debug(
        #     f'Centroïde adversaire calculé: ({opp_x:.1f}, {opp_y:.1f}) mm  '
        #     f'(depuis {len(nearby_debug)} point(s) proche(s) affichés: '
        #     + ', '.join(f'({p.x:.0f},{p.y:.0f})' for p in nearby_debug) + ')'
        # )

        # Éviter une reconstruction si la position n'a pas bougé d'une cellule
        if self._opponent_pos is not None:
            dx = abs(opp_x - self._opponent_pos[0])
            dy = abs(opp_y - self._opponent_pos[1])
            # self.get_logger().debug(
            #     f'Déplacement adversaire: dx={dx:.1f} mm  dy={dy:.1f} mm  '
            #     f'(seuil={self._cell_size} mm)'
            # )
            if dx < self._cell_size and dy < self._cell_size:
                # self.get_logger().debug('Déplacement sous le seuil – grille inchangée.')
                return

        self._opponent_pos = (opp_x, opp_y)
        self._grid = [row[:] for row in self._base_grid]
        cx_min, cy_min, cx_max, cy_max = _apply_opponent_zone(
            self._grid, opp_x, opp_y, self._cell_size, ROBOT_RADIUS_MM
        )
        # self.get_logger().debug(
        #     f'Zone interdite dynamique: cellules col=[{cx_min}..{cx_max}] '
        #     f'row=[{cy_min}..{cy_max}]  '
        #     f'({(cx_max-cx_min+1)*(cy_max-cy_min+1)} cellules marquées)'
        # )
        # self.get_logger().info(
        #     f'Zone dynamique mise à jour: robot adverse à ({opp_x:.0f}, {opp_y:.0f}) mm'
        # )

    def _on_path_request(self, msg: String) -> None:
        try:
            parts = msg.data.split(';')
            sx, sy, gx, gy = float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])
        except (ValueError, IndexError):
            # self.get_logger().warn(
            #     f"Format de requête invalide : '{msg.data}'  (attendu: sx;sy;gx;gy)"
            # )
            return

        # self.get_logger().info(
        #     f'Path request: start=({sx:.1f}, {sy:.1f})  goal=({gx:.1f}, {gy:.1f})'
        # )
        # self.get_logger().debug(
        #     f'État grille: adversaire connu={self._opponent_pos is not None}'
        #     + (f' à {self._opponent_pos}' if self._opponent_pos else '')
        # )

        path = a_star(self._grid, (sx, sy), (gx, gy), self._cell_size)

        if not path:
            # self.get_logger().warn(
            #     f'No path found from ({sx:.1f}, {sy:.1f}) to ({gx:.1f}, {gy:.1f})'
            # )
            self._publish_path([])
            return

        # self.get_logger().debug(f'A* brut: {len(path)} waypoints avant lissage')
        # path = smooth_path(path, self._grid, self._cell_size)
        # self.get_logger().info(f'Path found: {len(path)} waypoints')
        # self.get_logger().debug(
        #     'Waypoints: ' + ' → '.join(f'({x:.0f},{y:.0f})' for x, y in path)
        # )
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
