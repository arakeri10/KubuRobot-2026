import json
import math

import rclpy

# Compat logger rclpy <-> modules compilés (.so) : voir config/cdr_logging.py
try:
    from cdr_logging import patch_rclpy_logging
    patch_rclpy_logging()
except Exception:
    pass
from geometry_msgs.msg import Polygon
from rclpy.node import Node
from std_msgs.msg import String, Int8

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
        self._opponent_pos: list[tuple[float, float]] | None = None

        self._path_pub = self.create_publisher(String, 'path_response', 10)
        self.create_subscription(String, 'path_request', self._on_path_request, 10)
        self.create_subscription(Polygon, 'detected_robot', self._on_detected_robot, 10)
        self.create_subscription(Int8, 'tirette', self._on_tirette, 10)

        self._log_grid_stats()
        self.get_logger().info('Nœud predict_path prêt.')

    def _on_tirette(self, msg: Int8) -> None:
        if msg.data == 2:
            # Signal de fin/arrêt général : on coupe proprement ce nœud.
            self.get_logger().info("tirette=2 : arrêt propre de predict_path")
            rclpy.shutdown()

    def _on_detected_robot(self, msg: Polygon) -> None:
        # Un obstacle PAR point détecté (le nœud lidar publie un centroïde par
        # robot regroupé). L'ancien centroïde unique fusionnait les 2 robots
        # d'une équipe adverse en un obstacle fantôme à mi-chemin — là où il
        # n'y a personne — sans rien marquer là où ils sont vraiment.
        points = [(p.x, p.y) for p in msg.points]

        if not points:
            if self._opponent_pos is not None:
                self._grid = [row[:] for row in self._base_grid]
                self._opponent_pos = None
            return

        # Éviter une reconstruction si aucun robot n'a bougé d'une cellule.
        if self._opponent_pos is not None and len(points) == len(self._opponent_pos):
            if all(abs(x - ox) < self._cell_size and abs(y - oy) < self._cell_size
                   for (x, y), (ox, oy) in zip(points, self._opponent_pos)):
                return

        self._opponent_pos = points
        self._grid = [row[:] for row in self._base_grid]
        for opp_x, opp_y in points:
            _apply_opponent_zone(
                self._grid, opp_x, opp_y, self._cell_size, ROBOT_RADIUS_MM
            )

    def _on_path_request(self, msg: String) -> None:
        try:
            parts = msg.data.split(';')
            sx, sy, gx, gy = float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])
        except (ValueError, IndexError):
            self.get_logger().warn(
                f"Format de requête invalide : '{msg.data}' (attendu: sx;sy;gx;gy)")
            self._publish_path([])   # débloque le demandeur au lieu de le laisser en attente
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
            self.get_logger().warn(
                f'Aucun chemin trouvé de ({sx:.1f}, {sy:.1f}) à ({gx:.1f}, {gy:.1f})'
            )
            self._publish_path([])
            return

        # Lissage par ligne de vue : indispensable pour ne pas transformer
        # chaque cellule de la grille en une micro-commande C;X;Y moteur.
        path = smooth_path(path, self._grid, self._cell_size)
        self.get_logger().info(f'Chemin trouvé: {len(path)} waypoints')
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
            f'Grille {cols}x{rows}  |  '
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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
