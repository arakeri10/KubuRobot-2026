import heapq
import math
from collections import deque

CELL_FREE = 0
CELL_RESTRICTED = 1
CELL_FORBIDDEN = 2

COST_FREE = 1.0
COST_RESTRICTED = 100.0


def build_grid(
    field_width: int,
    field_height: int,
    cell_size: int,
    forbidden_zones: list[tuple[int, int, int, int]],
    restricted_zones: list[tuple[int, int, int, int]],
    robot_radius: int = 0,
) -> list[list[int]]:
    """
    Build a 2D cost grid from zone rectangles.

    Coordinate convention: X = width (0..field_width), Y = length (0..field_height).
    grid[row][col] → row = y // cell_size, col = x // cell_size.

    Each zone is (x_min, y_min, x_max, y_max) in mm.
    Zones are inflated by robot_radius so the robot centre never enters obstacles.
    Restricted zones are written first; forbidden zones overwrite them.
    """
    cols = math.ceil(field_width / cell_size)
    rows = math.ceil(field_height / cell_size)
    grid: list[list[int]] = [[CELL_FREE] * cols for _ in range(rows)]

    def _mark(zones: list[tuple[int, int, int, int]], cell_type: int) -> None:
        for x_min, y_min, x_max, y_max in zones:
            cx_min = max(0, int((x_min - robot_radius) / cell_size))
            cy_min = max(0, int((y_min - robot_radius) / cell_size))
            cx_max = min(cols - 1, math.ceil((x_max + robot_radius) / cell_size))
            cy_max = min(rows - 1, math.ceil((y_max + robot_radius) / cell_size))
            for r in range(cy_min, cy_max + 1):
                for c in range(cx_min, cx_max + 1):
                    if cell_type == CELL_FORBIDDEN or grid[r][c] != CELL_FORBIDDEN:
                        grid[r][c] = cell_type

    _mark(restricted_zones, CELL_RESTRICTED)
    _mark(forbidden_zones, CELL_FORBIDDEN)
    return grid


def world_to_cell(
    x: float, y: float, cell_size: int, rows: int, cols: int
) -> tuple[int, int]:
    col = max(0, min(cols - 1, int(x / cell_size)))
    row = max(0, min(rows - 1, int(y / cell_size)))
    return row, col


def cell_to_world(row: int, col: int, cell_size: int) -> tuple[float, float]:
    return (col + 0.5) * cell_size, (row + 0.5) * cell_size


def _nearest_free_cell(
    grid: list[list[int]], row: int, col: int
) -> tuple[int, int] | None:
    """
    BFS depuis (row, col) pour trouver la cellule libre la plus proche.
    Utilisé quand le départ ou l'arrivée tombe dans la marge d'inflation
    d'une zone interdite (le robot y est physiquement valide, mais la
    cellule est marquée FORBIDDEN à cause du gonflement des obstacles).
    """
    rows = len(grid)
    cols = len(grid[0]) if rows else 0
    if grid[row][col] != CELL_FORBIDDEN:
        return row, col

    visited: set[tuple[int, int]] = {(row, col)}
    queue: deque[tuple[int, int]] = deque([(row, col)])
    DIRS = ((-1, 0), (1, 0), (0, -1), (0, 1),
            (-1, -1), (-1, 1), (1, -1), (1, 1))

    while queue:
        r, c = queue.popleft()
        for dr, dc in DIRS:
            nr, nc = r + dr, c + dc
            if (nr, nc) not in visited and 0 <= nr < rows and 0 <= nc < cols:
                visited.add((nr, nc))
                if grid[nr][nc] != CELL_FORBIDDEN:
                    return nr, nc
                queue.append((nr, nc))
    return None


def a_star(
    grid: list[list[int]],
    start: tuple[float, float],
    goal: tuple[float, float],
    cell_size: int,
) -> list[tuple[float, float]]:
    """
    8-directional A* on the cost grid.

    start / goal are world coordinates (x, y) in mm.
    Si le départ ou l'arrivée tombent dans la marge d'inflation d'un obstacle
    (cellule FORBIDDEN), la cellule libre la plus proche est utilisée à la place.
    Returns a list of (x, y) waypoints from start to goal,
    or an empty list if no path exists.
    """
    rows = len(grid)
    cols = len(grid[0]) if rows else 0

    sr, sc = world_to_cell(start[0], start[1], cell_size, rows, cols)
    gr, gc = world_to_cell(goal[0], goal[1], cell_size, rows, cols)

    # Si départ ou arrivée dans une cellule interdite → cellule libre la plus proche
    if grid[sr][sc] == CELL_FORBIDDEN:
        result = _nearest_free_cell(grid, sr, sc)
        if result is None:
            return []
        sr, sc = result

    if grid[gr][gc] == CELL_FORBIDDEN:
        result = _nearest_free_cell(grid, gr, gc)
        if result is None:
            return []
        gr, gc = result

    if (sr, sc) == (gr, gc):
        return [start, goal]

    SQRT2 = math.sqrt(2)
    MOVES = (
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2),
    )

    INF = math.inf
    g_cost: dict[tuple[int, int], float] = {(sr, sc): 0.0}
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    heap: list[tuple[float, float, int, int]] = []
    heapq.heappush(heap, (0.0, 0.0, sr, sc))

    def _h(r: int, c: int) -> float:
        return math.sqrt((r - gr) ** 2 + (c - gc) ** 2)

    while heap:
        _, g, r, c = heapq.heappop(heap)

        if (r, c) == (gr, gc):
            path: list[tuple[float, float]] = []
            node = (r, c)
            while node in came_from:
                path.append(cell_to_world(node[0], node[1], cell_size))
                node = came_from[node]
            path.append(cell_to_world(node[0], node[1], cell_size))
            path.reverse()
            return path

        if g > g_cost.get((r, c), INF):
            continue

        for dr, dc, base_cost in MOVES:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < rows and 0 <= nc < cols):
                continue
            cell_type = grid[nr][nc]
            if cell_type == CELL_FORBIDDEN:
                continue

            multiplier = COST_RESTRICTED if cell_type == CELL_RESTRICTED else COST_FREE
            new_g = g + base_cost * multiplier

            if new_g < g_cost.get((nr, nc), INF):
                g_cost[(nr, nc)] = new_g
                heapq.heappush(heap, (new_g + _h(nr, nc), new_g, nr, nc))
                came_from[(nr, nc)] = (r, c)

    return []


def smooth_path(
    path: list[tuple[float, float]],
    grid: list[list[int]],
    cell_size: int,
) -> list[tuple[float, float]]:
    """
    Line-of-sight path simplification: removes redundant intermediate waypoints
    when the straight segment between two non-adjacent points crosses no
    FORBIDDEN cell.

    On ne bloque QUE le FORBIDDEN : les zones RESTRICTED sont franchissables
    (juste pénalisées) et le terrain en est truffé. Les bloquer empêchait le
    lissage de raccourcir quoi que ce soit (mesuré : 93 waypoints sur 93 en
    match -> mouvement haché). Le robot peut légalement couper un coin de zone
    pénalisée ; ce qui compte c'est de ne jamais traverser un obstacle FORBIDDEN.
    """
    if len(path) <= 2:
        return path

    rows = len(grid)
    cols = len(grid[0]) if rows else 0

    def _los(p1: tuple[float, float], p2: tuple[float, float]) -> bool:
        # Échantillonnage fin (4 points par cellule). Une zone FORBIDDEN fait au
        # moins ~8 cellules de large (gonflée du rayon robot), donc un pas de
        # cell_size/4 ne peut pas l'enjamber. Plus simple et plus sûr que le
        # DDA exact (qui ratait ~1 cellule de coin sur des trajets quasi-axiaux).
        dx = p2[0] - p1[0]
        dy = p2[1] - p1[1]
        steps = max(int(math.hypot(dx, dy) / cell_size * 4), 1)
        for i in range(steps + 1):
            t = i / steps
            r, c = world_to_cell(
                p1[0] + t * dx, p1[1] + t * dy, cell_size, rows, cols
            )
            if grid[r][c] == CELL_FORBIDDEN:
                return False
        return True

    smoothed = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not _los(path[i], path[j]):
            j -= 1
        smoothed.append(path[j])
        i = j

    return smoothed


def remove_collinear(
    path: list[tuple[float, float]],
    epsilon_mm: float = 1.0,
) -> list[tuple[float, float]]:
    """
    Supprime les waypoints intermédiaires alignés sur une même droite.
    Pour chaque triplet (dernier point gardé, point courant, point suivant),
    on calcule la distance perpendiculaire du point courant à la droite
    formée par ses deux voisins. Si elle est inférieure à epsilon_mm,
    le point est redondant et retiré.
    Seul le dernier point d'une séquence colinéaire est conservé.
    """
    if len(path) <= 2:
        return path

    result = [path[0]]
    for i in range(1, len(path) - 1):
        ax, ay = result[-1]
        bx, by = path[i]
        cx, cy = path[i + 1]
        # Distance perpendiculaire de B à la droite (A → C)
        cross = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
        ac = math.sqrt((cx - ax) ** 2 + (cy - ay) ** 2)
        perp = abs(cross) / ac if ac > 0 else 0.0
        if perp > epsilon_mm:
            result.append(path[i])

    result.append(path[-1])
    return result
