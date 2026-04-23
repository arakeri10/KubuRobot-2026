import heapq
import math

CELL_FREE = 0
CELL_RESTRICTED = 1
CELL_FORBIDDEN = 2

COST_FREE = 1.0
COST_RESTRICTED = 10.0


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


def a_star(
    grid: list[list[int]],
    start: tuple[float, float],
    goal: tuple[float, float],
    cell_size: int,
) -> list[tuple[float, float]]:
    """
    8-directional A* on the cost grid.

    start / goal are world coordinates (x, y) in mm.
    Returns a list of (x, y) waypoints from start to goal,
    or an empty list if no path exists.
    """
    rows = len(grid)
    cols = len(grid[0]) if rows else 0

    sr, sc = world_to_cell(start[0], start[1], cell_size, rows, cols)
    gr, gc = world_to_cell(goal[0], goal[1], cell_size, rows, cols)

    if grid[sr][sc] == CELL_FORBIDDEN or grid[gr][gc] == CELL_FORBIDDEN:
        return []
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
    when the straight segment between two non-adjacent points crosses no forbidden cell.
    """
    if len(path) <= 2:
        return path

    rows = len(grid)
    cols = len(grid[0]) if rows else 0

    def _los(p1: tuple[float, float], p2: tuple[float, float]) -> bool:
        dx = p2[0] - p1[0]
        dy = p2[1] - p1[1]
        steps = max(int(math.sqrt(dx * dx + dy * dy) / cell_size * 2), 1)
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
