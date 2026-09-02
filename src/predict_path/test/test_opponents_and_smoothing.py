"""Tests des corrections predict_path :

1. _on_detected_robot marque un obstacle PAR robot détecté (l'ancien centroïde
   unique fusionnait 2 robots adverses en un obstacle fantôme à mi-chemin).
2. smooth_path ne traverse jamais un FORBIDDEN, mais raccourcit BIEN au travers
   des RESTRICTED (franchissables) -> peu de waypoints (mouvement fluide).
"""
import math
import types

from predict_path.predict_path import PredictPath
from predict_path.astar import (
    CELL_FREE, CELL_FORBIDDEN,
    build_grid, a_star, smooth_path, world_to_cell,
)
from predict_path.zones_config import ROBOT_RADIUS_MM


def _pt(x, y):
    return types.SimpleNamespace(x=float(x), y=float(y))


def _fake_node(cell=25, w=2000, h=3000):
    base = build_grid(w, h, cell, [], [])
    return types.SimpleNamespace(
        _base_grid=base,
        _grid=[row[:] for row in base],
        _cell_size=cell,
        _opponent_pos=None,
    )


def _cell(fake, x, y):
    rows = len(fake._grid)
    cols = len(fake._grid[0])
    r, c = world_to_cell(x, y, fake._cell_size, rows, cols)
    return fake._grid[r][c]


def test_two_opponents_marked_separately_no_phantom_between():
    fake = _fake_node()
    msg = types.SimpleNamespace(points=[_pt(500, 500), _pt(1500, 2500)])
    PredictPath._on_detected_robot(fake, msg)
    assert _cell(fake, 500, 500) == CELL_FORBIDDEN      # robot 1 marqué
    assert _cell(fake, 1500, 2500) == CELL_FORBIDDEN    # robot 2 marqué
    # L'ancien centroïde (1000, 1500) marquait ici un obstacle fantôme.
    assert _cell(fake, 1000, 1500) == CELL_FREE


def test_no_rebuild_when_nobody_moved_a_cell():
    fake = _fake_node()
    msg = types.SimpleNamespace(points=[_pt(500, 500)])
    PredictPath._on_detected_robot(fake, msg)
    grid_ref = fake._grid
    PredictPath._on_detected_robot(
        fake, types.SimpleNamespace(points=[_pt(505, 495)]))   # < 1 cellule
    assert fake._grid is grid_ref                              # pas de reconstruction


def test_empty_points_restore_static_grid():
    fake = _fake_node()
    PredictPath._on_detected_robot(
        fake, types.SimpleNamespace(points=[_pt(500, 500)]))
    PredictPath._on_detected_robot(fake, types.SimpleNamespace(points=[]))
    assert fake._opponent_pos is None
    assert _cell(fake, 500, 500) == CELL_FREE


def test_smoothing_never_crosses_forbidden():
    # Bloc FORBIDDEN au milieu : le lissage doit le contourner (sécurité).
    cell = 25
    grid = build_grid(500, 500, cell, [(200, 150, 300, 350)], [], robot_radius=0)
    path = a_star(grid, (50, 250), (450, 250), cell)
    assert path, "l'A* doit trouver un chemin"
    smoothed = smooth_path(path, grid, cell)
    rows, cols = len(grid), len(grid[0])
    for (x1, y1), (x2, y2) in zip(smoothed, smoothed[1:]):
        steps = max(int(math.hypot(x2 - x1, y2 - y1)), 1)   # 1 mm
        for i in range(steps + 1):
            t = i / steps
            r, c = world_to_cell(x1 + t * (x2 - x1), y1 + t * (y2 - y1),
                                 cell, rows, cols)
            assert grid[r][c] != CELL_FORBIDDEN, "le lissage traverse un obstacle"


def test_smoothing_reduces_waypoints_through_restricted():
    # Les zones RESTRICTED sont franchissables : le lissage DOIT raccourcir au
    # travers (sinon mouvement haché, 93 waypoints sur 93 vus en match réel).
    cell = 25
    grid = build_grid(500, 500, cell, [], [(200, 0, 300, 500)], robot_radius=0)
    path = a_star(grid, (50, 250), (450, 250), cell)
    smoothed = smooth_path(path, grid, cell)
    assert len(smoothed) <= 3, f"lissage insuffisant: {len(smoothed)} waypoints"
