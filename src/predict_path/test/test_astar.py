"""Tests unitaires du pathfinding A* (module pur predict_path.astar).

Couvre : construction de grille (zones + gonflement + priorité interdit), conversions
monde<->cellule, A* (chemin direct, contournement, absence de chemin, départ/arrivée
dans la marge gonflée), lissage LOS et suppression des points colinéaires.
"""
from predict_path.astar import (
    CELL_FREE, CELL_RESTRICTED, CELL_FORBIDDEN,
    build_grid, world_to_cell, cell_to_world,
    a_star, smooth_path, remove_collinear,
)


def _empty_grid(n=10, cs=100):
    return build_grid(n * cs, n * cs, cs, forbidden_zones=[], restricted_zones=[])


def _cell_of(x, y, grid, cs=100):
    r, c = world_to_cell(x, y, cs, len(grid), len(grid[0]))
    return grid[r][c]


# ── build_grid ──────────────────────────────────────────────────────────────
def test_build_grid_marks_zones():
    grid = build_grid(1000, 1000, 100,
                      forbidden_zones=[(500, 500, 600, 600)],
                      restricted_zones=[(0, 0, 100, 100)])
    assert len(grid) == 10 and len(grid[0]) == 10
    assert grid[5][5] == CELL_FORBIDDEN
    assert grid[0][0] == CELL_RESTRICTED
    assert grid[9][9] == CELL_FREE


def test_build_grid_robot_radius_inflates_obstacle():
    base = build_grid(1000, 1000, 100, [(500, 500, 500, 500)], [])
    inflated = build_grid(1000, 1000, 100, [(500, 500, 500, 500)], [], robot_radius=100)
    assert base[4][4] == CELL_FREE
    assert inflated[4][4] == CELL_FORBIDDEN   # gonflé d'un rayon robot


def test_build_grid_forbidden_overwrites_restricted():
    grid = build_grid(1000, 1000, 100,
                      forbidden_zones=[(0, 0, 100, 100)],
                      restricted_zones=[(0, 0, 100, 100)])
    assert grid[0][0] == CELL_FORBIDDEN   # interdit prioritaire sur restreint


# ── conversions ──────────────────────────────────────────────────────────────
def test_world_to_cell_and_back():
    assert world_to_cell(250, 350, 100, 10, 10) == (3, 2)   # row=y//cs, col=x//cs
    assert cell_to_world(3, 2, 100) == (250.0, 350.0)       # centre de cellule


def test_world_to_cell_clamps_out_of_bounds():
    assert world_to_cell(99999, 99999, 100, 10, 10) == (9, 9)
    assert world_to_cell(-50, -50, 100, 10, 10) == (0, 0)


# ── a_star ───────────────────────────────────────────────────────────────────
def test_astar_straight_path_on_empty_grid():
    grid = _empty_grid()
    path = a_star(grid, (50, 50), (950, 950), 100)
    assert path[0] == (50.0, 50.0)
    assert path[-1] == (950.0, 950.0)
    assert all(_cell_of(x, y, grid) != CELL_FORBIDDEN for x, y in path)


def test_astar_same_cell_returns_endpoints():
    grid = _empty_grid()
    assert a_star(grid, (50, 50), (60, 60), 100) == [(50, 50), (60, 60)]


def test_astar_goes_around_obstacle():
    # Mur vertical x∈[400,500], y∈[0,800] : passage uniquement par le bas (y≈950).
    grid = build_grid(1000, 1000, 100, forbidden_zones=[(400, 500, 500, 800)],
                      restricted_zones=[])
    # (le mur réel couvre cols 4-5 ; on le pose haut pour laisser la rangée du bas libre)
    grid = build_grid(1000, 1000, 100, forbidden_zones=[(400, 0, 500, 800)],
                      restricted_zones=[])
    path = a_star(grid, (50, 450), (950, 450), 100)
    assert path, "un chemin doit exister par le bas"
    assert path[0] == (50.0, 450.0) and path[-1] == (950.0, 450.0)
    assert all(_cell_of(x, y, grid) != CELL_FORBIDDEN for x, y in path)
    assert any(y > 800 for _, y in path), "le chemin doit contourner par le bas"


def test_astar_no_path_returns_empty():
    # Mur pleine hauteur : aucune traversée gauche->droite possible.
    grid = build_grid(1000, 1000, 100, forbidden_zones=[(400, 0, 500, 1000)],
                      restricted_zones=[])
    assert a_star(grid, (50, 450), (950, 450), 100) == []


def test_astar_start_in_inflated_zone_uses_nearest_free():
    # Départ dans une cellule interdite -> A* repart de la cellule libre la plus proche.
    grid = build_grid(1000, 1000, 100, forbidden_zones=[(0, 0, 100, 100)],
                      restricted_zones=[])
    assert grid[0][0] == CELL_FORBIDDEN
    path = a_star(grid, (50, 50), (950, 950), 100)
    assert path and path[-1] == (950.0, 950.0)


def test_astar_avoids_restricted_when_free_detour_exists():
    # Zone restreinte (coût 100) barrant la ligne directe, contournable librement.
    grid = build_grid(1000, 1000, 100, forbidden_zones=[],
                      restricted_zones=[(400, 0, 500, 800)])
    path = a_star(grid, (50, 450), (950, 450), 100)
    assert path
    assert all(_cell_of(x, y, grid) != CELL_RESTRICTED for x, y in path)


# ── lissage / colinéarité ────────────────────────────────────────────────────
def test_smooth_path_collapses_clear_line():
    grid = _empty_grid()
    path = [(50, 50), (150, 150), (250, 250), (950, 950)]
    assert smooth_path(path, grid, 100) == [(50, 50), (950, 950)]


def test_remove_collinear_keeps_corners_drops_midpoints():
    path = [(0, 0), (100, 0), (200, 0), (200, 100)]
    assert remove_collinear(path) == [(0, 0), (200, 0), (200, 100)]
