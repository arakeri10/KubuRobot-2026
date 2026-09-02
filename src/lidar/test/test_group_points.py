"""Équivalence du groupement de points optimisé (Lidar.group_points) vs référence.

La référence reproduit l'ancienne implémentation (all/any + sqrt). L'optimisée
(une passe, distances au carré) doit produire exactement les mêmes centroïdes.
"""
import math
import random
import types

from lidar.lidar import Lidar


def _reference(points, threshold):
    groups = {}
    out = []
    dist = lambda a, b: math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)
    for i, pi in enumerate(points):
        if all(dist(pi, pj) >= threshold for g in groups.values() for pj in g):
            groups[i] = [pi]
        else:
            for g in groups.values():
                if any(dist(pi, pj) < threshold for pj in g):
                    g.append(pi)
                    break
    for g in groups.values():
        n = len(g)
        out.append((sum(p[0] for p in g)/n, sum(p[1] for p in g)/n, sum(p[2] for p in g)/n))
    return out


def _fake(threshold=100):
    return types.SimpleNamespace(threshold_point_grouping=threshold)


def test_two_clusters_grouped_identically():
    pts = [(0, 0, 10), (30, 0, 20), (1000, 1000, 30), (1040, 990, 40)]
    fake = _fake()
    assert Lidar.group_points(fake, pts) == _reference(pts, 100)


def test_random_scans_match_reference():
    rng = random.Random(42)
    fake = _fake()
    for _ in range(20):
        pts = [(rng.uniform(0, 2000), rng.uniform(0, 3000), rng.uniform(0, 360))
               for _ in range(rng.randint(0, 60))]
        assert Lidar.group_points(fake, pts) == _reference(pts, 100)


def test_empty_and_single():
    fake = _fake()
    assert Lidar.group_points(fake, []) == []
    assert Lidar.group_points(fake, [(5, 5, 90)]) == [(5, 5, 90)]
