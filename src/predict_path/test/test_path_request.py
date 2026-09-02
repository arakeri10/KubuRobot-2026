"""Gestion d'erreur de la requête de chemin (predict_path._on_path_request).

Sans instancier le nœud ROS (faux `self`), on vérifie qu'une requête malformée
ne crashe pas ET publie un chemin vide (pour ne pas laisser le demandeur en attente),
et qu'une requête valide publie bien un chemin.
"""
import types

from predict_path.predict_path import PredictPath
from predict_path.astar import build_grid


def _fake_self():
    logger = types.SimpleNamespace(warn=lambda *a, **k: None,
                                   info=lambda *a, **k: None,
                                   debug=lambda *a, **k: None)
    published = []
    fake = types.SimpleNamespace(
        _grid=build_grid(1000, 1000, 100, [], []),
        _cell_size=100,
        get_logger=lambda: logger,
        _publish_path=lambda path: published.append(path),
    )
    return fake, published


def _msg(data):
    return types.SimpleNamespace(data=data)


def test_malformed_request_publishes_empty_path():
    fake, published = _fake_self()
    for bad in ("garbage", "1;2;3", "a;b;c;d", ""):
        PredictPath._on_path_request(fake, _msg(bad))
    assert published == [[], [], [], []]   # un chemin vide par requête, aucun crash


def test_valid_request_publishes_a_path():
    fake, published = _fake_self()
    PredictPath._on_path_request(fake, _msg("50;50;950;950"))
    assert len(published) == 1
    path = published[0]
    assert path and path[0] == (50.0, 50.0) and path[-1] == (950.0, 950.0)
