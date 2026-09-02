"""Test du réglage à chaud du lidar (Lidar.handle_config, topic lidar_config)."""
import types

from lidar.lidar import Lidar


def _fake(dist=400, fov=60):
    logger = types.SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None)
    return types.SimpleNamespace(threshold_detection_distance=dist, fov_deg=fov,
                                 get_logger=lambda: logger)


def _msg(data):
    return types.SimpleNamespace(data=data)


def test_valid_config_updates_values():
    fake = _fake()
    Lidar.handle_config(fake, _msg("550;45"))
    assert fake.threshold_detection_distance == 550
    assert fake.fov_deg == 45


def test_malformed_config_keeps_values():
    fake = _fake(dist=400, fov=60)
    for bad in ("garbage", "100", "a;b", ""):
        Lidar.handle_config(fake, _msg(bad))
    assert fake.threshold_detection_distance == 400
    assert fake.fov_deg == 60
