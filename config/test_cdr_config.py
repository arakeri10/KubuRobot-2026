"""Tests du chargeur de config centrale (fusion DEFAULTS <- robot.yaml).

Lancer depuis la racine du workspace : pytest config/test_cdr_config.py
"""
import cdr_config
from cdr_config import DEFAULTS, load_config


def test_missing_file_returns_defaults():
    cfg = load_config("/nonexistent/robot.yaml")
    assert cfg == DEFAULTS


def test_partial_yaml_is_completed_by_defaults(tmp_path):
    # Un yaml incomplet (ex. repris d'une autre année) ne doit plus provoquer
    # de KeyError dans les nœuds : les clés absentes viennent de DEFAULTS.
    p = tmp_path / "robot.yaml"
    p.write_text("match:\n  duration_s: 90\n")
    cfg = load_config(str(p))
    assert cfg["match"]["duration_s"] == 90                      # surchargé
    assert cfg["match"]["time_back_to_zone_s"] == 7              # complété (sous-clé)
    assert cfg["lidar"]["threshold_detection_mm"] == 400         # complété (section)


def test_real_robot_yaml_covers_all_default_keys():
    cfg = load_config()
    def _keys(d, prefix=""):
        for k, v in d.items():
            yield f"{prefix}{k}"
            if isinstance(v, dict):
                yield from _keys(v, f"{prefix}{k}.")
    missing = [k for k in _keys(DEFAULTS) if "." not in k and k not in cfg]
    assert not missing, f"clés DEFAULTS absentes de la config chargée: {missing}"


def test_yaml_lists_override_entirely(tmp_path):
    p = tmp_path / "robot.yaml"
    p.write_text("back_to_zone:\n  blue:\n    - [1, 2]\n")
    cfg = load_config(str(p))
    assert cfg["back_to_zone"]["blue"] == [[1, 2]]               # liste remplacée
    assert cfg["back_to_zone"]["yellow"] == DEFAULTS["back_to_zone"]["yellow"]


def test_module_level_config_loaded():
    assert isinstance(cdr_config.CONFIG, dict)
    assert "match" in cdr_config.CONFIG
