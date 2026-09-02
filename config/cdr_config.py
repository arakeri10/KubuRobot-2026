"""Chargement de la configuration centrale du robot CDR2026.

Indépendant de ROS et de tout nœud : ce dossier `config/` vit à la racine du
workspace (pas dans un package). Le futur nœud « cerveau » (orchestrant les
stratégies cmd_txt séquentielle et cmd_auto/arbre de décision) comme les nœuds
existants chargent ces réglages via :

    from cdr_config import CONFIG          # si config/ est sur le PYTHONPATH

Pour rendre `cdr_config` importable, les scripts de lancement ajoutent ce dossier
au PYTHONPATH. À défaut de PyYAML ou du fichier YAML, on retombe sur DEFAULTS
(le robot reste fonctionnel). robot.yaml fait foi ; DEFAULTS n'est qu'un secours.
"""
import os

DEFAULTS = {
    "match": {"duration_s": 100, "time_back_to_zone_s": 7},
    "table": {"width_mm": 2000, "length_mm": 3000},
    "robot": {"entrax_mm": 306, "chassis_width_mm": 220,
              "chassis_length_mm": 330, "zone_clearance_mm": 15},
    "lidar": {"threshold_detection_mm": 400, "fov_deg": 60},
    "speed": {"ms_presets_mmps": {0: 300, 1: 700, 2: 1100}},
    "back_to_zone": {
        "blue": [[500, 2450], [1850, 2750]],
        "yellow": [[500, 450], [1850, 250]],
    },
    "zone_possible": {
        "0": [1, 1, 2, 2], "1": [1, 2, 1, 2], "2": [2, 1, 1, 2],
        "3": [2, 2, 1, 1], "4": [2, 1, 2, 1], "5": [1, 2, 2, 1],
        "-1": [3, 3, 3, 3],
    },
    "zones": [],        # zones de récupération (source: robot.yaml ; vide en secours)
    "zones_depot": [],  # zones de dépôt (source: robot.yaml ; vide en secours)
    "recalage": {"auto_at_start": False, "sequence": {"blue": [], "yellow": []}},
}

_YAML_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "robot.yaml")


def _deep_merge(base: dict, override: dict) -> dict:
    """Fusion récursive : les clés du YAML écrasent DEFAULTS, sans perdre les
    clés absentes du YAML. Sans cette fusion, un robot.yaml incomplet (clé
    supprimée, yaml d'une autre année) faisait crasher les nœuds en KeyError
    à l'import — le secours DEFAULTS ne couvrait que l'absence totale du fichier."""
    out = dict(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _deep_merge(out[key], value)
        else:
            out[key] = value
    return out


def load_config(path=_YAML_PATH):
    """Retourne la config (DEFAULTS complétés par le YAML si disponible). Ne lève jamais."""
    try:
        import yaml
        with open(path, "r") as f:
            data = yaml.safe_load(f)
        return _deep_merge(DEFAULTS, data) if isinstance(data, dict) else dict(DEFAULTS)
    except Exception:
        return dict(DEFAULTS)


CONFIG = load_config()
