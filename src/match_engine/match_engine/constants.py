"""Constantes partagées (couche commune match_engine), indépendantes de ROS/matériel.

Importables par n'importe quel paquet. cmd_txt/constants.py re-exporte ces noms
(shim de compatibilité) et y ajoute TXT_DIR (relatif aux ressources du paquet cmd_txt).
"""
try:
    from cdr_config import CONFIG as _CONFIG
except ImportError:
    _CONFIG = None   # config/ hors du PYTHONPATH (lancement hors scripts) -> fallbacks littéraux

# États possibles de la tirette :
#   -1 : zone non sélectionnée
#    0 : zone sélectionnée, en attente du début du match
#    1 : match démarré
# Toute autre valeur (ex. 2) est un signal d'arrêt global.
PROGRAM_TIRETTE = (-1, 0, 1)

# Couleurs de kaplas par zone (donnée d'année). Source : config/robot.yaml
# (zone_possible). Fallback littéral si config/ hors PYTHONPATH.
#   1 : kapla bleu, 2 : kapla jaune, 3 : inconnu
ZONE_POSSIBLE = (_CONFIG or {}).get("zone_possible") or {
    "0": [1, 1, 2, 2], "1": [1, 2, 1, 2], "2": [2, 1, 1, 2],
    "3": [2, 2, 1, 1], "4": [2, 1, 2, 1], "5": [1, 2, 2, 1],
    "-1": [3, 3, 3, 3],
}
