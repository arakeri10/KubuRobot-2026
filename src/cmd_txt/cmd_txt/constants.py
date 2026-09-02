"""Shim de compatibilité : les constantes partagées vivent dans match_engine.constants.

Conservé pour ne pas casser `from cmd_txt.constants import ...` (timer, lidar, ihm,
cmd_txt…). TXT_DIR pointe désormais vers config/txt à la racine du workspace.
"""
import os

from match_engine.constants import PROGRAM_TIRETTE, ZONE_POSSIBLE  # noqa: F401 (ré-export)

# Fichiers texte (zones, Dynamixel, PID) déplacés dans config/txt à la racine du
# workspace, pour être livrés hors de src/ (déploiement : copier install/ + config/).
# On localise config/ via le module cdr_config (ajouté au PYTHONPATH par les scripts
# de lancement). Fallback : ancien emplacement embarqué (dev sans config/ sur le path).
try:
    import cdr_config
    TXT_DIR = os.path.join(os.path.dirname(os.path.abspath(cdr_config.__file__)), "txt")
except Exception:
    TXT_DIR = os.path.join(os.path.dirname(__file__), "txt")
