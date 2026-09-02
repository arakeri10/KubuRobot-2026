"""Shim de compatibilité : Command vit désormais dans match_engine.command.

Conservé pour ne pas casser `from cmd_txt.Command import ...` des autres nœuds
(communication, lidar, match_sim, tests…). Voir match_engine (cœur partagé).
"""
from match_engine.command import *  # noqa: F401,F403
