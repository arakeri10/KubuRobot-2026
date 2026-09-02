"""Anti-régression du reroute sans requête A* (sim.log 01:28).

Un G converti par handle_lidar_obstacle (pas encore envoyé) était considéré comme
exécuté au même tick (path_request_pending retombé) -> réinjection du chemin PÉRIMÉ
sans jamais redemander à A*. Garde : pas de match tant que la requête de CE G n'est
pas partie (last_sended_command != current_command).
"""
import types

from match_engine.engine import MatchEngine
from match_engine.command import Command


def _fake(cmd, sent):
    return types.SimpleNamespace(
        current_command=cmd,
        last_sended_command=cmd if sent else None,
        path_request_pending=False,
    )


def test_fresh_reroute_g_does_not_match_before_send():
    g = Command("G;X462;Y1837")
    fake = _fake(g, sent=False)          # converti par le reroute, pas encore envoyé
    assert MatchEngine.is_path_response_matching(fake) is False


def test_sent_g_matches_when_response_arrived():
    g = Command("G;X462;Y1837")
    fake = _fake(g, sent=True)           # envoyé, et pending retombé = réponse reçue
    assert MatchEngine.is_path_response_matching(fake) is True


def test_sent_g_waits_while_pending():
    g = Command("G;X462;Y1837")
    fake = _fake(g, sent=True)
    fake.path_request_pending = True     # réponse pas encore arrivée
    assert MatchEngine.is_path_response_matching(fake) is False
