"""Anti-régression de la boucle infinie de reroute A* (vue dans launch/sim.log).

Scénario du bug : adversaire détecté en continu -> le 1er waypoint C injecté par A*
re-déclenchait handle_lidar_obstacle à chaque tick (reroute vers un waypoint
intermédiaire, robot bloqué). Fix : waypoints tagués `from_astar` + cooldown 2 s.
"""
import json
import time
import types

from match_engine.engine import MatchEngine
from match_engine.command import Command


def _pt():
    return types.SimpleNamespace(points=[object()])   # adversaire détecté


def _fake(cmd, *, reroute_done=False, cooldown_until=0.0):
    logger = types.SimpleNamespace(info=lambda *a, **k: None,
                                   warn=lambda *a, **k: None,
                                   error=lambda *a, **k: None)
    return types.SimpleNamespace(
        current_command=cmd, command_list=[cmd],
        detected_robot=_pt(), _lidar_reroute_done=reroute_done,
        _reroute_cooldown_until=cooldown_until,
        last_sended_command="x", get_logger=lambda: logger,
    )


def test_plain_move_still_reroutes():
    fake = _fake(Command("C;X400;Y430"))
    MatchEngine.handle_lidar_obstacle(fake)
    assert fake.current_command.encode() == Command("G;X400;Y430").encode()
    assert fake._lidar_reroute_done is True


def test_astar_waypoint_does_not_retrigger_during_cooldown():
    wp = Command("C;X1162;Y2587")
    wp.from_astar = True
    fake = _fake(wp, cooldown_until=time.monotonic() + 2.0)
    MatchEngine.handle_lidar_obstacle(fake)
    # Pas de conversion en G : la boucle du log est cassée.
    assert fake.current_command is wp
    assert fake._lidar_reroute_done is False


def test_astar_waypoint_can_reroute_after_cooldown():
    wp = Command("C;X1162;Y2587")
    wp.from_astar = True
    fake = _fake(wp, cooldown_until=time.monotonic() - 0.1)   # cooldown expiré
    MatchEngine.handle_lidar_obstacle(fake)
    assert fake.current_command.encode() == Command("G;X1162;Y2587").encode()


def test_reroute_targets_final_destination_not_micro_waypoint():
    # Bug sim.log : obstacle pendant le suivi d'un chemin A* -> on reroutait vers
    # le waypoint courant (25 mm devant) au lieu de la destination finale. Ici la
    # série A* est wp1->wp2->wp3 (dest) suivie d'une commande de stratégie (OR).
    wp1 = Command("C;X912;Y462"); wp1.from_astar = True   # courant
    wp2 = Command("C;X800;Y462"); wp2.from_astar = True
    wp3 = Command("C;X700;Y462"); wp3.from_astar = True   # vraie destination
    orient = Command("OR90")                              # suite de la stratégie
    logger = types.SimpleNamespace(info=lambda *a, **k: None)
    fake = types.SimpleNamespace(
        current_command=wp1, command_list=[wp1, wp2, wp3, orient],
        detected_robot=_pt(), _lidar_reroute_done=False,
        _reroute_cooldown_until=time.monotonic() - 0.1,
        last_sended_command="x", get_logger=lambda: logger,
    )
    MatchEngine.handle_lidar_obstacle(fake)
    # On vise la destination finale (700,462), pas le micro-waypoint (912).
    assert fake.current_command.encode() == Command("G;X700;Y462").encode()
    # Les 3 waypoints A* périmés sont jetés ; la stratégie (OR) est conservée.
    assert fake.command_list[0] is fake.current_command
    assert fake.command_list[1] is orient
    assert len(fake.command_list) == 2


def _inject_fake(retries, command_list):
    logger = types.SimpleNamespace(info=lambda *a, **k: None,
                                   warn=lambda *a, **k: None,
                                   error=lambda *a, **k: None)
    return types.SimpleNamespace(
        last_path_response="[]", command_list=command_list,
        _path_retries=retries, MAX_PATH_RETRIES=4, PATH_RETRY_DELAY_S=1.5,
        _last_path_goal=(700, 462), _reroute_cooldown_until=0.0,
        get_logger=lambda: logger,
    )


def test_unreachable_target_retries_before_giving_up():
    # Cible bloquée : on ne lâche pas la zone sec, on ré-injecte la même cible
    # (G) avec une attente, en conservant la suite de l'objectif (OR).
    fake = _inject_fake(0, [Command("OR90")])
    before = time.monotonic()
    MatchEngine.inject_path_waypoints(fake)
    assert fake._path_retries == 1
    assert fake.command_list[0].encode() == Command("G;X700;Y462").encode()
    assert fake.command_list[0].retry_after >= before + 1.4   # patiente avant de re-demander
    assert fake.command_list[1].encode() == Command("OR90").encode()


def test_unreachable_target_gives_up_after_max_retries():
    fake = _inject_fake(4, [Command("OR90")])   # déjà au max
    MatchEngine.inject_path_waypoints(fake)
    assert fake._path_retries == 0                       # compteur remis à zéro
    assert len(fake.command_list) == 1                   # aucun G ré-injecté
    assert fake.command_list[0].encode() == Command("OR90").encode()  # on passe à la suite


def test_inject_tags_waypoints_and_arms_cooldown():
    logger = types.SimpleNamespace(info=lambda *a, **k: None,
                                   warn=lambda *a, **k: None,
                                   error=lambda *a, **k: None)
    path = json.dumps([{"x": 0, "y": 0}, {"x": 100, "y": 200}, {"x": 400, "y": 430}])
    fake = types.SimpleNamespace(last_path_response=path, command_list=[],
                                 _reroute_cooldown_until=0.0, get_logger=lambda: logger)
    before = time.monotonic()
    MatchEngine.inject_path_waypoints(fake)
    assert len(fake.command_list) == 2
    assert all(getattr(c, 'from_astar', False) for c in fake.command_list)
    assert fake._reroute_cooldown_until >= before + 1.9
