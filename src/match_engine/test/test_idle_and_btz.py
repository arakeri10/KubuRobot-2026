"""Anti-régression des 2 bugs du sim.log du 2026-06-11 (cmd_auto inerte + MS2 spam).

1. back_to_zone : time==time_back_to_zone vrai pendant 1 s -> doit être one-shot.
2. cmd_auto idle en match (plan initial vide, time inconnu au chargement) -> re-décide.
"""
import types

from match_engine.engine import MatchEngine
from cmd_auto.cmd_auto import cmd_auto
from match_engine.command import Command


def _engine_fake(btz_done=False):
    calls = []
    return types.SimpleNamespace(
        paused=False, _delay_until=None,
        handle_lidar_obstacle=lambda: None,
        next_command=lambda: None, send_command=lambda: None,
        is_time_back_to_zone=lambda: True,
        _back_to_zone_done=btz_done,
        back_to_zone=lambda: calls.append('btz'),
    ), calls


def test_back_to_zone_is_one_shot():
    fake, calls = _engine_fake()
    MatchEngine.match_loop(fake)   # time==7, 1er tick -> déclenche
    MatchEngine.match_loop(fake)   # ticks suivants de la même seconde -> non
    MatchEngine.match_loop(fake)
    assert calls == ['btz']
    assert fake._back_to_zone_done is True


def _auto_fake(decide):
    # Vraie instance (sans __init__) : nécessaire pour le super() de cmd_auto.match_loop.
    obj = object.__new__(cmd_auto)
    logger = types.SimpleNamespace(info=lambda *a, **k: None)
    obj.current_command = None
    obj.command_list = []
    obj.paused = False
    obj._delay_until = None
    obj.last_sended_command = "x"
    obj.get_logger = lambda: logger
    obj.handle_lidar_obstacle = lambda: None
    obj.next_command = lambda: None
    obj.send_command = lambda: None
    obj.is_time_back_to_zone = lambda: False
    obj._back_to_zone_done = False
    obj.back_to_zone = lambda: None
    obj._decide_into_list = decide
    return obj


def test_cmd_auto_redecides_when_idle_in_match():
    cmd = Command("C;X100;Y100")
    obj = _auto_fake(lambda: obj.command_list.append(cmd) or True)
    obj.match_loop()
    assert obj.current_command is cmd          # le plan vide a été re-décidé
    assert obj.last_sended_command is None


def test_cmd_auto_idle_but_nothing_to_decide_stays_idle():
    obj = _auto_fake(lambda: False)
    obj.match_loop()
    assert obj.current_command is None
