"""Tests pause/reprise côté moteur (MatchEngine.handle_pause / match_loop)."""
import types

from match_engine.engine import MatchEngine


def test_handle_pause_toggles_flag():
    logger = types.SimpleNamespace(info=lambda *a, **k: None)
    fake = types.SimpleNamespace(paused=False, get_logger=lambda: logger)
    MatchEngine.handle_pause(fake, types.SimpleNamespace(data=1))
    assert fake.paused is True
    MatchEngine.handle_pause(fake, types.SimpleNamespace(data=0))
    assert fake.paused is False


def test_match_loop_paused_does_nothing():
    called = []
    fake = types.SimpleNamespace(
        paused=True, _delay_until=None,
        handle_lidar_obstacle=lambda: called.append('lidar'),
        next_command=lambda: called.append('next'),
        send_command=lambda: called.append('send'),
        is_time_back_to_zone=lambda: called.append('btz') or False,
    )
    MatchEngine.match_loop(fake)
    assert called == []          # en pause : aucune action de la stratégie


def test_match_loop_runs_when_not_paused():
    called = []
    fake = types.SimpleNamespace(
        paused=False, _delay_until=None,
        handle_lidar_obstacle=lambda: called.append('lidar'),
        next_command=lambda: called.append('next'),
        send_command=lambda: called.append('send'),
        is_time_back_to_zone=lambda: False,
    )
    MatchEngine.match_loop(fake)
    assert called == ['lidar', 'next', 'send']
