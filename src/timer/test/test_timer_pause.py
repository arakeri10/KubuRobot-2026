"""Test pause/reprise côté timer (Timer.handle_pause gèle / relance l'horloge)."""
import types

from timer.timer import Timer


def _fake(tirette=1):
    logger = types.SimpleNamespace(info=lambda *a, **k: None)
    calls = []
    fake = types.SimpleNamespace(
        tirette=tirette, get_logger=lambda: logger,
        stop_countdown=lambda: calls.append('stop'),
        start_countdown=lambda: calls.append('start'),
    )
    return fake, calls


def test_pause_freezes_then_resume_restarts_in_match():
    fake, calls = _fake(tirette=1)
    Timer.handle_pause(fake, types.SimpleNamespace(data=1))   # pause -> stop
    Timer.handle_pause(fake, types.SimpleNamespace(data=0))   # reprise (match en cours) -> start
    assert calls == ['stop', 'start']


def test_resume_outside_match_does_not_restart():
    fake, calls = _fake(tirette=0)
    Timer.handle_pause(fake, types.SimpleNamespace(data=0))   # reprise hors match -> rien
    assert calls == []
