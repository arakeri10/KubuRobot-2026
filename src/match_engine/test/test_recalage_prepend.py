"""Tests de l'auto-recalage début de match (MatchEngine._prepend_recalage).

Sans instancier le nœud ROS : faux `self` + on remplace le CONFIG du module.
"""
import types

import match_engine.engine as engine_mod
from match_engine.engine import MatchEngine
from match_engine.command import Command


def _fake_self(color=1, loaded=True, existing=None):
    logger = types.SimpleNamespace(info=lambda *a, **k: None,
                                   warning=lambda *a, **k: None,
                                   debug=lambda *a, **k: None)
    return types.SimpleNamespace(
        command_loaded=loaded, color=color,
        command_list=list(existing or []),
        current_command=None, last_sended_command="déjà envoyé",
        get_logger=lambda: logger,
    )


def _enc(lst):
    return [c.encode() for c in lst]


def test_recalage_prepended_when_enabled():
    old = engine_mod.CONFIG
    try:
        engine_mod.CONFIG = {"recalage": {"auto_at_start": True,
                                          "sequence": {"blue": ["W", "Y200"], "yellow": []}}}
        existing = [Command("C;X100;Y100")]
        fake = _fake_self(color=1, existing=existing)
        MatchEngine._prepend_recalage(fake)
        assert _enc(fake.command_list) == _enc([Command("W"), Command("Y200"), existing[0]])
        assert fake.current_command is fake.command_list[0]
        assert fake.last_sended_command is None
    finally:
        engine_mod.CONFIG = old


def test_recalage_skipped_when_disabled():
    old = engine_mod.CONFIG
    try:
        engine_mod.CONFIG = {"recalage": {"auto_at_start": False, "sequence": {"blue": ["W"]}}}
        fake = _fake_self(color=1, existing=[Command("C;X100;Y100")])
        before = _enc(fake.command_list)
        MatchEngine._prepend_recalage(fake)
        assert _enc(fake.command_list) == before
    finally:
        engine_mod.CONFIG = old


def test_recalage_color_selection_and_requires_loaded():
    old = engine_mod.CONFIG
    try:
        engine_mod.CONFIG = {"recalage": {"auto_at_start": True,
                                          "sequence": {"blue": ["W"], "yellow": ["OR-90", "W"]}}}
        # Jaune -> séquence yellow
        fake = _fake_self(color=2, existing=[])
        MatchEngine._prepend_recalage(fake)
        assert _enc(fake.command_list) == _enc([Command("OR-90"), Command("W")])
        # command_loaded == False -> aucune insertion
        fake2 = _fake_self(color=1, loaded=False, existing=[Command("C;X100;Y100")])
        before = _enc(fake2.command_list)
        MatchEngine._prepend_recalage(fake2)
        assert _enc(fake2.command_list) == before
    finally:
        engine_mod.CONFIG = old
