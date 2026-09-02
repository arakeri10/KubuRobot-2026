"""Test du recalage mid-match à la demande de cmd_auto (handle_recalage_request).

Faux `self` + injection du CONFIG du module : une demande insère la séquence de
recalage de la couleur en tête de la command_list (la stratégie reprend ensuite).
"""
import types

import cmd_auto.cmd_auto as node_mod
from cmd_auto.cmd_auto import cmd_auto
from match_engine.command import Command


def _fake_self(color=1, existing=None):
    logger = types.SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None)
    return types.SimpleNamespace(
        color=color, command_list=list(existing or []),
        current_command=None, last_sended_command="x",
        get_logger=lambda: logger,
    )


def _enc(lst):
    return [c.encode() for c in lst]


def test_recalage_mid_inserts_color_sequence_in_front():
    old = node_mod.CONFIG
    try:
        node_mod.CONFIG = {"recalage": {"sequence": {"blue": ["W", "Y200"], "yellow": ["OR-90"]}}}
        existing = [Command("C;X500;Y500")]
        fake = _fake_self(color=1, existing=existing)
        cmd_auto.handle_recalage_request(fake, types.SimpleNamespace(data="go"))
        assert _enc(fake.command_list) == _enc([Command("W"), Command("Y200"), existing[0]])
        assert fake.current_command is fake.command_list[0]
        assert fake.last_sended_command is None
    finally:
        node_mod.CONFIG = old


def test_recalage_mid_noop_without_sequence():
    old = node_mod.CONFIG
    try:
        node_mod.CONFIG = {"recalage": {"sequence": {"blue": [], "yellow": []}}}
        fake = _fake_self(color=1, existing=[Command("C;X500;Y500")])
        before = _enc(fake.command_list)
        cmd_auto.handle_recalage_request(fake, types.SimpleNamespace(data="go"))
        assert _enc(fake.command_list) == before
    finally:
        node_mod.CONFIG = old
