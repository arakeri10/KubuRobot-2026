"""Test unitaire de la demande de recalage (cmd_txt.handle_recalage_request).

On vérifie le garde-fou d'entrée sans instancier le nœud ROS : un nom de fichier
vide/blanc est ignoré (pas de chargement), un nom valide déclenche load_command.
On appelle la méthode en non lié avec un faux `self`.
"""
import types

from cmd_txt.cmd_txt import cmd_txt


def _fake_self():
    logger = types.SimpleNamespace(warning=lambda *a, **k: None,
                                   info=lambda *a, **k: None,
                                   debug=lambda *a, **k: None)
    calls = []
    fake = types.SimpleNamespace(
        get_logger=lambda: logger,
        load_command=lambda file_name: calls.append(file_name),
    )
    return fake, calls


def _msg(data):
    return types.SimpleNamespace(data=data)


def test_recalage_empty_name_is_ignored():
    fake, calls = _fake_self()
    cmd_txt.handle_recalage_request(fake, _msg(""))
    cmd_txt.handle_recalage_request(fake, _msg("   "))   # blanc -> strip -> vide
    cmd_txt.handle_recalage_request(fake, _msg(None))    # None -> "" -> vide
    assert calls == []


def test_recalage_valid_name_triggers_load():
    fake, calls = _fake_self()
    cmd_txt.handle_recalage_request(fake, _msg("zone_3"))
    cmd_txt.handle_recalage_request(fake, _msg("  recalage_bord  "))  # trim conservé
    assert calls == ["zone_3", "recalage_bord"]
