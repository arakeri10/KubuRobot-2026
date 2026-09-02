"""Tests de handle_zone_data : bornes du tableau et clés inconnues.

Bug d'origine : la garde `i > 10` sur un tableau de 8 laissait les champs 9 à 11
passer en indices négatifs (zone_color[-1], [-2], [-3]) -> les zones déjà écrites
étaient écrasées en silence. Et une clé absente de ZONE_POSSIBLE levait KeyError
dans le callback (mort du nœud en plein match).
"""
import types

from match_engine.engine import MatchEngine
from match_engine.constants import ZONE_POSSIBLE


def _fake():
    logger = types.SimpleNamespace(info=lambda *a, **k: None,
                                   warning=lambda *a, **k: None)
    return types.SimpleNamespace(
        zone_data_received="",
        zone_color=[[3, 3, 3, 3] for _ in range(8)],
        get_logger=lambda: logger,
    )


def _msg(s):
    return types.SimpleNamespace(data=s)


def test_eight_zones_fill_reversed_as_before():
    fake = _fake()
    MatchEngine.handle_zone_data(fake, _msg("0:1:2:3:4:5:0:1"))
    # Convention existante conservée : champ i -> zone_color[7-i].
    assert fake.zone_color[7] == ZONE_POSSIBLE["0"]
    assert fake.zone_color[0] == ZONE_POSSIBLE["1"]


def test_extra_fields_no_longer_corrupt_tail():
    fake = _fake()
    MatchEngine.handle_zone_data(fake, _msg("0:0:0:0:0:0:0:0:5:5:5"))
    # Les 8 premiers champs valent "0" ; les champs 9..11 ("5") écrasaient
    # zone_color[-1..-3] avec l'ancienne garde. Tout doit valoir config "0".
    assert all(z == ZONE_POSSIBLE["0"] for z in fake.zone_color)


def test_unknown_key_falls_back_to_unknown_colors():
    fake = _fake()
    MatchEngine.handle_zone_data(fake, _msg("42"))
    assert fake.zone_color[7] == [3, 3, 3, 3]   # pas de KeyError, défaut sûr


def test_assigned_rows_are_copies_not_aliases():
    fake = _fake()
    MatchEngine.handle_zone_data(fake, _msg("0"))
    fake.zone_color[7][0] = 9
    assert ZONE_POSSIBLE["0"][0] != 9   # ZONE_POSSIBLE ne doit pas être muté
