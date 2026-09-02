"""Les commandes DELAY (Y<ms>) restent internes au moteur.

Bug d'origine : Y<ms> est ComType.ALL -> send_command la publiait en commande
générale et `communication` l'écrivait sur les DEUX ports série ; les STM32
devaient acquitter une trame qui ne les concernait pas. Le délai est désormais
démarré dans send_command sans aucune publication.
"""
import time
import types

from match_engine.engine import MatchEngine
from match_engine.command import Command


def _fake(cmd):
    logger = types.SimpleNamespace(info=lambda *a, **k: None,
                                   error=lambda *a, **k: None)
    sent = {"motor": [], "action": [], "dynamixel": [], "sensor": [], "general": []}

    def _pub(key):
        return types.SimpleNamespace(publish=lambda m: sent[key].append(m.data))

    fake = types.SimpleNamespace(
        current_command=cmd,
        last_sended_command=None,
        _delay_until=None,
        command_not_valid=lambda: False,
        get_logger=lambda: logger,
        motor_instruction_publisher=_pub("motor"),
        action_instruction_publisher=_pub("action"),
        dynamixel_instruction_publisher=_pub("dynamixel"),
        sensor_instruction_publisher=_pub("sensor"),
        general_instruction_publisher=_pub("general"),
    )
    return fake, sent


def test_delay_is_not_published_and_starts_timer():
    delay = Command("Y100")
    fake, sent = _fake(delay)
    before = time.monotonic()
    MatchEngine.send_command(fake)
    assert all(v == [] for v in sent.values())          # rien sur le fil
    assert fake.last_sended_command is delay            # pas de re-traitement
    assert before + 0.09 <= fake._delay_until <= time.monotonic() + 0.11


def test_delay_does_not_restart_an_active_timer():
    fake, _ = _fake(Command("Y100"))
    fake._delay_until = 123.456                          # délai déjà en cours
    MatchEngine.send_command(fake)
    assert fake._delay_until == 123.456


def test_motor_command_is_still_published():
    cmd = Command("C;X10;Y20")
    fake, sent = _fake(cmd)
    MatchEngine.send_command(fake)
    assert sent["motor"] == [cmd.encode()]
    assert sent["general"] == []
