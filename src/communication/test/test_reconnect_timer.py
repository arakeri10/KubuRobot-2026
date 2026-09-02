"""Anti-régression de la fuite de timers de reconnexion série.

Bug d'origine : chaque échec d'ouverture du port créait un NOUVEAU timer de retry
sans annuler le précédent. Chaque timer existant réessayait toutes les 5 s et
chaque essai raté en créait un de plus -> doublement de la population toutes les
5 s tant qu'un STM32 restait débranché. On teste `initialize_serial_port` en
isolation avec un faux `self` et un faux `serial.Serial` qui échoue toujours.
"""
import types

import serial

from communication import communication as comm
from communication.communication import Communication
from cmd_txt.Command import ComType

CT = ComType.MOTOR


class _FakeTimer:
    def __init__(self):
        self.cancelled = False

    def cancel(self):
        self.cancelled = True


def _fake_node(created):
    logger = types.SimpleNamespace(info=lambda *a, **k: None,
                                   error=lambda *a, **k: None)
    fake = types.SimpleNamespace(
        serial_ports={},
        _RECONNECTING={CT: None},
        _RETRY_INTERVAL=5.0,
        get_logger=lambda: logger,
        send_link_test=lambda ser, ct: None,
    )

    def create_timer(period, cb):
        t = _FakeTimer()
        created.append(t)
        return t

    fake.create_timer = create_timer
    return fake


def test_repeated_failures_create_a_single_retry_timer(monkeypatch):
    def _always_fail(*a, **k):
        raise serial.SerialException("port absent")

    monkeypatch.setattr(comm.serial, "Serial", _always_fail)
    created = []
    fake = _fake_node(created)

    # 1er échec : un timer de retry est créé.
    Communication.initialize_serial_port(fake, CT)
    assert len(created) == 1

    # Échecs suivants (= le timer qui re-tente) : AUCUN timer supplémentaire.
    for _ in range(10):
        Communication.initialize_serial_port(fake, CT)
    assert len(created) == 1


def test_success_cancels_the_retry_timer(monkeypatch):
    fake_ser = types.SimpleNamespace(write=lambda *a: None)
    monkeypatch.setattr(comm.serial, "Serial", lambda *a, **k: fake_ser)
    monkeypatch.setattr(comm, "sleep", lambda s: None)   # pas de sleep(2) en test
    created = []
    fake = _fake_node(created)
    pending = _FakeTimer()
    fake._RECONNECTING[CT] = pending   # une reconnexion était en cours

    Communication.initialize_serial_port(fake, CT)

    assert fake.serial_ports[CT] is fake_ser
    assert pending.cancelled
    assert fake._RECONNECTING[CT] is None
