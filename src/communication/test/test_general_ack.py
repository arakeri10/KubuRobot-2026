"""Acquittement des commandes générales (ComType.ALL) par les 2 STM32.

Bug d'origine : _GENERAL_INSTRUCTION_VALIDATION n'était jamais réarmé après le
1er envoi. Dès la 2e commande générale (chaque A1/A0 du lidar), le PREMIER ack
suffisait — le moteur de match avançait sans la confirmation du 2e STM32 et le
feedback était publié en double.
"""
import types

from communication.communication import Communication
from cmd_txt.Command import Command, ComType

MOTOR, ACTION = ComType.MOTOR, ComType.ACTION
FIN = Command("FIN").encode()
ACK = f"[{FIN[:-1]}1]"          # trame d'acquittement (isDone=1)


def _fake(ports=(MOTOR, ACTION)):
    logger = types.SimpleNamespace(info=lambda *a, **k: None,
                                   debug=lambda *a, **k: None,
                                   warning=lambda *a, **k: None,
                                   error=lambda *a, **k: None)
    published = []
    fake = types.SimpleNamespace(
        serial_ports={ct: types.SimpleNamespace(write=lambda b: None) for ct in ports},
        _GENERAL_INSTRUCTION_VALIDATION={},
        _VALIDE_LINK={ct: True for ct in ports},
        get_logger=lambda: logger,
        general_feedback_publisher=types.SimpleNamespace(
            publish=lambda m: published.append(m.data)),
        publish_data=lambda data: Communication.publish_data(fake, data),
    )
    fake.write_serial = lambda ct, m: Communication.write_serial(fake, ct, m)
    return fake, published


def test_first_ack_alone_does_not_publish():
    fake, published = _fake()
    fake.write_serial(ComType.ALL, FIN)
    Communication._process_frame(fake, MOTOR, ACK)
    assert published == []                      # il manque l'ack du 2e STM32
    Communication._process_frame(fake, ACTION, ACK)
    assert published == [ACK]                   # publié UNE fois, les 2 acks reçus


def test_second_general_command_rearms_the_wait():
    fake, published = _fake()
    fake.write_serial(ComType.ALL, FIN)
    Communication._process_frame(fake, MOTOR, ACK)
    Communication._process_frame(fake, ACTION, ACK)
    published.clear()
    # 2e commande générale : avant le fix, le premier ack publiait directement.
    fake.write_serial(ComType.ALL, FIN)
    Communication._process_frame(fake, MOTOR, ACK)
    assert published == []
    Communication._process_frame(fake, ACTION, ACK)
    assert published == [ACK]


def test_stale_entry_of_disconnected_port_does_not_block():
    # Port action mort (retiré de serial_ports) : son entrée périmée False ne
    # doit pas bloquer le feedback pour tout le match.
    fake, published = _fake(ports=(MOTOR,))
    fake._GENERAL_INSTRUCTION_VALIDATION[ACTION] = False
    fake.write_serial(ComType.ALL, FIN)
    Communication._process_frame(fake, MOTOR, ACK)
    assert published == [ACK]
