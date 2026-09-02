"""Tests unitaires du protocole de commandes (wire format FIGÉ + fix update_position).

Le format binaire de Command.encode() est partagé avec le firmware STM32 : ces tests
verrouillent sa non-régression (26 hex, round-trip decode, et le fix du bug d'angle négatif).
"""
import re

from cmd_txt.Command import Command, ComType

HEX26 = re.compile(r'^[0-9a-f]{26}$')

# Jeu représentatif des commandes réellement émises par le robot (parser figé).
COMMANDS = [
    "L", "I", "R", "F", "U", "W", "A0", "A1", "D5", "MS50", "MD1", "MO123",
    "N100", "Y5", "C;X1700;Y435", "OR-90", "OR90",
    "MAD;10;0;500", "MAO;11;0;750", "S;X112;Y112;OR-90", "G;X500;Y2450",
    "PP11", "PR21",
]


def test_encode_is_26_hex_for_all_commands():
    for s in COMMANDS:
        enc = Command(s).encode()
        assert HEX26.match(enc), f"{s!r} -> {enc!r} n'est pas 26 hex"


def test_decode_roundtrip_is_stable():
    for s in COMMANDS:
        enc = Command(s).encode()
        assert Command.decode(enc).encode() == enc, f"round-trip cassé pour {s!r}"


def test_orientation_negative_is_magnitude_plus_sign_bit():
    # "OR-90" : magnitude 90 (005a) + bit de signe, jamais une trame malformée.
    c = Command("OR-90")
    assert c.value[0] == 90 and c.signed_value[0] is True
    assert HEX26.match(c.encode())


def test_update_position_negative_orientation_fix():
    # Bug §4.3 corrigé : abs(orientation) + bit de signe (sinon trame '-05a' malformée).
    c = Command.get_update_position_command(100, 200, -90)
    assert c.value[2] == 90 and c.signed_value[2] is True
    assert HEX26.match(c.encode())


def test_update_position_positive_no_regression():
    c = Command.get_update_position_command(100, 200, 90)
    assert c.value[2] == 90 and c.signed_value[2] is False
    assert HEX26.match(c.encode())


def test_command_types_are_routed_as_expected():
    assert Command("C;X10;Y20").com_type == ComType.MOTOR
    assert Command("G;X10;Y20").com_type == ComType.PREDICT_PATH
    assert Command("A1").com_type == ComType.ALL
    assert Command("PP11").com_type == ComType.ACTION
