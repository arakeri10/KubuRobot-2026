"""Tests unitaires du parseur de framing série (buffer persistant par port).

Vérifie que `Communication._extract_frames` assemble les trames complètes '[....]'
sans perdre les trames partielles reçues sur plusieurs ticks (le bug le plus
sensible du refactor). On teste la méthode en isolation avec un faux `self`.
"""
from communication.communication import Communication
from cmd_txt.Command import ComType

CT = ComType.MOTOR
A = "[50010000000000000000000000]"   # trame de link-test (28 caractères)
B = "[10501005a10000000000000000]"   # trame OR-90


def _run(chunks):
    """Simule read_serial : append d'un chunk (bytes) -> _extract_frames, par tick."""
    fake = type("F", (), {})()
    fake._rx_buffers = {CT: bytearray()}
    got = []
    fake._process_frame = lambda ct, frame: got.append(frame)
    for ch in chunks:
        fake._rx_buffers[CT] += ch
        Communication._extract_frames(fake, CT)
    return got, bytes(fake._rx_buffers[CT])


def test_single_complete_frame():
    got, left = _run([A.encode()])
    assert got == [A] and left == b""


def test_two_frames_in_one_chunk():
    got, _ = _run([(A + B).encode()])
    assert got == [A, B]


def test_frame_split_across_two_ticks():
    raw = A.encode()
    got, _ = _run([raw[:15], raw[15:]])
    assert got == [A]


def test_byte_by_byte_reception():
    raw = A.encode()
    got, _ = _run([bytes([c]) for c in raw])
    assert got == [A]


def test_noise_before_start_is_discarded():
    got, _ = _run([b"xxbruit" + A.encode()])
    assert got == [A]


def test_unterminated_partial_is_kept_in_buffer():
    raw = A.encode()
    got, left = _run([raw[:12]])
    assert got == [] and left == raw[:12]
