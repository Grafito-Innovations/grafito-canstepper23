# Adapted from can_stepper/tests/test_protocol.py (grafito-canstepper 0.2.1, commit 30dcde9).
import pytest

from canstepper23.protocol import (
    PARAMS,
    RESERVED_PARAM_IDS,
    Frame,
    Param,
    decode_line,
    decode_param_value,
    encode_line,
    encode_param_value,
    make_can_id,
    resolve_param,
    split_can_id,
)


def test_can_id_roundtrip():
    for node in (0, 1, 17, 31):
        for msg in (0, 6, 33, 63):
            can_id = make_can_id(node, msg)
            assert split_can_id(can_id) == (node, msg)


def test_can_id_validation():
    with pytest.raises(ValueError):
        make_can_id(32, 0)
    with pytest.raises(ValueError):
        make_can_id(1, 64)


def test_line_roundtrip_data_frame():
    frame = Frame.command(5, 4, bytes.fromhex("0000000000804640"))
    line = encode_line(frame)
    parsed = decode_line(line)
    assert parsed == frame
    assert parsed.node_id == 5 and parsed.msg_id == 4 and not parsed.rtr


def test_line_roundtrip_rtr():
    frame = Frame.rtr_request(9, 33)
    parsed = decode_line(encode_line(frame))
    assert parsed.rtr and parsed.node_id == 9 and parsed.msg_id == 33
    assert parsed.data == b""


def test_wire_encoding_matches_gcsp_v1():
    # Same bytes the NEMA 17 library produces: GCSP v1 on the wire.
    import struct
    line = encode_line(Frame.command(1, 4, struct.pack("<d", 90.0)))
    assert line == b"44 0 0000000000805640\n"


def test_debug_and_garbage_lines_ignored():
    assert decode_line("# canstepper23 fw 0.1") is None
    assert decode_line("") is None
    assert decode_line("not hex at all") is None
    # mashed lines seen on a live bench (must not become ghost nodes)
    assert decode_line("100 5100000") is None
    assert decode_line("0 00001811F260050000000") is None
    assert decode_line("A  0000AB70050000010") is None


def test_param_registry_complete_and_resolvable():
    for param in Param:
        d = PARAMS[param]
        assert d.param == param
        assert resolve_param(param.name.lower()) is d
        assert resolve_param(int(param)) is d


def test_reserved_param_ids_not_reused():
    ids = {int(p) for p in Param}
    assert not ids & RESERVED_PARAM_IDS
    for pid in RESERVED_PARAM_IDS:
        with pytest.raises(ValueError):
            resolve_param(pid)


def test_param_value_roundtrip():
    d_float = PARAMS[Param.MAX_SPEED]
    raw = encode_param_value(d_float, 123.5)
    assert decode_param_value(d_float, raw) == pytest.approx(123.5)

    d_int = PARAMS[Param.MICROSTEPS]
    raw = encode_param_value(d_int, 64)
    assert decode_param_value(d_int, raw) == 64


def test_signed_param_roundtrip():
    d = PARAMS[Param.SGT]
    assert d.is_signed
    for v in (-64, -10, 0, 63):
        assert decode_param_value(d, encode_param_value(d, v)) == v
    assert encode_param_value(d, -1) == b"\xff\xff\xff\xff"


def test_board_type_is_read_only():
    d = PARAMS[Param.BOARD_TYPE]
    assert d.read_only and d.default == 23
    assert not any(p.read_only for k, p in PARAMS.items() if k != Param.BOARD_TYPE)


def test_nema23_defaults():
    assert PARAMS[Param.MICROSTEPS].default == 256
    assert PARAMS[Param.ENABLE_ON_BOOT].default == 0
    assert PARAMS[Param.STEALTHCHOP].default == 0
    assert PARAMS[Param.CLOSED_LOOP].default == 0


def test_resolve_param_unknown_name():
    with pytest.raises(KeyError):
        resolve_param("warp_drive")
    with pytest.raises(KeyError):
        resolve_param("stall_threshold")   # NEMA 17 only
