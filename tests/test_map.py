import math

import pytest

from config import modbus_map as m


def test_real_roundtrip():
    for value in (0.0, 1.0, -1.5, 123.456, 1e-6, -273.15):
        regs = m.real_to_registers(value)
        assert len(regs) == 2
        assert all(0 <= r <= 0xFFFF for r in regs)
        assert math.isclose(m.registers_to_real(regs), value, rel_tol=1e-7)


def test_real_wire_order_is_big_endian_words():
    assert m.real_to_registers(1.0) == [0x3F80, 0x0000]
    assert m.real_to_registers(-2.0) == [0xC000, 0x0000]


def test_dint_roundtrip():
    for value in (0, 1, -1, 123456789, -123456789, 2**31 - 1, -(2**31)):
        assert m.registers_to_dint(m.dint_to_registers(value)) == value
    assert m.dint_to_registers(1) == [0, 1]


def test_int16_roundtrip_and_range():
    for value in (0, 1, -1, 32767, -32768):
        assert m.register_to_int16(m.int16_to_register(value)) == value
    assert m.int16_to_register(-1) == 0xFFFF
    with pytest.raises(ValueError):
        m.int16_to_register(40000)


def test_blocks_do_not_overlap_and_fit():
    assert m.TX_FIRST == 0 and m.TX_COUNT == 18
    assert m.RX_FIRST == 100 and m.RX_COUNT == 18
    assert m.RX_LAST < m.TOTAL_REGISTERS

    def spans(regs):
        return [(r, r + 1) for r in regs]

    assert spans(m.TX_TARGETS) == [(3, 4), (5, 6), (7, 8), (9, 10), (11, 12), (13, 14)]
    assert spans(m.RX_ACTUALS) == [(103, 104), (105, 106), (107, 108),
                                   (109, 110), (111, 112), (113, 114)]


def test_name_tables_are_complete():
    assert set(m.CMD_NAMES) == {
        m.CMD_NONE, m.CMD_HOME, m.CMD_JOINT_MOVE,
        m.CMD_CARTESIAN_MOVE, m.CMD_STOP, m.CMD_RESET,
    }
    assert set(m.STATUS_NAMES) == set(range(7))
    assert set(m.ERROR_NAMES) == set(range(8))
    assert len(m.JOINT_MIN) == len(m.JOINT_MAX) == 6
    assert all(lo < hi for lo, hi in zip(m.JOINT_MIN, m.JOINT_MAX))


def test_codecs_reject_bad_sizes():
    with pytest.raises(ValueError):
        m.registers_to_real([1])
    with pytest.raises(ValueError):
        m.registers_to_dint([1, 2, 3])
