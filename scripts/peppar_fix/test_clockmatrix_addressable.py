"""Tests for the ClockMatrix addressability gate.

The failure this guards against is silent: with the device's page register
uninitialised, every I2C transfer succeeds, reads return 0xFF, writes go
nowhere, and no exception is raised anywhere.  A combo servo ran 26 hours in
that state on 2026-12-01 without logging a complaint, so the gate exists to
turn a silent wrong answer into a loud refusal.
"""
import logging

import pytest

from peppar_fix.clockmatrix import (
    ClockMatrixI2C, ClockMatrixUnaddressable,
    _REG_JTAG_DEVICE_ID, _REG_PRODUCT_ID,
    _EXPECTED_JTAG_DEVICE_ID, _EXPECTED_PRODUCT_ID,
)


class _FakeI2C(ClockMatrixI2C):
    """A ClockMatrixI2C whose reads come from a dict, no bus required."""

    def __init__(self, responses):
        self._responses = responses
        self._addr = 0x58
        self._bus_num = 99          # fictional
        self._bus = None

    def read(self, reg_addr, length):
        return self._responses[reg_addr][:length]


def _ok():
    return {
        _REG_JTAG_DEVICE_ID: _EXPECTED_JTAG_DEVICE_ID.to_bytes(2, "little"),
        _REG_PRODUCT_ID:
            _EXPECTED_PRODUCT_ID.to_bytes(2, "little"),
    }


def test_addressable_device_passes():
    jtag, prod = _FakeI2C(_ok()).verify_addressable()
    assert (jtag, prod) == (_EXPECTED_JTAG_DEVICE_ID, _EXPECTED_PRODUCT_ID)


@pytest.mark.parametrize("dead", [b"\xff\xff", b"\x00\x00"])
def test_unmapped_reads_raise(dead):
    """0xFF is the observed symptom; 0x00 is the other way a bus reads dead."""
    r = _ok(); r[_REG_JTAG_DEVICE_ID] = dead
    with pytest.raises(ClockMatrixUnaddressable) as e:
        _FakeI2C(r).verify_addressable()
    assert "not addressable" in str(e.value)


def test_error_names_the_cause_and_the_remedy():
    """An operator reading this at 3am must not need the back story."""
    r = _ok(); r[_REG_PRODUCT_ID] = b"\xff\xff"
    with pytest.raises(ClockMatrixUnaddressable) as e:
        _FakeI2C(r).verify_addressable()
    msg = str(e.value)
    assert "0xFFFD" in msg, "must name the page register"
    assert "power cycle" in msg, "must say when it goes wrong"
    assert "timebeat" in msg, "must say how to fix it"
    assert "PRODUCT_ID" in msg, "must say which register failed"


def test_a_dead_product_id_is_caught_even_when_jtag_is_fine():
    """Both registers are checked; one good reading must not mask the other."""
    r = _ok(); r[_REG_PRODUCT_ID] = b"\xff\xff"
    with pytest.raises(ClockMatrixUnaddressable):
        _FakeI2C(r).verify_addressable()


def test_unfamiliar_part_warns_but_does_not_raise(caplog):
    """A different variant is not an outage — warn and continue."""
    r = {_REG_JTAG_DEVICE_ID: (0x1234).to_bytes(2, "little"),
         _REG_PRODUCT_ID: (0x5678).to_bytes(2, "little")}
    with caplog.at_level(logging.WARNING):
        jtag, prod = _FakeI2C(r).verify_addressable(log=logging.getLogger())
    assert (jtag, prod) == (0x1234, 0x5678)
    assert "unfamiliar" in caplog.text


def test_warning_without_a_logger_is_silent_not_fatal():
    """Callers with no logger (the char tool) must not blow up."""
    r = {_REG_JTAG_DEVICE_ID: (0x1234).to_bytes(2, "little"),
         _REG_PRODUCT_ID: (0x5678).to_bytes(2, "little")}
    assert _FakeI2C(r).verify_addressable() == (0x1234, 0x5678)
