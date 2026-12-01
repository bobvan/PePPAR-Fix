"""Tests for the private board-parameter overlay.

**Every value here is fictional on purpose.**  The point of the overlay is that
real bus numbers and device addresses do not live in this public tree, so a
test that asserted the real ones would reintroduce exactly what was moved out.
Bus 99 and address 0x7f correspond to no board.
"""
import sys
import types

import pytest

from peppar_fix import board_params as bp


@pytest.fixture(autouse=True)
def _clear_cache():
    """The loader caches its import; drop it around every test."""
    bp._BOARDS = None
    yield
    bp._BOARDS = None
    sys.modules.pop("fake_board_plugin", None)


def _install_plugin(boards):
    mod = types.ModuleType("fake_board_plugin")
    mod.BOARDS = boards
    sys.modules["fake_board_plugin"] = mod
    bp.PLUGIN_MODULES = ("fake_board_plugin",)
    bp._BOARDS = None


@pytest.fixture
def restore_modules():
    original = bp.PLUGIN_MODULES
    yield
    bp.PLUGIN_MODULES = original


def test_no_plugin_installed_yields_empty(restore_modules):
    """Absent plugin must be silent, not an error — most hosts have no chip."""
    bp.PLUGIN_MODULES = ("definitely_not_installed_xyzzy",)
    assert bp.board_params("someHost") == {}
    assert bp.resolve_board("someHost", {}) == {}


def test_private_overlay_wins_over_public_profile(restore_modules):
    _install_plugin({"someHost": {"bus": 99, "addr": "0x7f",
                                  "dpll_actuator": 7, "dpll_phase": 5,
                                  "pps_clk": 4}})
    profile = {"clockmatrix_bus": 1, "clockmatrix_addr": "0x11",
               "clockmatrix_dpll_actuator": 1, "clockmatrix_dpll_phase": 1,
               "clockmatrix_pps_clk": 1}
    got = bp.resolve_board("someHost", profile)
    assert got == {"bus": 99, "addr": "0x7f", "dpll_actuator": 7,
                   "dpll_phase": 5, "pps_clk": 4}


def test_public_profile_is_the_fallback(restore_modules):
    """A third party with their own board can still configure it openly."""
    bp.PLUGIN_MODULES = ("definitely_not_installed_xyzzy",)
    profile = {"clockmatrix_bus": 99, "clockmatrix_addr": "0x7f",
               "clockmatrix_dpll_actuator": 7}
    got = bp.resolve_board("someHost", profile)
    assert got == {"bus": 99, "addr": "0x7f", "dpll_actuator": 7}
    assert "pps_clk" not in got


def test_overlay_merges_per_key(restore_modules):
    """A partial overlay falls back key by key, not all-or-nothing."""
    _install_plugin({"someHost": {"bus": 99}})
    profile = {"clockmatrix_bus": 1, "clockmatrix_addr": "0x7f",
               "clockmatrix_pps_clk": 4}
    got = bp.resolve_board("someHost", profile)
    assert got["bus"] == 99          # private wins
    assert got["addr"] == "0x7f"     # public fills the gap
    assert got["pps_clk"] == 4


def test_unconfigured_is_absent_not_zero(restore_modules):
    """Callers must distinguish 'not configured' from 'configured as 0'."""
    _install_plugin({"someHost": {"bus": 0}})
    got = bp.resolve_board("someHost", {})
    assert got == {"bus": 0}, "an explicit zero must survive"
    assert bp.resolve_board("otherHost", {}) == {}


def test_unknown_profile_does_not_leak_another_host(restore_modules):
    _install_plugin({"hostA": {"bus": 99}})
    assert bp.resolve_board("hostB", {}) == {}


def test_result_is_a_copy(restore_modules):
    """Mutating the result must not poison the cache for the next caller."""
    _install_plugin({"someHost": {"bus": 99}})
    first = bp.board_params("someHost")
    first["bus"] = 1234
    assert bp.board_params("someHost")["bus"] == 99


def test_this_test_file_names_no_real_board_value():
    """Guard the guard: fail if a real lab value is ever pasted in here."""
    src = open(__file__).read()
    # Built by concatenation so the literals do not appear in this file and
    # trip the very check they define.
    forbidden = ["0x" + "58", "clockmatrix_bus = " + "15",
                 "clockmatrix_bus = " + "16"]
    for forbidden in forbidden:
        assert forbidden not in src, (
            f"{forbidden!r} is a real board value and must not appear in the "
            "public tree — the overlay exists to keep it out")
