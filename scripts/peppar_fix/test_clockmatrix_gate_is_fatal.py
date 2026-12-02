"""The addressability gate must STOP the engine, not be downgraded to a fallback.

This pins a structural property, which is unusual, but the property is
invisible at runtime until a ClockMatrix is actually unaddressable — and by
then a servo has been "running" against dead address space, which is the
26-hour failure of 2026-12-01 that the gate exists to prevent.

The combo path's exception handler logs an error and falls back to PHC
discipline.  If `verify_addressable()` is ever moved back inside that `try`,
an unaddressable device silently becomes a PHC fallback that reports success,
and no test of behaviour would notice.  The surrounding code already hoists
`resolve_combo_actuator_params` outside the same `try` for the same reason.
"""
import io
import os
import re

ENGINE = os.path.join(os.path.dirname(__file__), "..", "peppar_fix_engine.py")


def _combo_block():
    """The source of the clockmatrix_bus branch of _setup_servo."""
    src = io.open(ENGINE, encoding="utf-8").read()
    start = src.index("elif getattr(args, 'clockmatrix_bus', None) is not None:")
    # end at the next line indented 4 that starts a new branch
    rest = src[start + 10:]
    m = re.search(r"\n    (elif |else:|return |def )", rest)
    return rest[: m.start()] if m else rest


def test_verify_addressable_is_called_before_the_try():
    block = _combo_block()
    assert "verify_addressable" in block, "the gate must be in the combo path"
    assert "\n        try:" in block, "expected the fallback try block"
    assert block.index("verify_addressable") < block.index("\n        try:"), (
        "verify_addressable() has been moved INSIDE the try that falls back "
        "to PHC. An unaddressable ClockMatrix would then be logged and "
        "ignored, and the servo would report success while steering nothing. "
        "Keep it outside, as resolve_combo_actuator_params already is.")


def test_the_fallback_handler_still_exists_and_is_what_we_are_dodging():
    """If the handler is gone this guard is obsolete — fail so it gets revisited."""
    block = _combo_block()
    assert "except Exception" in block, (
        "the broad handler this guard protects against is gone; re-read the "
        "combo path and either delete this test or re-aim it")


def test_board_param_check_is_also_outside_the_try():
    """Incomplete board params must stop the engine too, not fall back."""
    block = _combo_block()
    assert "board parameters are" in block
    assert block.index("board parameters are") < block.index("\n        try:")
