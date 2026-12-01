"""Board-specific hardware parameters for a host profile — generic loader.

I2C bus numbers, device addresses and the CLK/DPLL assignments of a vendor's
clock-generator board are that vendor's design detail, so they are not carried
in this public tree.  They come from the same PRIVATE plugin package as the
board-specific actuator drivers, which exposes::

    BOARDS = {profile_name: {"bus": .., "addr": "0x..", "dpll_actuator": ..,
                             "dpll_phase": .., "pps_clk": ..}}

keyed by the ``ptp_profile`` name.  Nothing here knows any hardware value, and
there are deliberately **no defaults**: a wrong bus or address is worse than an
absent one, and a default would also smuggle a board value back into this tree.

Resolution order for every parameter, highest priority first:

1. an explicit CLI flag,
2. this private overlay,
3. the host profile in ``config/receivers.toml``.

Step 3 is retained so that someone with their own ClockMatrix board can
configure it in the open; our lab's values simply are not shipped there.  When
no source supplies a bus the ClockMatrix path stays switched off, which is the
correct behaviour on the overwhelming majority of hosts that have no such chip.

See `timebeat-ip-boundary.md` in the private lab repo for the rule this
implements, and `peppar_fix_engine._actuator_plugins` for the sibling seam that
loads the drivers themselves.
"""

_BOARDS = None

#: Parameter name in the private overlay -> key in the public host profile.
BOARD_KEYS = {
    "bus": "clockmatrix_bus",
    "addr": "clockmatrix_addr",
    "dpll_actuator": "clockmatrix_dpll_actuator",
    "dpll_phase": "clockmatrix_dpll_phase",
    "pps_clk": "clockmatrix_pps_clk",
}

#: Plugin packages searched, in order.  Private, optional, out-of-tree.
PLUGIN_MODULES = ("peppar_clockmatrix",)


def board_params(profile_name, _reset=False):
    """Return the private board parameters for ``profile_name``, or ``{}``.

    Returns an empty dict when no plugin package is installed or the profile
    is unknown to it — never raises, and never invents a value.  The result is
    cached across calls; pass ``_reset=True`` to re-import (tests only).
    """
    global _BOARDS
    if _BOARDS is None or _reset:
        _BOARDS = {}
        import importlib
        for mod in PLUGIN_MODULES:
            try:
                module = importlib.import_module(mod)
            except ImportError:
                continue
            if _reset:
                importlib.reload(module)
            _BOARDS.update(getattr(module, "BOARDS", {}))
    return dict(_BOARDS.get(profile_name) or {})


def resolve_board(profile_name, profile):
    """Merge the private overlay over a public host profile.

    ``profile`` is the ``[ptp.<name>]`` table from ``config/receivers.toml``.
    Returns a dict of the parameter names in :data:`BOARD_KEYS`, with the
    private overlay winning and the public profile as fallback.  A parameter
    absent from both is simply missing from the result, so callers can tell
    "not configured" from "configured as zero".
    """
    private = board_params(profile_name)
    out = {}
    for name, public_key in BOARD_KEYS.items():
        if private.get(name) is not None:
            out[name] = private[name]
        elif (profile or {}).get(public_key) is not None:
            out[name] = profile[public_key]
    return out
