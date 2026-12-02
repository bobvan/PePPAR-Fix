"""Low-level I2C access to Renesas 8A34002 ClockMatrix.

Uses 2-byte register addressing via smbus2.i2c_rdwr. Thread-safe.
Addressing is 2-byte ("2B") mode, where the full 16-bit register
address comes from the two offset bytes.  2B mode still requires the
page register at 0xFFFD to be initialised once after reset — see
verify_addressable() for why that matters and how it fails.

See docs/timebeat-otc-register-map.md for the full register map.
"""

import threading

try:
    import smbus2
except ImportError:
    smbus2 = None


# GENERAL_STATUS module — the device identity registers.  Reading these
# back is the cheapest available proof that the device is addressable at
# all.  Base from docs/timebeat-otc-register-map.md; offsets from the
# 8A3xxxx family programming guide v4.9.
_MOD_GENERAL_STATUS = 0xC014
_REG_JTAG_DEVICE_ID = _MOD_GENERAL_STATUS + 0x1C
_REG_PRODUCT_ID = _MOD_GENERAL_STATUS + 0x1E

# Observed identically on both lab boards 2026-12-02.  Used only to warn,
# never to reject: a different ClockMatrix variant is not an error here,
# and hard-coding a part number would turn a new board into an outage.
_EXPECTED_JTAG_DEVICE_ID = 0x064F
_EXPECTED_PRODUCT_ID = 0x4002


class ClockMatrixUnaddressable(RuntimeError):
    """The device did not answer with its identity, so it is not mapped.

    Raised in preference to letting a servo run against dead address
    space, which produces no error of its own.
    """


class ClockMatrixI2C:
    """Thread-safe I2C access to the Renesas 8A34002 ClockMatrix."""

    def __init__(self, bus_num: int, addr: int):
        if smbus2 is None:
            raise ImportError("smbus2 not installed: pip install smbus2")
        self._bus = smbus2.SMBus(bus_num)
        self._addr = addr
        self._bus_num = bus_num
        self._lock = threading.Lock()

    def verify_addressable(self, log=None):
        """Fail fast unless the device answers with its own identity.

        The 8A34002 uses 2-byte addressing, but 2B mode still needs its
        page register initialised once after reset — programming guide
        v4.9: *"the page register only needs to be set once after reset
        using a 3-byte burst access starting from address FFFDh"*.

        Until that happens every 16-bit address we issue lands outside
        any mapped page.  **This fails silently in the worst possible
        way:** reads return 0xFF, writes go nowhere, the I2C transfers
        all succeed, and nothing raises.  On otcBob1 a combo servo ran
        for 26 hours in exactly that state (2026-12-01 09:26 onward),
        reading 0xFF as phase and steering an oscillator it was not
        connected to, without one complaint in its log.

        On the lab's Timebeat boards the page register is initialised by
        timebeat, so the device is addressable only if timebeat has run
        since the last power cycle — stopping it afterwards is fine, but
        power-cycling without it is not.

        Returns ``(jtag_device_id, product_id)`` on success.  Raises
        :class:`ClockMatrixUnaddressable` if the identity does not read
        back, and only *warns* if it reads back as an unfamiliar part.
        """
        jtag = self.read(_REG_JTAG_DEVICE_ID, 2)
        prod = self.read(_REG_PRODUCT_ID, 2)

        for name, raw in (("JTAG_DEVICE_ID", jtag), ("PRODUCT_ID", prod)):
            if all(b == 0xFF for b in raw) or all(b == 0x00 for b in raw):
                raise ClockMatrixUnaddressable(
                    "ClockMatrix at bus %s addr 0x%02X is not addressable: "
                    "%s reads 0x%s. The 2-byte-mode page register (0xFFFD) "
                    "has not been initialised since the last power cycle, so "
                    "every register access lands in unmapped space and fails "
                    "silently. On a Timebeat board, start timebeat once to "
                    "initialise the device, then stop it before running here."
                    % (self._bus_num, self._addr, name, bytes(raw).hex()))

        jtag_id = int.from_bytes(jtag, "little")
        prod_id = int.from_bytes(prod, "little")
        if (jtag_id, prod_id) != (_EXPECTED_JTAG_DEVICE_ID,
                                  _EXPECTED_PRODUCT_ID):
            msg = ("ClockMatrix identity is addressable but unfamiliar: "
                   "JTAG_DEVICE_ID=0x%04X PRODUCT_ID=0x%04X (lab boards "
                   "read 0x%04X/0x%04X). Proceeding — a different variant "
                   "is not an error — but register offsets may differ."
                   % (jtag_id, prod_id, _EXPECTED_JTAG_DEVICE_ID,
                      _EXPECTED_PRODUCT_ID))
            if log is not None:
                log.warning(msg)
        return jtag_id, prod_id

    def close(self):
        with self._lock:
            self._bus.close()

    def read(self, reg_addr: int, length: int) -> bytes:
        """Read `length` bytes from 16-bit register address."""
        hi = (reg_addr >> 8) & 0xFF
        lo = reg_addr & 0xFF
        with self._lock:
            msg_w = smbus2.i2c_msg.write(self._addr, [hi, lo])
            msg_r = smbus2.i2c_msg.read(self._addr, length)
            self._bus.i2c_rdwr(msg_w, msg_r)
            return bytes(msg_r)

    def write(self, reg_addr: int, data: bytes | list) -> None:
        """Write bytes to 16-bit register address."""
        hi = (reg_addr >> 8) & 0xFF
        lo = reg_addr & 0xFF
        with self._lock:
            msg = smbus2.i2c_msg.write(self._addr, [hi, lo] + list(data))
            self._bus.i2c_rdwr(msg)

    def read_modify_write(self, reg_addr: int, mask: int, value: int) -> int:
        """Atomic read-modify-write of a single byte register.

        Clears bits in `mask`, then ORs in `value`. Returns new value.
        """
        with self._lock:
            hi = (reg_addr >> 8) & 0xFF
            lo = reg_addr & 0xFF
            msg_w = smbus2.i2c_msg.write(self._addr, [hi, lo])
            msg_r = smbus2.i2c_msg.read(self._addr, 1)
            self._bus.i2c_rdwr(msg_w, msg_r)
            current = list(msg_r)[0]
            new_val = (current & ~mask) | (value & mask)
            msg = smbus2.i2c_msg.write(self._addr, [hi, lo, new_val])
            self._bus.i2c_rdwr(msg)
            return new_val

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
