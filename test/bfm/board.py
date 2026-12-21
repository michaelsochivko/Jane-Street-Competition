"""Pin-level model of the board around the chip (see tb.v).

Pins use the engine's numbering: 0-7 are the bidirectional uio pins,
8-15 are uo_out (chip outputs) and 16-23 are ui_in (chip inputs).
"""
import cocotb
from cocotb.triggers import FallingEdge, First, RisingEdge, Timer, ValueChange

UIO = range(0, 8)
UO = range(8, 16)
UI = range(16, 24)


def delay(t_ns):
    """A Timer trigger for a possibly fractional number of nanoseconds."""
    return Timer(max(1, round(t_ns * 1000)), unit="ps")


def now_ns():
    from cocotb.utils import get_sim_time
    return get_sim_time("ns")


class Board:
    """Drives the chip's inputs and the external side of its bidirectional pins."""

    def __init__(self, dut):
        self.dut = dut
        self.ui = 0
        self.ext_oe = 0
        self.ext_out = 0
        self.ext_pd = 0
        self.pull_dn = 0
        dut.ui_in.value = 0
        dut.ext_oe.value = 0
        dut.ext_out.value = 0
        dut.ext_pd.value = 0
        dut.pull_dn.value = 0

    # ---- reading -------------------------------------------------------
    def net(self, pin):
        return getattr(self.dut, f"p{pin}")

    def read(self, pin):
        """Current logic level of a pin: 0, 1, or None if unknown (X/Z)."""
        s = str(self.net(pin).value)
        return 1 if s == "1" else 0 if s == "0" else None

    async def edge(self, pin, kind="any"):
        sig = self.net(pin)
        if kind == "rise":
            await RisingEdge(sig)
        elif kind == "fall":
            await FallingEdge(sig)
        else:
            await ValueChange(sig)

    async def wait_level(self, pin, level, timeout_ns=None):
        """Wait until the pin reads `level`. Returns False on timeout."""
        while self.read(pin) != level:
            if timeout_ns is None:
                await ValueChange(self.net(pin))
            else:
                t = delay(timeout_ns)
                r = await First(ValueChange(self.net(pin)), t)
                if r is t:
                    return self.read(pin) == level
        return True

    # ---- driving -------------------------------------------------------
    def drive(self, pin, value):
        """Push-pull drive from outside the chip (ui_in pins or uio pins)."""
        m = 1 << (pin & 7)
        if pin in UI:
            self.ui = (self.ui | m) if value else (self.ui & ~m)
            self.dut.ui_in.value = self.ui
        elif pin in UIO:
            self.ext_oe |= m
            self.ext_out = (self.ext_out | m) if value else (self.ext_out & ~m)
            self.dut.ext_oe.value = self.ext_oe
            self.dut.ext_out.value = self.ext_out
        else:
            raise ValueError(f"pin {pin} is a chip output and cannot be driven")

    def release(self, pin):
        """Stop driving a uio pin from outside (the resistor takes over)."""
        if pin in UIO:
            m = 1 << pin
            self.ext_oe &= ~m
            self.ext_pd &= ~m
            self.dut.ext_oe.value = self.ext_oe
            self.dut.ext_pd.value = self.ext_pd

    def od(self, pin, value):
        """Open-drain drive from outside: 0 pulls the line low, 1 lets it go."""
        if pin not in UIO:
            raise ValueError(f"pin {pin} is not a bidirectional pin")
        m = 1 << pin
        self.ext_pd = (self.ext_pd & ~m) if value else (self.ext_pd | m)
        self.dut.ext_pd.value = self.ext_pd

    def set_pull(self, pin, up=True):
        """Choose whether an undriven uio line floats high (default) or low."""
        m = 1 << pin
        self.pull_dn = (self.pull_dn & ~m) if up else (self.pull_dn | m)
        self.dut.pull_dn.value = self.pull_dn

    # ---- checks --------------------------------------------------------
    def contention(self):
        """Pins on which two drivers have fought since the start (bitmask)."""
        return int(self.dut.contention_pins.value)


class Wire:
    """Copies a chip output pin onto a chip input pin (an external jumper)."""

    def __init__(self, board, src, dst, invert=False):
        self.board, self.src, self.dst, self.invert = board, src, dst, invert
        self._task = cocotb.start_soon(self._run())

    async def _run(self):
        b = self.board
        while True:
            v = b.read(self.src)
            if v is not None:
                b.drive(self.dst, v ^ self.invert)
            await ValueChange(b.net(self.src))

    def stop(self):
        self._task.cancel()
