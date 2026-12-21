"""Debug-port targets: a JTAG TAP and an ARM SWD debug port. The chip acts
as the debug probe."""
import cocotb
from cocotb.triggers import First, FallingEdge, RisingEdge

# IEEE 1149.1 TAP state machine: state -> (next if TMS=0, next if TMS=1)
TAP = {
    "TLR": ("RTI", "TLR"), "RTI": ("RTI", "SELDR"),
    "SELDR": ("CAPDR", "SELIR"), "CAPDR": ("SHDR", "EX1DR"),
    "SHDR": ("SHDR", "EX1DR"), "EX1DR": ("PADR", "UPDR"),
    "PADR": ("PADR", "EX2DR"), "EX2DR": ("SHDR", "UPDR"),
    "UPDR": ("RTI", "SELDR"),
    "SELIR": ("CAPIR", "TLR"), "CAPIR": ("SHIR", "EX1IR"),
    "SHIR": ("SHIR", "EX1IR"), "EX1IR": ("PAIR", "UPIR"),
    "PAIR": ("PAIR", "EX2IR"), "EX2IR": ("SHIR", "UPIR"),
    "UPIR": ("RTI", "SELDR"),
}


class JtagTap:
    """A TAP with a 4-bit IR. IDCODE (0b1110, selected after reset) and
    BYPASS (0b1111); any other instruction selects a 32-bit scratch DR."""

    IDCODE_IR, BYPASS_IR = 0b1110, 0b1111

    def __init__(self, board, tck, tms, tdi, tdo, idcode=0x4BA00477):
        self.board = board
        self.tck, self.tms, self.tdi, self.tdo = tck, tms, tdi, tdo
        self.idcode = idcode
        self.state = "TLR"
        self.ir, self.ir_sh = self.IDCODE_IR, 0
        self.dr, self.dr_len = 0, 32
        self.scratch = 0
        self.states_seen = []
        board.drive(tdo, 1)
        self._task = cocotb.start_soon(self._run())

    async def _run(self):
        b = self.board
        sig = b.net(self.tck)
        while True:
            t_r, t_f = RisingEdge(sig), FallingEdge(sig)
            r = await First(t_r, t_f)
            s = self.state
            if r is t_r:
                tms, tdi = b.read(self.tms) or 0, b.read(self.tdi) or 0
                if s == "CAPDR":
                    if self.ir == self.IDCODE_IR:
                        self.dr, self.dr_len = self.idcode, 32
                    elif self.ir == self.BYPASS_IR:
                        self.dr, self.dr_len = 0, 1
                    else:
                        self.dr, self.dr_len = self.scratch, 32
                elif s == "SHDR":
                    self.dr = (self.dr >> 1) | (tdi << (self.dr_len - 1))
                elif s == "CAPIR":
                    self.ir_sh = 0b0001
                elif s == "SHIR":
                    self.ir_sh = (self.ir_sh >> 1) | (tdi << 3)
                self.state = TAP[s][tms]
                self.states_seen.append(self.state)
            else:
                if s == "SHDR":
                    b.drive(self.tdo, self.dr & 1)
                elif s == "SHIR":
                    b.drive(self.tdo, self.ir_sh & 1)
                elif s == "UPIR":
                    self.ir = self.ir_sh
                elif s == "UPDR" and self.ir not in (self.IDCODE_IR, self.BYPASS_IR):
                    self.scratch = self.dr
                elif s == "TLR":
                    self.ir = self.IDCODE_IR


def _parity(v):
    return bin(v).count("1") & 1


class SwdTarget:
    """An ARM ADIv5 SW-DP. Samples SWDIO on SWCLK rising edges and changes
    its own output just after a rising edge, so the probe can sample it
    while SWCLK is low. Registers: DPIDR (read 0x0), ABORT (write 0x0),
    CTRL/STAT (0x4, power-up requests are acknowledged), SELECT (write 0x8),
    RDBUFF (read 0xC)."""

    def __init__(self, board, swclk, swdio, dpidr=0x2BA01477):
        self.board, self.swclk, self.swdio = board, swclk, swdio
        self.dpidr = dpidr
        self.ctrl = 0
        self.select = 0
        self.log = []
        self.errors = []
        self._task = cocotb.start_soon(self._run())

    def _read_reg(self, addr):
        if addr == 0x0:
            return self.dpidr
        if addr == 0x4:
            ack = ((self.ctrl >> 28) & 1) << 29 | ((self.ctrl >> 30) & 1) << 31
            return self.ctrl | ack
        return 0

    def _write_reg(self, addr, value):
        if addr == 0x4:
            self.ctrl = value
        elif addr == 0x8:
            self.select = value

    async def _run(self):
        b = self.board
        clk = b.net(self.swclk)
        ones = 0
        armed = False        # a line reset has been seen
        zeros_after = 0
        while True:
            await RisingEdge(clk)
            v = b.read(self.swdio)
            if v == 1:
                ones += 1
                if ones >= 50:
                    armed, zeros_after = True, 0
            else:
                ones = 0
                if armed:
                    zeros_after += 1
            if not (armed and v == 1 and zeros_after >= 1 and ones == 1):
                continue
            # Start bit seen. Collect the remaining 7 request bits.
            req = [1]
            for _ in range(7):
                await RisingEdge(clk)
                req.append(b.read(self.swdio) or 0)
            ones = sum(1 for _ in [0])  # reset counters after a request
            ones, zeros_after = 0, 0
            start, apndp, rnw, a2, a3, par, stop, park = req
            if stop != 0 or park != 1 or _parity(apndp + rnw + a2 + a3) != par:
                self.errors.append(("bad-request", req))
                armed = False      # protocol error: wait for a line reset
                continue
            addr = (a3 << 3) | (a2 << 2)
            await RisingEdge(clk)                    # turnaround
            for bit in (1, 0, 0):                    # ACK = OK
                b.drive(self.swdio, bit)
                await RisingEdge(clk)
            if rnw:
                value = self._read_reg(addr) if not apndp else 0
                for i in range(32):
                    b.drive(self.swdio, (value >> i) & 1)
                    await RisingEdge(clk)
                b.drive(self.swdio, _parity(value))
                await RisingEdge(clk)
                b.release(self.swdio)                # turnaround back to the host
                self.log.append(("R", apndp, addr, value))
            else:
                b.release(self.swdio)                # turnaround to the host
                value = 0
                for i in range(32):
                    await RisingEdge(clk)
                    value |= (b.read(self.swdio) or 0) << i
                await RisingEdge(clk)
                p = b.read(self.swdio) or 0
                if p != _parity(value):
                    self.errors.append(("write-parity", value))
                if not apndp:
                    self._write_reg(addr, value)
                self.log.append(("W", apndp, addr, value))
