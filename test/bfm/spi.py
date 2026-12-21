"""SPI models.

SpiTarget      - a peripheral device; the chip is the SPI controller.
SpiController  - a controller; the chip is the SPI target.
"""
import cocotb
from cocotb.triggers import First, RisingEdge, FallingEdge, ValueChange

from .board import delay


class SpiTarget:
    """Answers the chip's SPI transfers.

    `reply` is either bytes (sent in order, repeating the last byte) or a
    function f(index, received_so_far) -> byte. Every transaction (one CS
    low period) is recorded in `transactions` as (mosi_bytes, miso_bytes).
    """

    def __init__(self, board, sck, mosi, miso, cs, mode=0, msb_first=True, reply=b"\x00"):
        self.board = board
        self.sck, self.mosi, self.miso, self.cs = sck, mosi, miso, cs
        self.cpol, self.cpha = (mode >> 1) & 1, mode & 1
        self.msb_first = msb_first
        self.reply = reply
        self.transactions = []
        self.bit_errors = 0
        board.drive(miso, 0)
        self._task = cocotb.start_soon(self._run())

    def _next_byte(self, index, got):
        if callable(self.reply):
            return self.reply(index, got) & 0xFF
        if not self.reply:
            return 0
        return self.reply[min(index, len(self.reply) - 1)]

    def _bits(self, byte):
        order = range(7, -1, -1) if self.msb_first else range(8)
        return [(byte >> i) & 1 for i in order]

    async def _run(self):
        b = self.board
        sck_sig, cs_sig = b.net(self.sck), b.net(self.cs)
        while True:
            while b.read(self.cs) != 1:
                await ValueChange(cs_sig)
            await FallingEdge(cs_sig)
            got, sent = [], []
            out_bits = self._bits(self._next_byte(0, got))
            sent.append(self._next_byte(0, got))
            in_bits = []
            if self.cpha == 0:
                b.drive(self.miso, out_bits.pop(0))
            while True:
                t_sck, t_cs = ValueChange(sck_sig), RisingEdge(cs_sig)
                r = await First(t_sck, t_cs)
                if r is t_cs:
                    break
                level = b.read(self.sck)
                leading = level != self.cpol
                sample = leading if self.cpha == 0 else not leading
                if sample:
                    in_bits.append(b.read(self.mosi) or 0)
                    if len(in_bits) == 8:
                        v = 0
                        for bit in (in_bits if self.msb_first else reversed(in_bits)):
                            v = (v << 1) | bit
                        got.append(v)
                        in_bits = []
                else:
                    if not out_bits:
                        nb = self._next_byte(len(sent), got)
                        sent.append(nb)
                        out_bits = self._bits(nb)
                    b.drive(self.miso, out_bits.pop(0))
            self.transactions.append((bytes(got), bytes(sent[:len(got)])))


class SpiController:
    """Runs SPI transfers into the chip, which acts as the target."""

    def __init__(self, board, sck, mosi, miso, cs, freq_hz, mode=0, msb_first=True):
        self.board = board
        self.sck, self.mosi, self.miso, self.cs = sck, mosi, miso, cs
        self.cpol, self.cpha = (mode >> 1) & 1, mode & 1
        self.half_ns = 1e9 / freq_hz / 2
        self.msb_first = msb_first
        board.drive(sck, self.cpol)
        board.drive(cs, 1)
        board.drive(mosi, 0)

    async def transfer(self, data, cs_setup_ns=None):
        b = self.board
        h = self.half_ns
        b.drive(self.cs, 0)
        await delay(cs_setup_ns if cs_setup_ns is not None else h)
        out = []
        for byte in data:
            order = range(7, -1, -1) if self.msb_first else range(8)
            v = 0
            for i in order:
                bit = (byte >> i) & 1
                if self.cpha == 0:
                    b.drive(self.mosi, bit)
                    await delay(h)
                    b.drive(self.sck, 1 - self.cpol)      # leading edge: sample
                    s = b.read(self.miso) or 0
                    await delay(h)
                    b.drive(self.sck, self.cpol)          # trailing edge: shift
                else:
                    b.drive(self.sck, 1 - self.cpol)      # leading edge: shift
                    b.drive(self.mosi, bit)
                    await delay(h)
                    b.drive(self.sck, self.cpol)          # trailing edge: sample
                    s = b.read(self.miso) or 0
                    await delay(h)
                v = v | (s << i)
            out.append(v)
        await delay(h)
        b.drive(self.cs, 1)
        await delay(h)
        return bytes(out)
