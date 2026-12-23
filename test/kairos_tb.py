"""Chip A test helpers (copied from entry_p4/test/kairos_tb.py): clock/reset, and a host that reaches the chip over
its SPI pins (CS_N = ui_in[0], SCK = ui_in[1], MOSI = ui_in[2], MISO = uo_out[3])
exactly as the RP2350 on the demo board does."""
import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, Lock, RisingEdge

HERE = os.path.dirname(os.path.abspath(__file__))
# The host driver, assembler and model: the P5 model package in ../sw/kairos,
# configured as chip A1 (two lanes, KAIROS_CONFIG=p5two).
os.environ.setdefault("KAIROS_CONFIG", "p5two")
sys.path.insert(0, os.path.join(HERE, "..", "sw"))
sys.path.insert(0, HERE)

from kairos import model as K          # noqa: E402
from kairos.asm import assemble        # noqa: E402
from kairos.host import Kairos, Recorder  # noqa: E402
from kairos.rv.asm import assemble as rv_assemble  # noqa: E402
from bfm import Board                  # noqa: E402

CLK_PS = 16666                         # 60 MHz
CLK_HZ = 1e12 / CLK_PS
PROGRAMS = os.path.join(HERE, "programs")      # unmodified copies from p5_model/sw/programs (pico/, p5.pio, rv/)
GATES = os.environ.get("GATES", "no") == "yes"

PIN_CS, PIN_SCK, PIN_MOSI, PIN_MISO = 16, 17, 18, 11


def load_programs(name):
    with open(os.path.join(PROGRAMS, name)) as f:
        return assemble(f.read())


def load_rv(name, **defines):
    """Assemble a program for the core from sw/programs/rv/ with the given constants."""
    with open(os.path.join(PROGRAMS, "rv", name)) as f:
        return rv_assemble(f.read(), defines=defines)


class SpiHost:
    """Host-side SPI master. Writes run at clk/4 and reads at clk/8."""

    def __init__(self, dut, board):
        self.dut, self.b = dut, board
        self.lock = Lock()
        board.drive(PIN_CS, 1)
        board.drive(PIN_SCK, 0)
        board.drive(PIN_MOSI, 0)

    async def _xfer(self, out_bytes, half):
        async with self.lock:
            return await self._xfer_locked(out_bytes, half)

    async def _xfer_locked(self, out_bytes, half):
        b, clk = self.b, self.dut.clk
        b.drive(PIN_CS, 0)
        await ClockCycles(clk, half)
        got = []
        for byte in out_bytes:
            v = 0
            for i in range(7, -1, -1):
                b.drive(PIN_MOSI, (byte >> i) & 1)
                await ClockCycles(clk, half)
                b.drive(PIN_SCK, 1)
                v = (v << 1) | (b.read(PIN_MISO) or 0)
                await ClockCycles(clk, half)
                b.drive(PIN_SCK, 0)
            got.append(v)
        await ClockCycles(clk, half)
        b.drive(PIN_CS, 1)
        await ClockCycles(clk, 2 * half)
        return got

    async def write_burst(self, addr, words, inc=True):
        data = [0x02 if inc else 0x12, addr >> 8, addr & 0xFF]
        for w in words:
            data += [(w >> 24) & 255, (w >> 16) & 255, (w >> 8) & 255, w & 255]
        await self._xfer(data, 2)

    async def write(self, addr, value):
        await self.write_burst(addr, [value])

    async def read_burst(self, addr, n, inc=True):
        got = await self._xfer([0x03 if inc else 0x13, addr >> 8, addr & 0xFF, 0] + [0] * (4 * n), 4)
        body = got[4:]
        return [body[i] << 24 | body[i + 1] << 16 | body[i + 2] << 8 | body[i + 3] for i in range(0, len(body), 4)]

    async def read(self, addr):
        return (await self.read_burst(addr, 1))[0]

    async def apply(self, ops):
        """Replay recorded writes, merging consecutive addresses into bursts."""
        i = 0
        while i < len(ops):
            a0, _ = ops[i]
            if a0 is None:                      # chip A1: a recorded wait (Kairos.wait)
                await ClockCycles(self.dut.clk, max(1, ops[i][1]))
                i += 1
                continue
            j = i + 1
            while j < len(ops) and ops[j][0] is not None and ops[j][0] == a0 + (j - i) and j - i < 32:
                j += 1
            await self.write_burst(a0, [v for _, v in ops[i:j]])
            i = j

    async def run(self, fn):
        """Run a synchronous driver function against a Recorder and replay it."""
        rec = Recorder()
        k = Kairos(rec)
        k.ctrl_shadow = getattr(self, "ctrl_shadow", 0)
        k.used = getattr(self, "used", k.used)
        k.p5_shadow = getattr(self, "p5_shadow", k.p5_shadow)
        result = fn(k)
        self.ctrl_shadow, self.used, self.p5_shadow = k.ctrl_shadow, k.used, k.p5_shadow
        await self.apply(rec.ops)
        return result

    async def levels(self, lane):
        lv = await self.read(K.R_FLEVEL)
        return (lv >> (8 * lane)) & 0xF, (lv >> (8 * lane + 4)) & 0xF

    async def get_words(self, lane, n, timeout_cycles=200000):
        """Collect n words from a lane's RX FIFO."""
        out = []
        waited = 0
        while len(out) < n:
            _, rx = await self.levels(lane)
            if rx:
                out += await self.read_burst(K.R_LANE + K.LANE_STRIDE * lane + K.L_RXF, min(rx, n - len(out)), inc=False)
            else:
                await ClockCycles(self.dut.clk, 64)
                waited += 64
                if waited > timeout_cycles:
                    break
        return out

    async def put(self, lane, words, depth=4):
        """Write words to a TX FIFO without overrunning it."""
        i = 0
        while i < len(words):
            tx, _ = await self.levels(lane)
            free = depth - tx
            if free > 0:
                await self.write_burst(K.R_LANE + K.LANE_STRIDE * lane + K.L_TXF, words[i:i + free], inc=False)
                i += free
            else:
                await ClockCycles(self.dut.clk, 64)

    async def quiesce(self, settle=64):
        """Chip A1 quiescent drain, step 1-2: one CTRL write of 0 (every lane and the core disabled; restart,
        divider restart and step bits 0; nothing else written), then `settle` clocks."""
        self.ctrl_shadow = 0
        await self.write(K.R_CTRL, 0)
        await ClockCycles(self.dut.clk, settle)

    async def drain_lane_mem(self, lane, addrs):
        """Chip A1 quiescent drain, step 3 (after quiesce()): per word, INSTR = `ld x, [A]` on the stopped lane,
        then read X. Changes X (and the lane's stall/delay/empty-tick state), nothing else; see REPORT8_A1.md."""
        out = []
        for a in addrs:
            await self.write(K.R_LANE + K.LANE_STRIDE * lane + K.L_INSTR, 0x80000000 | (a & 0xFF) << 16)
            out.append(await self.read(K.R_LANE + K.LANE_STRIDE * lane + K.L_X))
        return out

    async def lane_read(self, lane, off):
        return await self.read(K.R_LANE + K.LANE_STRIDE * lane + off)

    # ---- the core and its memory ---------------------------------------------------------
    async def core_load(self, prog, start=True):
        """Stop the core, write a program (kairos.rv.asm Program or a list of words) from
        address 0 and, by default, start it."""
        words = prog.words[:prog.size_words] if hasattr(prog, "words") else list(prog)

        def go(k):
            k.core_load(words)
            if start:
                k.core_start()
        await self.run(go)

    async def mem_write(self, addr, words):
        for i in range(0, len(words), 32):
            await self.write_burst(K.R_MEM + addr + i, words[i:i + 32])

    async def mem_read(self, addr, n):
        out = []
        for i in range(0, n, 32):
            out += await self.read_burst(K.R_MEM + addr + i, min(32, n - i))
        return out

    async def core_status(self):
        v = await self.read(K.R_CSTAT)
        return {"run": v & 1, "halted": v >> 1 & 1, "illegal": v >> 2 & 1, "late": v >> 3 & 1,
                "mem_error": v >> 4 & 1, "mem_pending": v >> 5 & 1, "pc": (v >> 16 & 0x1FF) * 4}


async def start_chip(dut, clk_ps=CLK_PS):
    """Clock, reset, and the board model. Returns (board, host)."""
    cocotb.start_soon(Clock(dut.clk, clk_ps, unit="ps").start())
    board = Board(dut)
    dut.ena.value = 1
    dut.rst_n.value = 0
    host = SpiHost(dut, board)
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return board, host


def check_no_contention(board):
    bad = board.contention()
    assert bad == 0, f"bus contention on uio pins {bad:#04x}"
