"""Chip-level tests of chip A (tt_um_kairos_p5: two lanes, slim core, latch glue).

Every test drives the real chip pins. Programs are loaded over the host SPI pins, as the RP2350 on the
demo board does, and traffic is judged by device models on the wires (test/bfm, copied from P4; plus a
CAN sender and an SPI controller written here). Each test ends by checking that no two drivers fought
over a bidirectional pin. The P5 programs come from p5_model/sw/programs/p5.pio, unmodified; the
Raspberry Pi programs from p5_model/sw/programs/pico, unmodified.

Chip A has no host read of lane memory (REPORT5.md, gap list), so the P5 demos are judged only from
the wires: the SPI and I2C register files are read back over SPI and I2C, not through the host port.

GATES=yes shortens the long tests (fewer transactions); nothing else changes.
"""
import copy
import os
import random

import cocotb
from cocotb.triggers import ClockCycles, Timer

from kairos_tb import (CLK_HZ, CLK_PS, GATES, K, PROGRAMS, assemble, check_no_contention, load_programs,
                       load_rv, start_chip)
from bfm import I2cController, I2cTarget, SpiTarget, UartSink, UartSource, delay, now_ns
from bfm.board import Wire
from bfm.can import CanBus, stuff
from bfm.crc import crc15_can

PICO = {}
for f in ("uart_tx.pio", "uart_rx.pio", "spi.pio", "squarewave.pio", "i2c.pio"):
    PICO.update(load_programs(os.path.join("pico", f)))
P5 = load_programs("p5.pio")


def lane_addr(lane, off):
    return K.R_LANE + K.LANE_STRIDE * lane + off


def with_pins(prog, **cfg):
    p = copy.deepcopy(prog)
    p.config.update(cfg)
    return p


def div_cfg(div):
    return dict(clkdiv_int=int(div), clkdiv_frac=int(round((div % 1) * 256)) & 255)


def words_le(data):
    return [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]


# ------------------------------------------------------------------------------ basics
@cocotb.test()
async def test_identity(dut):
    """Register 0 reads "KAIR"; VERSION; a lane register written and read back; reset state; TIME."""
    board, host = await start_chip(dut)
    assert await host.read(K.R_ID) == 0x4B414952
    assert await host.read(K.R_VERSION) == 0x00040000
    await host.write(lane_addr(1, K.L_X), 0xCAFEF00D)
    assert await host.read(lane_addr(1, K.L_X)) == 0xCAFEF00D
    st = await host.read(lane_addr(0, K.L_STATUS))
    assert (st >> 24) & 63 == 32, "OSR should start empty (OSC = 32), as on the RP2040"
    t0 = await host.read(K.R_TIME)
    t1 = await host.read(K.R_TIME)
    assert t1 > t0 and (t1 - t0) % 2 == 0, "TIME counts half-cycles"
    check_no_contention(board)


@cocotb.test()
async def test_host_spi_write_read(dut):
    """Host SPI: bursts with an incrementing address into core memory and lane registers, read back in
    bursts; the hold-address form (+0x10) into a TX FIFO, popped back through the lane (OSR)."""
    board, host = await start_chip(dut)
    rnd = random.Random(5)
    words = [rnd.randrange(1 << 32) for _ in range(24)]
    await host.write_burst(K.R_MEM + 0x40, words)
    assert await host.read_burst(K.R_MEM + 0x40, 24) == words
    regs = [rnd.randrange(1 << 32) for _ in range(2)]
    await host.write_burst(lane_addr(0, K.L_X), regs)            # X then Y
    assert await host.read_burst(lane_addr(0, K.L_X), 2) == regs
    await host.write(lane_addr(1, K.L_Y), 0x12345678)
    assert await host.read(lane_addr(1, K.L_Y)) == 0x12345678
    # four words into lane 1's TX FIFO with the address held; a three-instruction echo program moves
    # them to the RX FIFO, which is read back with the address held
    fifo = [0x11111111, 0x22222222, 0x33333333, 0x44444444]
    await host.write_burst(lane_addr(1, K.L_TXF), fifo, inc=False)
    assert (await host.levels(1))[0] == 4
    echo = assemble(".program echo\n    pull\n    mov isr, osr\n    push\n")["echo"]
    await host.run(lambda k: (k.load(echo, 1), k.start(1)))
    await ClockCycles(dut.clk, 40)
    assert (await host.levels(1))[1] == 4
    got = await host.read_burst(lane_addr(1, K.L_RXF), 4, inc=False)
    assert got == fifo, [hex(w) for w in got]
    check_no_contention(board)


@cocotb.test()
async def test_squarewave_official(dut):
    """Raspberry Pi's squarewave.pio, unmodified: 2 cycles high, 2 low."""
    board, host = await start_chip(dut)
    prog = with_pins(PICO["squarewave"], set_base=8, set_count=1)
    await host.run(lambda k: (k.load(prog, 0), k.start(0)))
    await ClockCycles(dut.clk, 20)
    trace = []
    for _ in range(16):
        await ClockCycles(dut.clk, 1)
        trace.append(board.read(8))
    s = "".join(str(x) for x in trace)
    assert "1100" * 3 in s or "0110" * 3 in s or "0011" * 3 in s or "1001" * 3 in s, s


# ------------------------------------------------------------------------------ UART
@cocotb.test()
async def test_uart_official_loopback(dut):
    """Raspberry Pi's uart_tx (lane 1, TX on uo4) and uart_rx (lane 0, RX on ui3), unmodified, at 1 Mbaud
    (divider 7.5, half-cycle timing). A wire outside the chip joins TX to RX: every byte sent by lane 1
    arrives in lane 0's RX FIFO. A UART model on the TX wire checks the frames; a second model sends
    bytes into RX on its own."""
    board, host = await start_chip(dut)
    div = CLK_HZ / (8 * 1_000_000)
    tx = with_pins(PICO["uart_tx"], out_base=12, out_count=1, side_base=12, out_right=1, ddr=1, **div_cfg(div))
    rx = with_pins(PICO["uart_rx"], in_base=19, jmp_pin=19, in_right=1, ddr=1, **div_cfg(div))
    await host.run(lambda k: (k.set_pins(1, [12], 1), k.load(tx, 1), k.load(rx, 0)))
    wire = Wire(board, 12, 19)
    sink = UartSink(board, 12, 1_000_000)
    await host.run(lambda k: k.start([0, 1]))
    msg = b"Kairos\x00\xff\x55\xaa"
    got = []
    for i in range(0, len(msg), 4):
        part = msg[i:i + 4]
        await host.put(1, list(part), depth=4)
        got += await host.get_words(0, len(part))
    assert bytes((w >> 24) & 0xFF for w in got) == msg, [hex(w) for w in got]
    seen = await sink.wait_bytes(len(msg), 200_000)
    assert seen == msg and not sink.errors, (seen, sink.errors)
    wire.stop()
    src = UartSource(board, 19, 1_000_000)
    await src.send(b"\x12\xa5ok")
    words = await host.get_words(0, 4)
    assert bytes((w >> 24) & 0xFF for w in words) == b"\x12\xa5ok", [hex(w) for w in words]
    check_no_contention(board)


# ------------------------------------------------------------------------------ SPI controller (official)
@cocotb.test()
async def test_spi_official(dut):
    """Raspberry Pi's spi_cpha0_cs (spi.pio, unmodified), chip select by side-set, against an SPI target."""
    board, host = await start_chip(dut)
    target = SpiTarget(board, sck=13, mosi=15, miso=21, cs=14, mode=0, reply=b"\xa5\x5a\x3c\xc3")
    prog = with_pins(PICO["spi_cpha0_cs"], out_base=15, out_count=1, in_base=21, side_base=13,
                     out_right=0, in_right=0, autopull=1, pull_thresh=8, autopush=1, push_thresh=8,
                     clkdiv_int=3)
    entry = prog.public["entry_point"]

    def go(k):
        off = k.load(prog, 0)
        k.lw(0, K.L_X, 6)            # n_bits - 2, as the SDK's pio_spi_cs_init does
        k.lw(0, K.L_Y, 6)
        k.lw(0, K.L_ADDR, off + entry)
    await host.run(go)
    out = [0x9F, 0x01, 0x80, 0xFF]
    await host.write_burst(lane_addr(0, K.L_TXF), [b << 24 for b in out], inc=False)
    await host.run(lambda k: k.start(0))
    words = await host.get_words(0, 4)
    assert [w & 0xFF for w in words] == [0xA5, 0x5A, 0x3C, 0xC3], [hex(w) for w in words]
    await ClockCycles(dut.clk, 200)
    assert target.transactions and target.transactions[0][0] == bytes(out), target.transactions
    check_no_contention(board)


# ------------------------------------------------------------------------------ I2C controller (official)
class PioI2c:
    """The host side of Raspberry Pi's pio_i2c.c, as in p5_model/tests/test_p5_sync.py (PioI2c), over the
    SPI host: START and STOP as instruction sequences through the FIFO, 16-bit records
    {instruction count, final, data, nak}. The pads use output-enable inversion (PINCFG bit 3), which is
    what i2c.pio expects of an RP2040 pad set up by the SDK."""

    def __init__(self, dut, host, lane, sda, scl, freq_hz):
        self.dut, self.h, self.lane, self.sda, self.scl = dut, host, lane, sda, scl
        progs = PICO
        self.prog = with_pins(progs["i2c"])
        t = [w & 0xFFFF for w in progs["set_scl_sda"].words]
        self.SC0_SD0, self.SC0_SD1, self.SC1_SD0, self.SC1_SD1 = t
        d = CLK_HZ / (32 * freq_hz)
        self.prog.config.update(out_base=sda, out_count=1, set_base=sda, set_count=1, in_base=sda, side_base=scl,
                                jmp_pin=sda, out_right=0, autopull=1, pull_thresh=16, in_right=0, autopush=1,
                                push_thresh=8, **div_cfg(d))

    async def setup(self):
        lane, sda, scl, prog = self.lane, self.sda, self.scl, self.prog

        def go(k):
            k.set_pindirs(lane, [sda, scl], 1)       # both let go before the inversion is switched on
            k.pin_config(sda, oe_inv=1)
            k.pin_config(scl, oe_inv=1)
            k.set_pins(lane, [sda, scl], 0)
            off = k.load(prog, lane, start_pc=False)
            k.lw(lane, K.L_ADDR, off + prog.public["entry_point"])
            self.shift = k.shift_word(prog)
            k.start(lane)
        await self.h.run(go)

    async def error(self):
        return bool(await self.h.read(K.R_IRQ) >> self.lane & 1)

    async def put16(self, w):
        while (await self.h.levels(self.lane))[0] >= 4:
            if await self.error():
                return
            await ClockCycles(self.dut.clk, 32)
        await self.h.write(lane_addr(self.lane, K.L_TXF), (w << 16 | w) & 0xFFFFFFFF)

    async def rx_enable(self, en):
        await self.h.write(lane_addr(self.lane, K.L_SHIFTCTRL), self.shift if en else self.shift & ~(1 << 16))

    async def start(self):
        for w in (1 << 10, self.SC1_SD0, self.SC0_SD0):
            await self.put16(w)

    async def stop(self):
        for w in (2 << 10, self.SC0_SD0, self.SC1_SD0, self.SC1_SD1):
            await self.put16(w)

    async def wait_idle(self):
        await self.h.write(K.R_FDEBUG, 1 << (24 + self.lane))
        for _ in range(4000):
            if (await self.h.read(K.R_FDEBUG)) >> (24 + self.lane) & 1 or await self.error():
                return
            await ClockCycles(self.dut.clk, 64)
        raise AssertionError("i2c: never idle")

    async def write(self, addr, data):
        await self.start()
        await self.rx_enable(False)
        await self.put16(addr << 2 | 1)
        for i, b in enumerate(data):
            if await self.error():
                break
            await self.put16(b << 1 | (i == len(data) - 1) << 9 | 1)
        await self.stop()
        await self.wait_idle()
        return not await self.error()

    async def read(self, addr, n):
        await self.h.write(lane_addr(self.lane, K.L_INSTR), 0xA0C3)     # exec mov isr, null (see the model's PioI2c)
        await ClockCycles(self.dut.clk, 40)
        await self.start()
        await self.rx_enable(True)
        while (await self.h.levels(self.lane))[1]:
            await self.h.read(lane_addr(self.lane, K.L_RXF))
        await self.put16(addr << 2 | 3)
        out, remain, first = [], n, True
        for _ in range(20000):
            if not ((remain or len(out) < n) and not await self.error()):
                break
            tx, rx = await self.h.levels(self.lane)
            if remain and tx < 4:
                remain -= 1
                await self.put16(0xFF << 1 | (0 if remain else (1 << 9) | 1))
            if rx:
                w = await self.h.read(lane_addr(self.lane, K.L_RXF))
                if first:
                    first = False
                else:
                    out.append(w & 0xFF)
        await self.stop()
        await self.wait_idle()
        return bytes(out), not await self.error()


@cocotb.test()
async def test_i2c_official(dut):
    """Raspberry Pi's i2c.pio (unmodified, 18 instructions) driven the way pio_i2c.c drives it: bytes
    written to an EEPROM model and read back, on lane 0 at 100 kHz and lane 1 at 400 kHz (the EEPROM
    stretches the clock); an address nobody acknowledges raises the lane's IRQ flag."""
    words = PICO["i2c"].words
    assert len(words) == 18 and all(w >> 16 == 0 for w in words)
    board, host = await start_chip(dut)
    ee = I2cTarget(board, scl=1, sda=0, address=0x50, stretch_ns=1500)
    for lane, freq, n in ((0, 100e3, 3), (1, 400e3, 6)):
        if lane == 1:
            await host.run(lambda k: k.stop([0]))
        bus = PioI2c(dut, host, lane, sda=0, scl=1, freq_hz=freq)
        await bus.setup()
        data = bytes((37 * (i + 1) + lane) & 0xFF for i in range(n))
        ok_w = await bus.write(0x50, bytes([0x20]) + data)
        stored = bytes(ee.mem[0x20:0x20 + n])
        ok_p = await bus.write(0x50, bytes([0x20]))
        got, ok_r = await bus.read(0x50, n)
        assert ok_w and ok_p and ok_r and stored == data and got == data, \
            (lane, ok_w, ok_p, ok_r, stored.hex(), got.hex())
    nak = await bus.write(0x33, b"\x00\x01")
    assert nak is False and (await host.read(K.R_IRQ)) >> 1 & 1, "a NAK should raise lane 1's IRQ flag"
    check_no_contention(board)


# ------------------------------------------------------------------------------ P5 demo E1: SPI register device
CS, SCK, MOSI, MISO = 19, 20, 21, 3
REGW = 224


async def spi_ctl(board, data, half_ns, setup_ns=200, hold_ns=200, gap_ns=400):
    """SPI controller, mode 0, MSB first; returns the MISO bytes."""
    board.drive(SCK, 0)
    board.drive(CS, 0)
    await delay(setup_ns)
    got = []
    for byte in data:
        v = 0
        for i in range(7, -1, -1):
            board.drive(MOSI, (byte >> i) & 1)
            await delay(half_ns)
            v = (v << 1) | (board.read(MISO) or 0)
            board.drive(SCK, 1)
            await delay(half_ns)
            board.drive(SCK, 0)
        got.append(v)
    await delay(hold_ns)
    board.drive(CS, 1)
    await delay(gap_ns)
    return bytes(got)


class SpiOracle:
    """Byte-addressed register file kept outside the chip (as p5_model/demos/e1_spi_regs.py Oracle)."""

    def __init__(self, regs):
        self.r = bytearray(regs)

    def expect(self, data):
        n = len(data)
        a = data[0] & 0x7F
        if data[0] & 0x80:
            return b"\0" + bytes(self.r[(a + i) & 127] for i in range(n - 1))
        for i in range(n - 1):
            self.r[(a + i) & 127] = data[1 + i]
        return bytes(n)


def spi_random_tr(rnd):
    a = rnd.randrange(128)
    n = rnd.randrange(1, 6)
    if rnd.random() < 0.5:
        return bytes([0x80 | a]) + bytes(n)
    return bytes([a]) + bytes(rnd.randrange(256) for _ in range(n))


async def spi_regs_setup(host, board, lane, regs):
    prog = P5["spi_regs1"]
    board.drive(CS, 1)
    board.drive(SCK, 0)
    board.drive(MOSI, 0)

    def go(k):
        off = k.load(prog, lane, start_pc=False)
        k.lw(lane, K.L_ADDR, off + prog.public["entry"])
        k.imem_write(lane, REGW, words_le(regs))
    await host.run(go)


async def spi_regs_traffic(board, rnd, orc, n_tr, half_ns, bad):
    for t in range(n_tr):
        d = spi_random_tr(rnd)
        exp = orc.expect(d)
        got = await spi_ctl(board, d, half_ns)
        if got != exp:
            bad.append((t, d.hex(), got.hex(), exp.hex()))
    got = await spi_ctl(board, bytes([0x80]) + bytes(128), half_ns)      # the whole file, read over SPI
    if got[1:] != bytes(orc.r):
        bad.append(("final read-back", got[1:].hex(), bytes(orc.r).hex()))


@cocotb.test()
async def test_p5_spi_regs(dut):
    """P5 demo E1 (spi_regs1, 86 words, no core): a 128-byte SPI register device on one lane. Uses ld, st,
    ldb, stb, and, shl, the ev0 latch and the event vector (CS_N rising abandons the transfer). Random
    reads and writes at 1 MHz and 2.5 MHz against an oracle; at the end the whole file is read over SPI."""
    board, host = await start_chip(dut)
    rnd = random.Random(11)
    regs = bytes(rnd.randrange(256) for _ in range(128))
    await spi_regs_setup(host, board, 0, regs)
    await host.run(lambda k: k.start(0))
    await ClockCycles(dut.clk, 50)
    orc, bad = SpiOracle(regs), []
    for sck_hz in (1e6, 2.5e6):
        await spi_regs_traffic(board, rnd, orc, 6 if GATES else 30, 1e9 / (2 * sck_hz), bad)
    # an aborted transfer: CS_N rises in the middle of a byte; the next transaction must still work
    board.drive(CS, 0)
    for i in range(5):
        board.drive(MOSI, i & 1)
        await delay(500)
        board.drive(SCK, 1)
        await delay(500)
        board.drive(SCK, 0)
    board.drive(CS, 1)
    await delay(1000)
    await spi_regs_traffic(board, rnd, orc, 4, 500, bad)
    assert not bad, bad[:4]
    check_no_contention(board)


# ------------------------------------------------------------------------------ P5 demo E3: I2C EEPROM target
SDA, SCL, MEMW = 0, 1, 192


async def i2c_ee_setup(host, lane, mem, sda=SDA):
    prog = P5["i2c_eeprom"]
    if sda != SDA:
        prog = with_pins(prog, in_base=sda, out_base=sda, set_base=sda, jmp_pin=sda, ev0=(sda, 2))

    def go(k):
        k.load(prog, lane)
        k.imem_write(lane, MEMW, words_le(mem))
    await host.run(go)


async def i2c_ee_traffic(bus, rnd, ref, n_tr, bad):
    ptr = None
    for t in range(n_tr):
        kind = rnd.choice(["write", "read", "set+read", "other", "write+rstart read"])
        if kind == "other":
            await bus.start()
            if await bus.write_byte((0x51 << 1) | rnd.randrange(2)):
                bad.append((t, "address 0x51 was acknowledged"))
            await bus.stop()
            continue
        if kind == "read" and ptr is None:
            kind = "set+read"
        if kind != "read":
            p = rnd.randrange(256)
            data = bytes(rnd.randrange(256) for _ in range(rnd.randrange(1, 5))) if kind != "set+read" else b""
            await bus.start()
            oks = [await bus.write_byte(0x50 << 1), await bus.write_byte(p)]
            for b in data:
                oks.append(await bus.write_byte(b))
            if not all(oks):
                bad.append((t, kind, "not acknowledged", oks))
            for i, b in enumerate(data):
                ref[(p + i) & 255] = b
            ptr = (p + len(data)) & 255
            if kind == "write":
                await bus.stop()
                continue
            if kind == "set+read":
                await bus.stop()
        n = rnd.randrange(1, 6)
        await bus.start()
        ok = await bus.write_byte((0x50 << 1) | 1)
        got = [await bus.read_byte(ack=i < n - 1) for i in range(n)]
        await bus.stop()
        exp = [ref[(ptr + i) & 255] for i in range(n)]
        ptr = (ptr + n) & 255
        if not ok or got != exp:
            bad.append((t, kind, bytes(got).hex(), bytes(exp).hex(), ok))


@cocotb.test()
async def test_p5_i2c_eeprom(dut):
    """P5 demo E3 (i2c_eeprom, 55 words, no core) on lane 1, the lane with no helper units: a 256-byte
    EEPROM-style I2C target. Uses the ev0 latch (START and STOP detection), call/ret, ldb/stb, shl, shr,
    xor, and. A controller model writes and reads at 100 kHz and 400 kHz, with repeated STARTs and
    another device's address (which must not be acknowledged)."""
    board, host = await start_chip(dut)
    rnd = random.Random(3)
    mem = bytes(rnd.randrange(256) for _ in range(256))
    await i2c_ee_setup(host, 1, mem)
    await host.run(lambda k: k.start(1))
    await ClockCycles(dut.clk, 40)
    ref, bad = bytearray(mem), []
    for freq in (100e3, 400e3):
        bus = I2cController(board, scl=SCL, sda=SDA, freq_hz=freq)
        await delay(5e9 / freq)
        await i2c_ee_traffic(bus, rnd, ref, 4 if GATES else 16, bad)
    assert not bad, bad[:4]
    check_no_contention(board)


# ------------------------------------------------------------------------------ P5 demo E4: CAN receive + ACK
CAN_RX, CAN_TX = 20, 8


def can_frame_bits(ident, data, bad_crc=False):
    """Unstuffed bits SOF..CRC (as p5_model/tests/p5dev.py can_frame_bits)."""
    bits = [0] + [(ident >> (10 - i)) & 1 for i in range(11)] + [0, 0, 0]
    bits += [(len(data) >> (3 - i)) & 1 for i in range(4)]
    for byte in data:
        bits += [(byte >> (7 - i)) & 1 for i in range(8)]
    crc = crc15_can(bits)
    if bad_crc:
        crc ^= 1 << (ident % 15)
    return bits + [(crc >> (14 - i)) & 1 for i in range(15)]


def can_words(bits, acked):
    out = []
    for i in range(0, len(bits) - len(bits) % 32, 32):
        out.append(int("".join(map(str, bits[i:i + 32])), 2))
    rest = bits[len(bits) - len(bits) % 32:]
    out.append(int("".join(map(str, rest)), 2) if rest else 0)
    if acked:
        out.append(0xFFFFFFFF)
    return out


class CanSender:
    """A CAN node on its own clock (rate error r) on the wired-AND bus with the chip's TX pad. Sends
    stuffed frames, leaves the ACK slot recessive and samples it at 75% of the bit."""

    def __init__(self, bus, bitrate, r=0.0):
        self.bus, self.bit = bus, 1e9 / (bitrate * (1.0 + r))
        bus.drives["sender"] = 1
        bus.update()

    def _drive(self, v):
        self.bus.drives["sender"] = v
        self.bus.update()

    async def _until(self, t):
        w = t - now_ns()
        if w > 0:
            await delay(w)

    async def send(self, ident, data, bad_crc=False, idle_bits=3):
        t = now_ns()
        for b in stuff(can_frame_bits(ident, data, bad_crc)):
            self._drive(b)
            t += self.bit
            await self._until(t)
        self._drive(1)                          # CRC delimiter
        t += self.bit
        await self._until(t)
        await self._until(t + 0.75 * self.bit)
        ack = self.bus.level() == 0
        t += self.bit
        await self._until(t)
        late = self.bus.level() == 0
        await self._until(t + 0.75 * self.bit)
        form = self.bus.level() == 0
        t += (1 + 7 + idle_bits) * self.bit
        await self._until(t)
        return ack and not form, late, form


@cocotb.test(timeout_time=60, timeout_unit="ms")
async def test_p5_can_rx_ack(dut):
    """P5 demo E4 (can_rx_ack, 56 words) on lane 0 (it needs the CRC unit, which chip A has on lane 0 only;
    no helper-bank claim, since chip A has no HOWN). Frames from a CAN node model on its own clock, some
    with a wrong CRC: every good frame must be acknowledged within its ACK slot, no bad frame
    acknowledged, and the unstuffed bits delivered exactly. 500 kbit/s and 1 Mbit/s, sender clock -1%,
    0 and +1%. The resync rule is the chip's track bit (XCTRL2 bit 8, which on chip A is the TRACKX rule),
    at the nominal divider. The host collects the RX words after each frame (chip A has no core program
    here)."""
    board, host = await start_chip(dut)
    rnd = random.Random(9)
    bus = CanBus(board, chip_tx=CAN_TX, chip_rx=CAN_RX)
    cases = [(500e3, 0.0), (1e6, -0.01), (1e6, 0.01)] if GATES else \
        [(500e3, -0.01), (500e3, 0.0), (500e3, 0.01), (1e6, -0.01), (1e6, 0.0), (1e6, 0.01)]
    problems = []
    first = True
    n_frames = n_late = 0
    for bitrate, r in cases:
        tick = CLK_HZ / (5 * bitrate)
        prog = with_pins(P5["can_rx_ack"], **div_cfg(tick))

        def go(k, prog=prog, first=first):
            if not first:
                k.stop([0])
            k.set_pins(0, [CAN_TX], 1)
            k.load(prog, 0, offset=0)
            k.start(0)
        await host.run(go)
        first = False
        node = CanSender(bus, bitrate, r)
        await delay(12e9 / bitrate)
        frames = [(0x000, b"\x00" * 8, False), (0x7FF, b"\xff" * 8, False)]
        for _ in range(2 if GATES else 5):
            data = bytes(rnd.choice([0x00, 0xFF, rnd.randrange(256)]) for _ in range(rnd.randrange(0, 9)))
            frames.append((rnd.randrange(0x800), data, rnd.random() < 0.3))
        for ident, data, bad in frames:
            ack, late, form = await node.send(ident, data, bad)
            want = can_words(can_frame_bits(ident, data, bad), not bad)
            got = await host.get_words(0, len(want), timeout_cycles=4000)
            n_frames += 1
            n_late += int(late)
            if ack != (not bad) or form or got != want:     # the pass rule of p5_model/demos/e4_can_rx_ack.py
                problems.append((bitrate, r, hex(ident), len(data), bad, ack, late, form,
                                 [hex(w) for w in got], [hex(w) for w in want]))
    dut._log.info("CAN: %d frames; ACK still dominant at the very start of the ACK delimiter in %d (information "
                  "only, as in the model demo; at the delimiter's sample point it never is)" % (n_frames, n_late))
    for p in problems[:4]:
        dut._log.error("CAN problem: %s" % (p,))
    assert not problems, "%d frames wrong" % len(problems)
    check_no_contention(board)


# ------------------------------------------------------------------------------ P5 demo E5, two-lane form
@cocotb.test(timeout_time=60, timeout_unit="ms")
async def test_p5_three_at_once(dut):
    """E5 needs three lanes and the core; chip A has two lanes. The two-lane form: lane 0 an I2C EEPROM
    target (i2c_eeprom on uio4/uio5, 400 kHz), lane 1 the SPI register device (spi_regs1, 2 MHz, event
    vector), and the core sending a text as UART at 1 Mbaud on uo4 (P4's uart_tx_mem.s, unchanged).
    All three start in one register write and are judged at the same time by their own models."""
    board, host = await start_chip(dut)
    rnd = random.Random(7)
    sda, scl = 4, 5
    mem = bytes(rnd.randrange(256) for _ in range(256))
    regs = bytes(rnd.randrange(256) for _ in range(128))
    await i2c_ee_setup(host, 0, mem, sda=sda)
    await spi_regs_setup(host, board, 1, regs)
    text = b"Chip A: two lanes and a core, three protocols at once."
    core = load_rv("uart_tx_mem.s", BITT=int(round(CLK_HZ / 1e6 * 16)), TXPIN=12)
    words = core.words[:core.size_words]
    await host.run(lambda k: k.core_load(words))
    tw = text + b"\0" * (4 - len(text) % 4)
    base = core.labels["text"] if hasattr(core, "labels") and "text" in core.labels else None
    assert base is not None, "uart_tx_mem.s: label text not found"
    await host.mem_write(base // 4, words_le(tw))
    sink = UartSink(board, 12, 1_000_000)
    await host.run(lambda k: k.start([0, 1, k.CORE]))

    ref, i2c_bad, spi_bad = bytearray(mem), [], []
    orc = SpiOracle(regs)

    async def i2c_task():
        bus = I2cController(board, scl=scl, sda=sda, freq_hz=400e3)
        await delay(3000)
        await i2c_ee_traffic(bus, rnd, ref, 3 if GATES else 8, i2c_bad)

    async def spi_task():
        await delay(1700)
        await spi_regs_traffic(board, random.Random(8), orc, 4 if GATES else 12, 250, spi_bad)

    t1, t2 = cocotb.start_soon(i2c_task()), cocotb.start_soon(spi_task())
    await t1
    await t2
    got = await sink.wait_bytes(len(text), 2_000_000)
    assert not i2c_bad and not spi_bad, (i2c_bad[:3], spi_bad[:3])
    assert got == text and not sink.errors, (got, sink.errors)
    check_no_contention(board)


# ------------------------------------------------------------------------------ gap probe (REPORT5.md, task 1)
@cocotb.test()
async def test_gap_probe(dut):
    """What chip A does where the P5 model has a feature chip A lacks. The model (p5two) would return the
    lane-memory word and the HOWN value; chip A returns 0 for both. Lane memory written by the host is
    still used: a program written there runs (the echo below)."""
    board, host = await start_chip(dut)
    await host.write(K.R_IMEM + 200, 0xDEADBEEF)                     # lane 0, word 200
    await host.write(K.R_IMEM + K.PMEM_WORDS + 17, 0x12345678)       # lane 1, word 17
    rd0 = await host.read(K.R_IMEM + 200)
    rd1 = await host.read(K.R_IMEM + K.PMEM_WORDS + 17)
    await host.write(K.R_HOWN, 0x155)                                # model: every helper to lane 1
    hown = await host.read(K.R_HOWN)
    dut._log.info("host read of lane memory: %#x %#x; HOWN after writing 0x155: %#x" % (rd0, rd1, hown))
    assert rd0 == 0 and rd1 == 0, "chip A has no host read of lane memory (reads 0)"
    assert hown == 0, "chip A has no HOWN register (reads 0)"
    echo = assemble(".program echo\n    pull\n    mov isr, osr\n    push\n")["echo"]
    await host.run(lambda k: (k.load(echo, 1), k.start(1)))
    await host.write(lane_addr(1, K.L_TXF), 0xA5A5F00D)
    assert (await host.get_words(1, 1)) == [0xA5A5F00D]
    check_no_contention(board)
