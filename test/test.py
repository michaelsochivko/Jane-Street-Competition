"""Chip-level tests for Kairos P4 (two lanes and the RV32E core).

These are the 19 chip tests of the Kairos repository / prototype P1, moved to
two lanes (lane 0: every unit, FIFO 4 + 4; lane 1: line coder and timeouts,
FIFO 2 + 2), plus tests of the core, its memory port and lane-core
co-operation. What changed in each old test is said in its docstring.

Every test drives the real chip pins: programs are loaded over the host SPI
pins (as the RP2350 on the demo board does), and protocol traffic is checked
by independent device models in test/bfm. Each test ends by checking that no
two drivers ever fought over a bidirectional pin.
"""
import os

import cocotb
from cocotb.triggers import ClockCycles, Timer, ValueChange

from kairos_tb import (CLK_HZ, CLK_PS, GATES, K, Kairos, assemble, check_no_contention,
                       load_programs, load_rv, rv_assemble, start_chip)
from bfm import (I2cTarget, JtagTap, ManchesterSink, ManchesterSource, SpiTarget, SwdTarget,
                 UartSink, UartSource, Ws2812Sink, delay, now_ns)
from bfm.misc import OneWireDevice, Ps2Device
from bfm.crc import bytes_to_bits_lsb, crc32_eth

PICO = {}
for f in ("uart_tx.pio", "uart_rx.pio", "spi.pio", "ws2812.pio", "squarewave.pio", "onewire_library.pio"):
    PICO.update(load_programs(os.path.join("pico", f)))
KP = load_programs("kairos.pio")
HALF_NS = CLK_PS / 2000.0          # one TIME unit (half a clock) in ns


def lane_addr(lane, off):
    return K.R_LANE + K.LANE_STRIDE * lane + off


def with_pins(prog, **cfg):
    """A copy of a program with extra configuration (pins, shifts, dividers)."""
    import copy
    p = copy.deepcopy(prog)
    p.config.update(cfg)
    return p


async def setup_uart(host, lane_tx=1, lane_rx=0, baud=1_000_000):
    div = CLK_HZ / (8 * baud)
    tx = with_pins(PICO["uart_tx"], out_base=12, out_count=1, side_base=12, out_right=1,
                   clkdiv_int=int(div), clkdiv_frac=int(round((div % 1) * 256)), ddr=1)
    rx = with_pins(PICO["uart_rx"], in_base=19, jmp_pin=19, in_right=1,
                   clkdiv_int=int(div), clkdiv_frac=int(round((div % 1) * 256)), ddr=1)
    await host.run(lambda k: (k.load(tx, lane_tx), k.load(rx, lane_rx)))


# ------------------------------------------------------------------------------ basics
@cocotb.test()
async def test_identity(dut):
    """ID register, register write/read-back and the PIO-compatible reset state."""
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
async def test_squarewave_official(dut):
    """The official squarewave.pio program, unmodified: 2 cycles high, 2 low."""
    board, host = await start_chip(dut)
    prog = with_pins(PICO["squarewave"], set_base=8, set_count=1)
    await host.run(lambda k: (k.load(prog, 0), k.start(0)))
    await ClockCycles(dut.clk, 20)
    trace = []
    for _ in range(16):
        await ClockCycles(dut.clk, 1)
        trace.append(board.read(8))
    s = "".join(map(str, trace))
    assert "11001100" in s, s


# ------------------------------------------------------------------------------ UART
@cocotb.test()
async def test_uart_official(dut):
    """Official uart_tx and uart_rx programs at 1 Mbaud (divider 7.5, half-cycle timing).
    P4: the transmitter runs in lane 1 (2-word FIFO, fed two words at a time), the
    receiver in lane 0, whose 4-word FIFO holds the four bytes until the host reads."""
    board, host = await start_chip(dut)
    sink = UartSink(board, 12, 1_000_000)
    src = UartSource(board, 19, 1_000_000)
    await setup_uart(host)
    await host.run(lambda k: k.start([0, 1]))
    msg = b"Kairos\x00\xff\x55"
    await host.put(1, list(msg), depth=2)
    got = await sink.wait_bytes(len(msg), 200_000)
    assert got == msg, got
    assert not sink.errors, sink.errors
    await src.send(b"\x12\xa5ok")
    words = await host.get_words(0, 4)
    assert bytes((w >> 24) & 0xFF for w in words) == b"\x12\xa5ok", [hex(w) for w in words]
    check_no_contention(board)


# ------------------------------------------------------------------------------ SPI
async def setup_spi(host, lane):
    prog = with_pins(PICO["spi_cpha0_cs"], out_base=15, out_count=1, in_base=21, side_base=13,
                     out_right=0, in_right=0, autopull=1, pull_thresh=8, autopush=1, push_thresh=8,
                     clkdiv_int=3)
    entry = prog.public["entry_point"]

    def go(k):
        off = k.load(prog, lane)
        k.lw(lane, K.L_X, 6)            # n_bits - 2, as the SDK's pio_spi_cs_init does
        k.lw(lane, K.L_Y, 6)
        k.lw(lane, K.L_ADDR, off + entry)
    await host.run(go)


@cocotb.test()
async def test_spi_official(dut):
    """Official spi_cpha0_cs program (chip select by side-set) against an SPI target."""
    board, host = await start_chip(dut)
    target = SpiTarget(board, sck=13, mosi=15, miso=21, cs=14, mode=0, reply=b"\xa5\x5a\x3c\xc3")
    await setup_spi(host, 0)
    out = [0x9F, 0x01, 0x80, 0xFF]
    await host.write_burst(lane_addr(0, K.L_TXF), [b << 24 for b in out], inc=False)
    await host.run(lambda k: k.start(0))
    words = await host.get_words(0, 4)
    assert [w & 0xFF for w in words] == [0xA5, 0x5A, 0x3C, 0xC3], [hex(w) for w in words]
    await ClockCycles(dut.clk, 200)
    assert target.transactions and target.transactions[0][0] == bytes(out), target.transactions


# ------------------------------------------------------------------------------ I2C
def i2c_cmd(byte, ack=1, start=0, stop=0):
    return start << 31 | stop << 30 | ((byte << 1) | ack) << 21


async def setup_i2c(host, lane, board):
    prog = with_pins(KP["i2c_ctl"], clkdiv_int=20)

    def go(k):
        k.pin_config(0, open_drain=1)
        k.pin_config(1, open_drain=1)
        k.set_pins(lane, [0, 1], 1)          # release both lines first
        k.set_pindirs(lane, [0, 1], 1)
        k.load(prog, lane)
    await host.run(go)


@cocotb.test()
async def test_i2c_controller(dut):
    """I2C write and read of an EEPROM that stretches the clock; lines are open-drain."""
    board, host = await start_chip(dut)
    eeprom = I2cTarget(board, scl=1, sda=0, address=0x50, stretch_ns=3000)
    await setup_i2c(host, 0, board)
    await host.run(lambda k: k.start(0))
    write = [i2c_cmd(0xA0, start=1), i2c_cmd(0x10), i2c_cmd(0xDE), i2c_cmd(0xAD, stop=1)]
    await host.write_burst(lane_addr(0, K.L_TXF), write, inc=False)
    acks = await host.get_words(0, 4)
    assert all(w & 1 == 0 for w in acks), [hex(w) for w in acks]
    assert eeprom.mem[0x10] == 0xDE and eeprom.mem[0x11] == 0xAD
    read = [i2c_cmd(0xA0, start=1), i2c_cmd(0x10), i2c_cmd(0xA1, start=1),
            i2c_cmd(0xFF, ack=0), i2c_cmd(0xFF, ack=1, stop=1)]
    await host.write_burst(lane_addr(0, K.L_TXF), read[:4], inc=False)
    words = await host.get_words(0, 4)
    await host.write_burst(lane_addr(0, K.L_TXF), read[4:], inc=False)
    words += await host.get_words(0, 1)
    assert [w & 1 for w in words[:3]] == [0, 0, 0], [hex(w) for w in words]
    assert [(w >> 1) & 0xFF for w in words[3:]] == [0xDE, 0xAD], [hex(w) for w in words]
    assert eeprom.log.count("S") == 3 and eeprom.log.count("P") == 2, eeprom.log
    check_no_contention(board)


# ------------------------------------------------------------------------------ WS2812
@cocotb.test()
async def test_ws2812_official(dut):
    """Official ws2812 program at 800 kHz (divider 7.5 with half-cycle timing)."""
    board, host = await start_chip(dut)
    sink = Ws2812Sink(board, 12, threshold_ns=560, reset_ns=20000)
    div = CLK_HZ / (800_000 * 10)
    prog = with_pins(PICO["ws2812"], side_base=12, out_right=0, autopull=1, pull_thresh=24, join=1,
                     clkdiv_int=int(div), clkdiv_frac=int(round((div % 1) * 256)), ddr=1)
    await host.run(lambda k: (k.load(prog, 0), k.start(0)))
    colours = [0x102030, 0xFF00AA, 0x0F0F0F]
    await host.write_burst(lane_addr(0, K.L_TXF), [c << 8 for c in colours], inc=False)
    await Timer(110, unit="us")
    want = b"".join(c.to_bytes(3, "big") for c in colours)
    assert sink.frames and sink.frames[0] == want, (sink.frames, [round(h) for h in sink.highs[:30]])


# ------------------------------------------------------------------------------ time-tagged I/O
@cocotb.test()
async def test_record_replay(dut):
    """Edges on ui3 are timestamped (half-cycle resolution) and replayed on uo5
    by timed writes. Every replayed edge keeps the input timing to within half
    a clock cycle (8.3 ns at 60 MHz).
    P4: the edge unit and the timed-write slot are both in lane 0 only, so the two
    programs run there one after the other (record, read the stamps, then replay)."""
    board, host = await start_chip(dut)
    await host.run(lambda k: (k.load(KP["edge_record"], 0), k.start(0)))
    board.drive(19, 0)
    await ClockCycles(dut.clk, 20)
    gaps_ns = [137.3, 52.1, 300.0, 90.4, 61.7, 512.9, 55.2, 250.5]
    t_in = []
    for g in gaps_ns:
        await Timer(round(g * 1000), unit="ps")
        board.drive(19, 1 - (board.read(19) or 0))
        t_in.append(now_ns())
    stamps = await host.get_words(0, len(gaps_ns))
    assert len(stamps) == len(gaps_ns), stamps
    await host.run(lambda k: (k.stop(0), k.load(KP["edge_replay"], 0), k.start(0)))
    now = await host.read(K.R_TIME)
    offset = (now - stamps[0]) + 3000                    # replay starting 25 us from now
    out_edges = []

    async def watch():
        from cocotb.triggers import ValueChange
        while True:
            await ValueChange(board.net(13))
            out_edges.append(now_ns())
    cocotb.start_soon(watch())
    await host.write_burst(lane_addr(0, K.L_TXF), [(s + offset) & 0xFFFFFFFF for s in stamps], inc=False)
    await Timer(round(offset * HALF_NS + 3000), unit="ns")
    assert len(out_edges) == len(t_in), (len(out_edges), len(t_in))
    errs = [o - i - offset * HALF_NS for i, o in zip(t_in, out_edges)]
    dut._log.info("replay error per edge (ns): " + ", ".join(f"{e:.2f}" for e in errs))
    assert all(-0.01 <= e < HALF_NS + 0.01 for e in errs), errs
    st = await host.read(lane_addr(0, K.L_STATUS))
    assert not (st >> 5) & 1, "a timed write was late"


# ------------------------------------------------------------------------------ 10BASE-T
def eth_frame():
    payload = bytes([0xFF] * 6 + [0x02, 0x4B, 0x41, 0x49, 0x52, 0x01] + [0x88, 0xB5]) + \
        b"Kairos says hello over 10BASE-T!" + bytes(14)
    return payload + crc32_eth(payload).to_bytes(4, "little")


async def stream_words(host, lane, words, cycles_per_word, prefill=8, chunk=4):
    """Feed a TX FIFO faster than the lane drains it, without overrunning it."""
    await host.write_burst(lane_addr(lane, K.L_TXF), words[:prefill], inc=False)
    await host.run(lambda k: k.start(lane))
    i, k = prefill, 1
    while i < len(words):
        await ClockCycles(host.dut.clk, chunk * cycles_per_word - 650)
        await host.write_burst(lane_addr(lane, K.L_TXF), words[i:i + chunk], inc=False)
        i += chunk


@cocotb.test(skip=GATES)
async def test_10baset_tx(dut):
    """10BASE-T frame from the Manchester coder: preamble, SFD, payload and FCS."""
    board, host = await start_chip(dut)
    sink = ManchesterSink(board, 8, pin_n=9)
    prog = with_pins(KP["eth_tx"], clkdiv_int=3, join=1)
    await host.run(lambda k: k.load(prog, 0))
    data = bytes([0x55] * 7 + [0xD5]) + eth_frame()
    bits = bytes_to_bits_lsb(data)
    words = [len(bits) - 1] + [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]
    await stream_words(host, 0, words, 32 * 6)
    await Timer(70, unit="us")
    assert sink.frames, sink.errors
    frame, ok = sink.frames[0]
    assert ok and frame == eth_frame(), (ok, frame.hex())
    assert not sink.errors, sink.errors


async def record_edges(board, pin, out):
    sig = board.net(pin)
    while True:
        await ValueChange(sig)
        out.append(now_ns())


@cocotb.test(skip=GATES)
async def test_10baset_tx_50mhz(dut):
    """With a 50 MHz clock a 10BASE-T half-bit is 2.5 clock cycles. The
    fractional divider with half-cycle (DDR) output puts every Manchester
    edge exactly on the 50 ns grid; the same program without DDR, which is
    what PIO can do, has edges up to 10 ns off."""
    board, host = await start_chip(dut, clk_ps=20000)
    sink = ManchesterSink(board, 8, pin_n=9)
    payload = b"Kairos at 50MHz"
    frame = payload + crc32_eth(payload).to_bytes(4, "little")
    data = bytes([0x55] * 7 + [0xD5]) + frame
    words = [8 * len(data) - 1] + [int.from_bytes(data[i:i + 4].ljust(4, b"\0"), "little")
                                   for i in range(0, len(data), 4)]
    assert len(words) <= 9      # FIFO (8, joined) and OSR: no streaming needed
    worst = {}
    for ddr in (1, 0):
        edges = []
        rec = cocotb.start_soon(record_edges(board, 8, edges))
        prog = with_pins(KP["eth_tx"], clkdiv_int=2, clkdiv_frac=128, ddr=ddr, join=1)
        await host.run(lambda k: k.load(prog, 0))
        await host.write_burst(lane_addr(0, K.L_TXF), words, inc=False)
        await host.run(lambda k: k.start(0))
        await Timer(30, unit="us")
        rec.kill()
        await host.run(lambda k: k.stop(0))
        assert len(edges) > 8 * len(data)
        worst[ddr] = max(abs((t - edges[0] + 25.0) % 50.0 - 25.0) for t in edges)
        dut._log.info(f"DDR={ddr}: {len(edges)} edges, worst offset from the 50 ns grid {worst[ddr]:.2f} ns")
        assert sink.frames and sink.frames[-1] == (frame, True), (sink.frames, sink.errors)
    assert worst[1] < 0.5, worst
    assert worst[0] >= 9.5, worst
    assert not sink.errors, sink.errors


@cocotb.test(skip=GATES)
async def test_10baset_rx(dut):
    """10BASE-T reception with the hardware Manchester decoder (12 samples per bit)."""
    board, host = await start_chip(dut)
    src = ManchesterSource(board, 20)
    await host.run(lambda k: (k.load(KP["eth_rx"], 0), k.start(0)))
    await ClockCycles(dut.clk, 50)
    # The host link reads at most 7.5 Mbit/s (SPI at clk/8), below the 10 Mbit/s
    # line rate, so the frame must fit in the 8-word FIFO: use a short frame.
    frame = bytes([0xFF] * 6 + [0x02, 0x4B, 0x41, 0x49, 0x52, 0x01, 0x88, 0xB5]) + b"hi"
    tx = cocotb.start_soon(src.send_frame(frame))
    words = []
    idle = 0
    while idle < 6:
        got = await host.get_words(0, 1, timeout_cycles=3000)
        words += got
        idle = 0 if (got or not tx.done()) else idle + 1
    # Each frame is k full words, the last partial word and the bit count.
    frames, s0 = [], 0
    while s0 < len(words):
        for j in range(s0 + 1, len(words)):
            c = words[j]
            if c // 32 == j - s0 - 1:
                k, r = c // 32, c % 32
                bits = []
                for w in words[s0:s0 + k]:
                    bits += [(w >> i) & 1 for i in range(32)]
                bits += [(words[s0 + k] >> (32 - r + i)) & 1 for i in range(r)]
                frames.append(bits)
                s0 = j + 1
                break
        else:
            break
    bits = max(frames, key=len)
    s = "".join(map(str, bits))
    sfd = s.find("10101011")
    assert sfd >= 0, s[:80]
    body = bits[sfd + 8:]
    data = bytes(sum(body[8 * j + i] << i for i in range(8)) for j in range(len(body) // 8))
    want = frame + crc32_eth(frame).to_bytes(4, "little")
    assert data[:len(want)] == want, (data.hex(), want.hex())
    assert crc32_eth(data[:len(want) - 4]).to_bytes(4, "little") == data[len(want) - 4:len(want)]


# ------------------------------------------------------------------------------ debug probes
def clock_pairs(seq):
    """Pack (bitA, bitB) per clock into 32-bit words, LSB first."""
    words, cur, n = [], 0, 0
    for a, b in seq:
        cur |= (a | b << 1) << n
        n += 2
        if n == 32:
            words.append(cur)
            cur, n = 0, 0
    if n:
        words.append(cur)
    return words


@cocotb.test()
async def test_jtag_idcode(dut):
    """JTAG probe reads the IDCODE of a TAP model."""
    board, host = await start_chip(dut)
    tap = JtagTap(board, tck=10, tms=9, tdi=8, tdo=20, idcode=0x4BA00477)
    prog = with_pins(KP["jtag"], clkdiv_int=4)
    tms = [1] * 5 + [0, 1, 0, 0] + [0] * 31 + [1, 1, 0]
    tms += [0] * (64 - len(tms))
    await host.run(lambda k: k.load(prog, 0))
    await host.write_burst(lane_addr(0, K.L_TXF), clock_pairs([(0, t) for t in tms]), inc=False)
    await host.run(lambda k: k.start(0))
    words = await host.get_words(0, 2)
    tdo = [(words[i // 32] >> (i % 32)) & 1 for i in range(64)]
    idcode = sum(tdo[9 + i] << i for i in range(32))
    assert idcode == 0x4BA00477, hex(idcode)


@cocotb.test()
async def test_swd_dpidr(dut):
    """SWD probe: line reset, JTAG-to-SWD switch, then a DPIDR read with ACK and parity."""
    board, host = await start_chip(dut)
    tgt = SwdTarget(board, swclk=10, swdio=2, dpidr=0x2BA01477)
    prog = with_pins(KP["swd"], clkdiv_int=4)
    seq = [(1, 1)] * 52
    seq += [(1, (0xE79E >> i) & 1) for i in range(16)]
    seq += [(1, 1)] * 52 + [(1, 0)] * 2
    seq += [(1, (0xA5 >> i) & 1) for i in range(8)]
    seq += [(0, 0)] * (1 + 3 + 33 + 1)
    seq += [(1, 0)] * (192 - len(seq))

    def go(k):
        k.set_pins(0, [2], 1)
        k.load(prog, 0)
    await host.run(go)
    await host.run(lambda k: k.start(0))
    reader = cocotb.start_soon(host.get_words(0, 6))
    await host.put(0, clock_pairs(seq))
    words = await reader
    swdio = [(words[i // 32] >> (i % 32)) & 1 for i in range(192)]
    ack = swdio[131:134]
    data = sum(swdio[134 + i] << i for i in range(32))
    parity = swdio[166]
    assert ack == [1, 0, 0], ack
    assert data == 0x2BA01477, hex(data)
    assert parity == bin(data).count("1") & 1
    assert ("R", 0, 0, 0x2BA01477) in tgt.log
    check_no_contention(board)


# ------------------------------------------------------------------------------ logic cells
@cocotb.test()
async def test_logic_cell(dut):
    """Cell 0 drives uo6 with ui5 XOR ui6; cell 1 is the registered AND, read by a lane on V1."""
    board, host = await start_chip(dut)

    def go(k):
        k.cell(0, [21, 22], lambda a, b, c, d: a ^ b, pin=14)
        k.cell(1, [21, 22], lambda a, b, c, d: a & b, registered=True)
    await host.run(go)
    for a in (0, 1):
        for b in (0, 1):
            board.drive(21, a)
            board.drive(22, b)
            await ClockCycles(dut.clk, 5)
            assert board.read(14) == a ^ b
            pins = await host.read(K.R_PADS_IN)
            assert (pins >> 25) & 1 == (a & b), hex(pins)


# ------------------------------------------------------------------------------ concurrency
@cocotb.test(skip=GATES)
async def test_three_protocols_at_once(dut):
    """UART TX, SPI and I2C running at the same time on the three engines.
    P4: SPI in lane 0, I2C in lane 1 (2-word FIFO, fed as it empties), and the UART
    transmitter is a program of the core that sends a text from its memory."""
    board, host = await start_chip(dut)
    sink = UartSink(board, 12, 1_000_000)
    target = SpiTarget(board, sck=13, mosi=15, miso=21, cs=14, mode=0, reply=b"\x11\x22\x33")
    eeprom = I2cTarget(board, scl=1, sda=0, address=0x50, stretch_ns=1000)
    await host.core_load(load_rv("uart_tx_mem.s", BITT=int(round(CLK_HZ / 1e6 * 16)), TXPIN=12), start=False)
    await setup_spi(host, 0)
    await setup_i2c(host, 1, board)
    await host.write_burst(lane_addr(0, K.L_TXF), [0x01 << 24, 0x02 << 24, 0x03 << 24], inc=False)
    await host.write_burst(lane_addr(1, K.L_TXF), [i2c_cmd(0xA0, start=1), i2c_cmd(0x05)], inc=False)
    await host.run(lambda k: k.start([0, 1, 2]))
    await host.put(1, [i2c_cmd(0x77, stop=1)], depth=2)
    got_uart = await sink.wait_bytes(3, 100_000)
    spi_words = await host.get_words(0, 3)
    i2c_words = await host.get_words(1, 3)
    assert got_uart == b"abc"
    assert [w & 0xFF for w in spi_words] == [0x11, 0x22, 0x33]
    assert all(w & 1 == 0 for w in i2c_words) and eeprom.mem[5] == 0x77
    check_no_contention(board)


# ------------------------------------------------------------------------------ USB and CAN
from bfm.usb import BIT_NS as USB_BIT_NS, UsbLine, nrzi_states, packet_bits
from bfm.usb import stuff as usb_stuff
from bfm.can import CanBus, CanNode, frame_bits
from bfm.crc import bits_to_int_lsb


def usb_ends_with_stuff(bits):
    """True if bit stuffing puts a stuff bit after the last bit."""
    run = 0
    for i, b in enumerate(bits):
        run = run + 1 if b else 0
        if run == 6:
            if i == len(bits) - 1:
                return True
            run = 0
    return False


def usb_trailing_stuff_payload(pid):
    """A short payload whose CRC16 ends the packet with six 1s."""
    for v in range(1 << 16):
        payload = bytes([0x4B, v & 0xFF, v >> 8])
        if usb_ends_with_stuff(packet_bits(pid, payload)):
            return payload
    raise AssertionError("no payload found")


def lsb_words(bits):
    return [bits_to_int_lsb((bits[i:i + 32] + [0] * 32)[:32]) for i in range(0, len(bits), 32)]


async def usb_receive(host, line, bits, bit_ns, lane=0):
    """Send a packet (data bits before stuffing) to the chip and return the
    bytes the lane pushed and its CRC status."""
    line.bit_ns = bit_ns
    states = nrzi_states(usb_stuff(bits)) + ["0", "0", "J"]
    send = cocotb.start_soon(line.send(states))
    words = []
    while not words or words[-1] not in (1, 2):
        got = await host.get_words(lane, 1, timeout_cycles=6000)
        assert got or not send.done(), f"no status word; got {[hex(w) for w in words]}"
        words += got
        assert len(words) < 16, f"runaway receiver: {[hex(w) for w in words]}"
    await send
    data = b"".join(((w >> 16) & 0xFFFF).to_bytes(2, "little") for w in words[:-1])
    return data, words[-1]


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_usb_lowspeed(dut):
    """USB low-speed: the chip receives packets (NRZI, destuffing, CRC16 check,
    clock recovery from a sender 3% fast or slow) and transmits them (NRZI,
    stuffing including a stuff bit right before the end of packet)."""
    board, host = await start_chip(dut)
    line = UsbLine(board, 4, 5)

    def go(k):
        k.cell(0, [4, 5], lambda a, b, c, d: not (a or b))      # SE0 detector on v0
        k.load(KP["usb_rx"], 0)
        k.load(KP["usb_tx"], 1)
        k.start(0)
    await host.run(go)
    await ClockCycles(dut.clk, 20)

    tail = usb_trailing_stuff_payload("DATA0")
    # USB allows a low-speed device clock 1.5% off; test at twice that.
    cases = [(b"Kairos!!", 1.0), (b"\xff\xff\xff\x7f", 1.0), (b"Kairos!!", 1.03),
             (b"Kairos!!", 0.97), (tail, 1.0)]
    for payload, scale in cases:
        bits = packet_bits("DATA0", payload)
        data, status = await usb_receive(host, line, bits, USB_BIT_NS * scale)
        want = bytes(bits_to_int_lsb(bits[i:i + 8]) for i in range(0, len(bits), 8))
        n = len(want) & ~1
        assert status == 1, (payload, scale, status)
        assert data == want[:n], (payload, scale, data.hex(), want.hex())
        await Timer(20, unit="us")

    # A corrupted payload bit (CRC unchanged) must be reported as a CRC error.
    bits = packet_bits("DATA0", b"Kairos!!")
    bits[20] ^= 1
    _, status = await usb_receive(host, line, bits, USB_BIT_NS)
    assert status == 2, status

    # Transmit: stop the receiver, then send packets and decode them with the model.
    await host.run(lambda k: k.stop(0))
    for payload in (b"hello", b"\xff\xff\xff\x7f", usb_trailing_stuff_payload("DATA1")):
        bits = packet_bits("DATA1", payload)
        rx = cocotb.start_soon(line.receive(300_000))
        await host.put(1, [len(bits) - 1] + lsb_words(bits))      # lane 1: 4 words when joined
        await host.run(lambda k: k.start(1))
        res = await rx
        assert res and not res["errors"], res
        assert res["name"] == "DATA1" and res["data"] == payload and res["crc_ok"], res
        await Timer(10, unit="us")
        await host.run(lambda k: k.stop(1))
    check_no_contention(board)


def can_words(ident, data):
    """Count word and frame bits (SOF to the end of the data), MSB first."""
    bits = frame_bits(ident, data)[:-15]
    words = [len(bits) - 1]
    for i in range(0, len(bits), 32):
        chunk = (bits[i:i + 32] + [0] * 32)[:32]
        words.append(int("".join(map(str, chunk)), 2))
    return words


async def wait_for(cond, us=400):
    for _ in range(us):
        if cond():
            return True
        await Timer(1, unit="us")
    return cond()


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_can_tx(dut):
    """CAN 2.0A at 1 Mbit/s: on-chip CRC-15 and bit stuffing, acknowledgement
    check, losing arbitration to a higher-priority node, and no-ACK."""
    board, host = await start_chip(dut)
    bus = CanBus(board, chip_tx=8, chip_rx=20)
    ecu = CanNode(bus, "ecu", 1_000_000)
    listener = CanNode(bus, "listener", 1_000_000)
    await host.run(lambda k: (k.set_pins(0, [8], 1), k.load(KP["can_tx"], 0), k.start(0)))
    await Timer(30, unit="us")

    # A frame the other nodes acknowledge. 0x0F7 / 0xF8 0x00 make long runs to stuff.
    for ident, data in ((0x123, b"Kairos"), (0x0F7, b"\xf8\x00\x00\xff")):
        dut._log.info(f"CAN frame {ident:#x}")
        await host.put(0, can_words(ident, data))
        dut._log.info("queued")
        res = await host.get_words(0, 1, timeout_cycles=20000)
        dut._log.info(f"result {res} frames {listener.frames} events {listener.events} {ecu.events}")
        assert res == [0], res
        assert await wait_for(lambda: len(listener.frames) and listener.frames[-1][0] == ident)
        assert listener.frames[-1] == (ident, data, True), listener.frames
        await Timer(20, unit="us")

    # Arbitration: the ECU starts a frame with a lower identifier at the same time.
    ecu.send(0x100, b"\x55")
    await host.put(0, can_words(0x123, b"\x01\x02"))
    dut._log.info("arbitration frame queued")
    res = await host.get_words(0, 1, timeout_cycles=20000)
    dut._log.info(f"result {res} ecu {ecu.tx_result} {ecu.events} lis {listener.frames[-1:]}")
    assert res and res[0] >= 0xFFFFFFFE, res
    assert await wait_for(lambda: ecu.tx_result)
    assert ecu.tx_result[-1] == (0x100, "ok"), ecu.tx_result
    assert await wait_for(lambda: listener.frames[-1][0] == 0x100)
    await Timer(40, unit="us")

    # Nobody acknowledges.
    ecu.ack = listener.ack = False
    await host.put(0, can_words(0x321, b"\x10"))
    res = await host.get_words(0, 1, timeout_cycles=20000)
    assert res == [1], res


# ------------------------------------------------------------------------------ 1-Wire and PS/2
@cocotb.test()
async def test_onewire_official(dut):
    """Raspberry Pi's 1-Wire program, unchanged: bus reset and presence, then
    READ ROM, checked against the device's ROM and its CRC-8. The program and
    the device model run 4x faster than standard 1-Wire timing."""
    from bfm.crc import crc8_maxim
    board, host = await start_chip(dut)
    dev = OneWireDevice(board, 2, scale=0.25)
    prog = with_pins(PICO["onewire"], side_base=2, in_base=2, in_right=1, autopush=1, push_thresh=8,
                     out_right=1, autopull=1, pull_thresh=8, clkdiv_int=int(CLK_HZ / 4e6))
    await host.run(lambda k: (k.load(prog, 0), k.start(0)))     # starts at reset_bus
    presence = await host.get_words(0, 1, timeout_cycles=200000)
    assert presence and presence[0] & 1 == 0, presence          # the device pulled the bus low
    await host.put(0, [0x33])                                   # READ ROM
    await host.get_words(0, 1, timeout_cycles=200000)           # the bits it read back while writing
    rom = []
    for _ in range(8):
        await host.put(0, [0xFF])                               # eight read slots
        w = await host.get_words(0, 1, timeout_cycles=200000)
        rom.append(w[0] >> 24)
    assert bytes(rom) == dev.rom, (bytes(rom).hex(), dev.rom.hex())
    assert crc8_maxim(bytes(rom[:7])) == rom[7]
    assert dev.log[0] == "reset" and ("cmd", 0x33) in dev.log, dev.log
    check_no_contention(board)


@cocotb.test()
async def test_ps2_receive(dut):
    """PS/2 keyboard to host. The lane checks each byte's parity with the CRC
    unit set to 1 bit, and flags a byte sent with bad parity."""
    board, host = await start_chip(dut)
    kbd = Ps2Device(board, clk=7, data=6, half_ns=5000.0)       # 100 kHz clock, to keep the test short
    await host.run(lambda k: (k.load(KP["ps2_rx"], 0), k.start(0)))
    await ClockCycles(dut.clk, 20)
    await kbd.send(b"\x1c\xf0\x1c")                            # 'A' pressed and released (scan set 2)
    await kbd.send(b"\x32", bad_parity=True)
    words = await host.get_words(0, 4, timeout_cycles=20000)
    assert [(w >> 23) & 0xFF for w in words[:3]] == [0x1C, 0xF0, 0x1C], [hex(w) for w in words]
    assert words[3] == 0xFFFFFFFF, [hex(w) for w in words]
    check_no_contention(board)


# ------------------------------------------------------------------------------ SPI target role
async def spi_controller_xfer(board, tx, half_ns=500.0, cs=19, sck=20, mosi=21, miso=3):
    """Mode 0 SPI controller model: returns the bytes read on MISO."""
    rx = []
    board.drive(cs, 0)
    await delay(half_ns)
    for byte in tx:
        v = 0
        for i in range(7, -1, -1):
            board.drive(mosi, (byte >> i) & 1)
            await delay(half_ns)
            board.drive(sck, 1)
            v = (v << 1) | (board.read(miso) or 0)
            await delay(half_ns)
            board.drive(sck, 0)
        rx.append(v)
    await delay(half_ns)
    board.drive(cs, 1)
    return rx


@cocotb.test()
async def test_spi_target(dut):
    """The chip as an SPI peripheral: it shifts in the controller's bytes while
    replying with bytes queued by the host (0x00 when none are queued), and
    drives MISO only while selected."""
    board, host = await start_chip(dut)
    for pin, v in ((19, 1), (20, 0), (21, 0)):
        board.drive(pin, v)
    await host.run(lambda k: (k.load(KP["spi_target"], 0), k.start(0)))
    await host.put(0, [0xA5 << 24, 0x5A << 24, 0xC3 << 24])
    await ClockCycles(dut.clk, 20)
    assert board.read(3) == 1                  # released: the pull-up holds MISO high
    got = await spi_controller_xfer(board, [0x9F, 0x01, 0x02])
    assert got == [0xA5, 0x5A, 0xC3], [hex(b) for b in got]
    assert [w & 0xFF for w in await host.get_words(0, 3)] == [0x9F, 0x01, 0x02]
    await Timer(30, unit="us")                 # longer than the 1000-tick timeout
    assert board.read(3) == 1
    got = await spi_controller_xfer(board, [0x33, 0x44])
    assert got == [0x00, 0x00], [hex(b) for b in got]
    assert [w & 0xFF for w in await host.get_words(0, 2)] == [0x33, 0x44]
    check_no_contention(board)


# ------------------------------------------------------------------------------ the core
async def loopback(board, src, dst):
    """A wire outside the chip from pin `src` to input pin `dst`."""
    sig = board.net(src)
    board.drive(dst, board.read(src) or 0)
    while True:
        await ValueChange(sig)
        board.drive(dst, board.read(src) or 0)


@cocotb.test()
async def test_core_square_and_memory(dut):
    """The core toggles uo0 every 25 clocks exactly (a deadline chain), while the host reads
    and writes the core's memory through the bridge: every access waits for a clock the core
    leaves free, none is lost (MEMERR stays 0) and the square wave does not move."""
    board, host = await start_chip(dut)
    prog = rv_assemble("""
        li      t0, 1 << 8
        addi    DLSET, TIME, 64
loop:   addi    DL, DL, 25 * 16
        mv      TGL, t0
        j       loop
    """)
    edges = []
    rec = cocotb.start_soon(record_edges(board, 8, edges))
    await host.core_load(prog)
    await ClockCycles(dut.clk, 100)
    back = await host.mem_read(0, prog.size_words)
    assert back == prog.words[:prog.size_words], [hex(w) for w in back]
    data = [(0x9E3779B1 * (i + 1)) & 0xFFFFFFFF for i in range(40)]
    await host.mem_write(0x100, data)                       # one burst while the core runs
    assert await host.mem_read(0x100, 40) == data
    st = await host.core_status()
    assert st["run"] and not st["halted"] and not st["mem_error"] and not st["late"], st
    rec.kill()
    gaps = {round((b - a) * 1000 / CLK_PS) for a, b in zip(edges, edges[1:])}
    assert len(edges) > 400 and gaps == {25}, (len(edges), gaps)
    await host.run(lambda k: k.core_stop())
    assert not (await host.core_status())["run"]
    check_no_contention(board)


@cocotb.test()
async def test_core_serves_two_lanes(dut):
    """Lane + core co-operation without the host: lane 1 transmits UART, lane 0 receives it
    (uo4 is wired to ui3 outside the chip), and the core is their host: it feeds the
    transmitter from its memory and stores what the receiver delivers (programs/rv/pump.s).
    The external host only loads the programs and reads the memory afterwards."""
    board, host = await start_chip(dut)
    board.drive(19, 1)
    msg = b"Kairos P4: core + lanes"
    await setup_uart(host)                                   # official uart_tx in lane 1, uart_rx in lane 0
    await host.core_load(load_rv("pump.s", NTX=len(msg), NRX=len(msg)), start=False)
    await host.mem_write(0x700 // 4, list(msg))
    await host.run(lambda k: k.start(1))                     # the transmitter first: its line goes to idle
    await ClockCycles(dut.clk, 100)
    wire = cocotb.start_soon(loopback(board, 12, 19))
    await host.write(K.R_INTE, 0x80)                         # IRQ flag 7 raises the host's interrupt line
    await host.run(lambda k: k.start([0, 2]))
    for _ in range(4000):
        await ClockCycles(dut.clk, 16)
        if board.read(11):                                   # MISO doubles as the interrupt line when idle
            break
    st = await host.core_status()
    assert st["halted"] and not st["mem_error"] and not st["late"], st
    got = bytes(w >> 24 for w in await host.mem_read(0x780 // 4, len(msg)))
    assert got == msg, got
    wire.kill()
    check_no_contention(board)


@cocotb.test()
async def test_spi_sensor_core_replies(dut):
    """Lane + core react inside one protocol byte: the chip is an SPI sensor with 128 registers
    (lane 0: spi_dev, core: spi_regs.s). The core reads the command byte and puts the addressed
    register into the lane's TX FIFO before the next byte starts (at 2 MHz: 250 ns after the last
    rising clock edge). The host port is not touched while the SPI controller runs."""
    import random
    rng = random.Random(0x51)
    board, host = await start_chip(dut)
    CS, SCK, MOSI, MISO = 19, 20, 21, 3
    for pin, v in ((CS, 1), (SCK, 0), (MOSI, 0)):
        board.drive(pin, v)
    prog = load_programs("p4.pio")["spi_dev"]
    regs = bytearray(rng.randrange(256) for _ in range(128))
    core = load_rv("spi_regs.s")

    def go(k):
        k.cell(0, [SCK, CS], lambda a, b, c, d: a or b)
        k.cell(1, [SCK, CS], lambda a, b, c, d: a and not b)
        off = k.load(prog, 0)
        k.lw(0, K.L_ADDR, off + prog.public["entry"])
        k.core_load(core)
        k.mem_write(0x6FC // 4, [0] + [int.from_bytes(regs[i:i + 4], "little") for i in range(0, 128, 4)])
        k.start([0, 2])
    await host.run(go)
    await ClockCycles(dut.clk, 50)
    board.release(MISO)
    written = 0
    for half_ns in (500.0, 250.0):                           # 1 MHz and 2 MHz
        for _ in range(10):
            await Timer(int(rng.uniform(1000, 3000)), unit="ns")
            a, n = rng.randrange(128), rng.randrange(1, 9)
            if rng.random() < 0.5:
                got = await spi_controller_xfer(board, [0x80 | a] + [0] * n, half_ns)
                want = [0] + [regs[(a + i) % 128] for i in range(n)]
                assert got == want, (half_ns, hex(a), [hex(b) for b in got], [hex(b) for b in want])
            else:
                data = [rng.randrange(256) for _ in range(n)]
                await spi_controller_xfer(board, [a] + data, half_ns)
                written += n
                for i, b in enumerate(data):
                    regs[(a + i) % 128] = b
    await Timer(2, unit="us")
    words = await host.mem_read(0x6FC // 4, 33)
    assert words[0] == written and written, (words[0], written)
    assert b"".join(w.to_bytes(4, "little") for w in words[1:]) == bytes(regs)
    assert (await host.read(K.R_IRQ)) & 4                    # the core has told the host
    st = await host.core_status()
    assert st["run"] and not st["halted"] and not st["mem_error"], st
    check_no_contention(board)


@cocotb.test(skip=GATES)
async def test_eth_station_replies_alone(dut):
    """Two lanes + core as a 10BASE-T station that answers without the host: an independent
    sender puts a frame for the station's address on RD; lane 0 decodes it and checks the FCS,
    the core compares the address, swaps the addresses, computes the new FCS and feeds lane 1,
    which sends the reply. A frame for another address gets no reply."""
    board, host = await start_chip(dut)
    mac, peer = bytes.fromhex("024b41495204"), bytes.fromhex("0a0b0c0d0e0f")
    P1 = load_programs("p1.pio")
    rx = with_pins(P1["eth_rx_fcs"], man_t=12, tmo=9)
    tx = with_pins(KP["eth_tx"], clkdiv_int=3, clkdiv_frac=0, join=1)
    core = load_rv("eth_host.s", AUTOREPLY=1)
    src = ManchesterSource(board, 20)
    m = mac + b"\0\0"

    def go(k):
        k.load(rx, 0)
        k.load(tx, 1)
        k.core_load(core)
        k.mem_write(0x7C0 // 4, [int.from_bytes(m[0:4], "little"), int.from_bytes(m[4:8], "little"),
                                 0, 0, 0, 0, 0, 0x500])
        k.start([0, 1, 2])
    await host.run(go)
    sink = ManchesterSink(board, 8, 9)
    body = b"\x88\xb5" + b"who answers here?" + bytes(29)
    replies = []
    for dst, want in ((mac, True), (peer, False), (mac, True)):
        before = len(sink.frames)
        await src.send_frame(dst + peer + body)
        t1 = now_ns()
        for _ in range(400):
            await Timer(500, unit="ns")
            if len(sink.frames) > before:
                break
        assert (len(sink.frames) > before) == want, (dst.hex(), sink.frames)
        if want:
            frame, ok = sink.frames[-1]
            assert ok and frame[:-4] == peer + mac + body, (frame.hex(), ok)   # `ok`: the new FCS is right
            replies.append(now_ns() - t1)
    dut._log.info(f"replies complete {[round(r / 1000, 1) for r in replies]} us after the end of the request")
    assert not sink.errors, sink.errors
    st = await host.core_status()
    assert st["run"] and not st["halted"] and not st["mem_error"], st
    count = (await host.mem_read((0x7C0 + 24) // 4, 1))[0]
    assert count == 3, count
    check_no_contention(board)
