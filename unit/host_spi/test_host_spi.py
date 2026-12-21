import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

HALF = 4  # SCK half period in clk cycles -> SCK = clk/8

async def xfer(dut, out_bytes):
    """Full-duplex SPI mode 0 transfer; returns bytes read on MISO."""
    dut.cs_n.value = 0
    await ClockCycles(dut.clk, HALF)
    got = []
    for b in out_bytes:
        r = 0
        for i in range(7, -1, -1):
            dut.mosi.value = (b >> i) & 1
            await ClockCycles(dut.clk, HALF)
            dut.sck.value = 1
            r = (r << 1) | int(dut.miso.value)
            await ClockCycles(dut.clk, HALF)
            dut.sck.value = 0
        got.append(r)
    await ClockCycles(dut.clk, HALF)
    dut.cs_n.value = 1
    await ClockCycles(dut.clk, 2 * HALF)
    return got

def words_to_bytes(ws):
    out = []
    for w in ws:
        out += [(w >> 24) & 255, (w >> 16) & 255, (w >> 8) & 255, w & 255]
    return out

def bytes_to_words(bs):
    return [(bs[i] << 24) | (bs[i+1] << 16) | (bs[i+2] << 8) | bs[i+3] for i in range(0, len(bs), 4)]

async def write(dut, addr, words, inc=True):
    return await xfer(dut, [0x02 if inc else 0x12, addr >> 8, addr & 255] + words_to_bytes(words))

async def read(dut, addr, n, inc=True):
    got = await xfer(dut, [0x03 if inc else 0x13, addr >> 8, addr & 255, 0] + [0] * (4 * n))
    return got[0], bytes_to_words(got[4:])

@cocotb.test()
async def test_regs_and_fifo(dut):
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    vals = [0x01234567, 0x89ABCDEF, 0xDEADBEEF, 0x00000000, 0xFFFFFFFF]
    st = await write(dut, 2, vals)
    assert st[0] == 0xA5, f"status byte {st[0]:#x}"
    status, back = await read(dut, 2, len(vals))
    assert status == 0xA5
    assert back == vals, [hex(v) for v in back]
    fifo_vals = [0x11111111, 0x22222222, 0x33333333, 0x44444444, 0x55555555]
    await write(dut, 0x100, fifo_vals, inc=False)
    assert int(dut.count.value) == 5
    _, back = await read(dut, 0x100, 3, inc=False)
    assert back == fifo_vals[:3], [hex(v) for v in back]
    _, back = await read(dut, 0x100, 2, inc=False)
    assert back == fifo_vals[3:], [hex(v) for v in back]
    assert int(dut.count.value) == 0
