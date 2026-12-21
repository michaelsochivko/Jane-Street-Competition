"""Models for timing-encoded and small serial protocols: PS/2, 1-Wire and
WS2812 (NeoPixel)."""
import cocotb
from cocotb.triggers import First, FallingEdge, RisingEdge, ValueChange

from .board import delay, now_ns
from .crc import crc8_maxim


class Ps2Device:
    """A PS/2 keyboard. It generates the clock. `send()` transmits bytes to
    the host (the chip); commands from the host are collected in `rx`."""

    def __init__(self, board, clk, data, half_ns=40000.0):
        self.board, self.clk, self.data = board, clk, data
        self.half = half_ns
        self.rx = []
        self.errors = []
        board.od(clk, 1)
        board.od(data, 1)

    async def _pulse(self):
        b = self.board
        await delay(self.half / 2)
        b.od(self.clk, 0)
        await delay(self.half)
        b.od(self.clk, 1)
        await delay(self.half / 2)

    async def send(self, data, bad_parity=False):
        b = self.board
        for byte in data:
            while b.read(self.clk) != 1:          # host inhibit: wait
                await b.wait_level(self.clk, 1)
            par = 1 ^ (bin(byte).count("1") & 1) ^ int(bad_parity)
            for bit in [0] + [(byte >> i) & 1 for i in range(8)] + [par, 1]:
                b.od(self.data, bit)
                await self._pulse()
            b.od(self.data, 1)
            await delay(self.half * 2)

    async def receive_command(self, timeout_ns):
        """Wait for host request-to-send (clock low, then data low) and clock
        in one byte, then send the ACK bit."""
        b = self.board
        if not await b.wait_level(self.data, 0, timeout_ns):
            return None
        await b.wait_level(self.clk, 1, timeout_ns)
        bits = []
        for _ in range(10):
            b.od(self.clk, 0)
            await delay(self.half)
            b.od(self.clk, 1)
            await delay(self.half / 2)
            bits.append(b.read(self.data) or 0)   # sample while clock is high
            await delay(self.half / 2)
        b.od(self.data, 0)                        # ACK bit
        b.od(self.clk, 0)
        await delay(self.half)
        b.od(self.clk, 1)
        b.od(self.data, 1)
        value = sum(bits[i] << i for i in range(8))
        if (bin(value).count("1") + bits[8]) % 2 != 1 or bits[9] != 1:
            self.errors.append(("frame", bits))
        self.rx.append(value)
        return value


class OneWireDevice:
    """A 1-Wire slave that answers reset with a presence pulse and supports
    READ ROM (0x33). `scale` shortens all times for simulation (1 = standard
    speed: reset >= 480 us, 60 us slots)."""

    def __init__(self, board, pin, rom=bytes([0x28, 0xAA, 0x55, 0x12, 0x34, 0x56, 0x78]), scale=1.0):
        self.board, self.pin, self.scale = board, pin, scale
        self.rom = bytes(rom) + bytes([crc8_maxim(rom)])
        self.log = []
        board.od(pin, 1)
        self._task = cocotb.start_soon(self._run())

    def us(self, t):
        return t * 1000.0 * self.scale

    async def _run(self):
        b = self.board
        sig = b.net(self.pin)
        tx_bits = []
        rx_bits = []
        while True:
            await FallingEdge(sig)
            t0 = now_ns()
            if tx_bits:                               # read slot: we answer
                bit = tx_bits.pop(0)
                if bit == 0:
                    b.od(self.pin, 0)
                    await delay(self.us(30))
                    b.od(self.pin, 1)
                await b.wait_level(self.pin, 1)
                continue
            await delay(self.us(30))                   # write slot: sample at 30 us
            level = b.read(self.pin)
            if level == 1:
                rx_bits.append(1)
                continue
            await b.wait_level(self.pin, 1)
            low_time = now_ns() - t0
            if low_time >= self.us(400):              # reset pulse
                rx_bits = []
                await delay(self.us(30))
                b.od(self.pin, 0)                     # presence
                await delay(self.us(120))
                b.od(self.pin, 1)
                self.log.append("reset")
                continue
            rx_bits.append(0)
            if len(rx_bits) == 8:
                cmd = sum(rx_bits[i] << i for i in range(8))
                rx_bits = []
                self.log.append(("cmd", cmd))
                if cmd == 0x33:
                    tx_bits = [(byte >> i) & 1 for byte in self.rom for i in range(8)]
            elif rx_bits and len(rx_bits) % 8 == 0:
                rx_bits = []

    # Commands with trailing 1 bits finish on a "1" write slot.
    def poll_command(self):
        return None


class Ws2812Sink:
    """Decodes WS2812 bits from high-pulse widths (0: ~0.4 us, 1: ~0.8 us).
    A low time over `reset_ns` ends a frame. Frames are lists of bytes."""

    def __init__(self, board, pin, threshold_ns=600.0, reset_ns=50000.0):
        self.board, self.pin = board, pin
        self.threshold, self.reset_ns = threshold_ns, reset_ns
        self.frames = []
        self.highs = []
        self._task = cocotb.start_soon(self._run())

    async def _run(self):
        b = self.board
        sig = b.net(self.pin)
        bits = []
        while True:
            t = delay(self.reset_ns)
            r = await First(RisingEdge(sig), t)
            if r is t:
                if bits:
                    self.frames.append(bytes(sum(bits[8 * j + i] << (7 - i) for i in range(8))
                                             for j in range(len(bits) // 8)))
                    bits = []
                continue
            t_rise = now_ns()
            await FallingEdge(sig)
            high = now_ns() - t_rise
            self.highs.append(high)
            bits.append(1 if high > self.threshold else 0)
